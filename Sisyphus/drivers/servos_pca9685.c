/**
 * @file servos_pca9685.c
 * @brief Implementación de los servos con el PCA9685 (ver servos_pca9685.h).
 *
 * Registros del PCA9685 usados:
 * - MODE1 (0x00): SLEEP (bit 4) para poder escribir el prescaler; AI (bit 5) autoincremento.
 * - MODE2 (0x01): OUTDRV (bit 2) salidas push-pull; OCH (bit 3) = 0, cambio en el STOP.
 * - LEDn_ON_L/H, LEDn_OFF_L/H (0x06 + 4·n): el pulso empieza en ON y termina en OFF.
 *   Aquí ON = 0 y OFF = ancho en pasos.
 * - PRE_SCALE (0xFE): f = osc / (4096 · (PRE_SCALE + 1)).
 *
 * Registros del I2C del RP2040 usados en operación:
 * - IC_DATA_CMD: cada palabra de 16 bits lleva el byte y, en el último, el bit STOP.
 * - IC_RAW_INTR_STAT.TX_ABRT: el dispositivo no respondió; se limpia leyendo IC_CLR_TX_ABRT.
 * - IC_DMA_CR.TDMAE: lo habilita i2c_init; el DREQ de TX pide datos cuando hay espacio.
 */
#include "servos_pca9685.h"
#include "pines.h"
#include "config_control.h"

#include "hardware/i2c.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "pico/time.h"
#include "hardware/watchdog.h"
#include "hardware/structs/systick.h"
#include "hardware/sync.h"

#define I2C_PCA        i2c0
#define REG_MODE1      0x00u
#define REG_MODE2      0x01u
#define REG_LED0_ON_L  0x06u
#define REG_PRE_SCALE  0xFEu
#define MODE1_AI       0x20u
#define MODE1_SLEEP    0x10u
#define MODE2_OUTDRV   0x04u
#define ESPERA_I2C_US  5000u

#define N_TRAMA      (1u + 4u * SERVOS_N)

static float             s_angulo[SERVOS_N];   /**< ángulo actual (tras la rampa) */
static uint16_t          s_pulso_us[SERVOS_N];
static uint16_t          s_trama[N_TRAMA];      /**< palabras para IC_DATA_CMD */
static int               s_dma = -1;
static uint32_t          s_prescale;
static volatile float    s_osc_hz;
static volatile uint32_t s_errores;
static volatile bool     s_habilitados;        /**< false: canales en FULL OFF (servos sueltos) */
static bool              s_pullup_ext_sda, s_pullup_ext_scl;   /**< último `i2c` */
static volatile bool     s_bus_pausado;
static volatile uint32_t s_abort_op;      /**< TX_ABRT_SOURCE de la última trama fallida */
static volatile uint32_t s_atascos;       /**< ciclos seguidos con la trama anterior sin salir */
static uint32_t          s_recuperaciones; /**< reinicios del periférico I2C por atasco */        /**< true: el control no usa el I2C (diagnóstico) */
static volatile float    s_paso_max_deg = SERVO_VEL_MAX_DEG_S / (float)CTRL_FRECUENCIA_HZ;

#define OFF_H_FULL_OFF 0x10u   /**< bit 4 de LEDn_OFF_H: salida siempre en bajo */

/* ----------------------------------------------------------------------------------- */
static uint16_t angulo_a_us(float deg)
{
    float us = SERVO_PULSO_0_US + (SERVO_PULSO_180_US - SERVO_PULSO_0_US) * deg / 180.0f;
    if (us < (float)SERVO_PULSO_MIN_US) us = (float)SERVO_PULSO_MIN_US;
    if (us > (float)SERVO_PULSO_MAX_US) us = (float)SERVO_PULSO_MAX_US;
    return (uint16_t)(us + 0.5f);
}

/** µs -> pasos del contador de 12 bits, con la frecuencia real del oscilador. */
static uint16_t us_a_pasos(uint16_t us)
{
    const float pasos = (float)us * s_osc_hz / ((float)(s_prescale + 1u) * 1.0e6f);
    if (pasos >= 4095.0f) return 4095u;
    return (uint16_t)(pasos + 0.5f);
}

/** Llena la trama: registro de inicio y los 4 bytes de cada canal; STOP en el último. */
static void armar_trama(void)
{
    s_trama[0] = (uint16_t)(REG_LED0_ON_L + 4u * PCA9685_CANAL_S1);
    for (unsigned i = 0; i < SERVOS_N; i++) {
        const uint16_t off = us_a_pasos(s_pulso_us[i]);
        s_trama[1u + 4u * i] = 0u;                        /* ON_L  */
        s_trama[2u + 4u * i] = 0u;                        /* ON_H  */
        if (s_habilitados) {
            s_trama[3u + 4u * i] = (uint16_t)(off & 0xFFu);   /* OFF_L */
            s_trama[4u + 4u * i] = (uint16_t)(off >> 8);      /* OFF_H */
        } else {
            s_trama[3u + 4u * i] = 0u;
            s_trama[4u + 4u * i] = OFF_H_FULL_OFF;            /* sin pulso: servo suelto */
        }
    }
    s_trama[N_TRAMA - 1u] |= (uint16_t)I2C_IC_DATA_CMD_STOP_BITS;
}

/** Escritura con espera (solo al arrancar, antes de que corra el control). */
static bool escribir_registros(const uint8_t *datos, size_t n)
{
    return i2c_write_timeout_us(I2C_PCA, PCA9685_DIRECCION, datos, n, false,
                                ESPERA_I2C_US) == (int)n;
}

/**
 * @brief Reinicia el periférico I2C y libera el bus.
 *
 * Comprobado en el montaje: si el periférico se habilita mientras las líneas todavía están
 * en 0 (al encender, los pads arrancan con pull-down y las pull-ups del módulo tardan
 * ≈ 2,5 µs en subir con este cableado), el controlador cree que el bus está ocupado y nunca
 * genera el START: los datos se quedan en su FIFO sin ACK ni NACK. Por eso primero se suben
 * las líneas como GPIO, se libera el bus si un esclavo quedó a medias (hasta 9 pulsos de
 * SCL y un STOP) y solo entonces se habilita el periférico.
 */
static void reiniciar_i2c(void)
{
    i2c_deinit(I2C_PCA);
    gpio_set_function(PIN_I2C_SDA, GPIO_FUNC_SIO);
    gpio_set_function(PIN_I2C_SCL, GPIO_FUNC_SIO);
    gpio_set_dir(PIN_I2C_SDA, GPIO_IN);
    gpio_set_dir(PIN_I2C_SCL, GPIO_IN);
    gpio_put(PIN_I2C_SDA, 0);
    gpio_put(PIN_I2C_SCL, 0);
    gpio_pull_up(PIN_I2C_SDA);
    gpio_pull_up(PIN_I2C_SCL);
    busy_wait_us(100);
    for (unsigned k = 0; k < 9u && !gpio_get(PIN_I2C_SDA); k++) {   /* liberar el bus */
        gpio_set_dir(PIN_I2C_SCL, GPIO_OUT); busy_wait_us(10);
        gpio_set_dir(PIN_I2C_SCL, GPIO_IN);  busy_wait_us(10);
    }
    gpio_set_dir(PIN_I2C_SDA, GPIO_OUT); busy_wait_us(10);          /* STOP */
    gpio_set_dir(PIN_I2C_SDA, GPIO_IN);  busy_wait_us(10);
    i2c_init(I2C_PCA, PCA9685_I2C_HZ);
    gpio_set_function(PIN_I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(PIN_I2C_SCL, GPIO_FUNC_I2C);
}

/* ----------------------------------------------------------------------------------- */
/**
 * @brief Configura el I2C y el PCA9685 y deja cada servo en su ángulo inicial.
 * @param angulo_inicial_deg  ángulo de cada servo con la plataforma plana (neutros)
 * @param osc_hz              frecuencia real del oscilador del PCA9685 (calibración)
 * @return false si el PCA9685 no responde en el bus I2C
 */
bool servos_iniciar(const float angulo_inicial_deg[SERVOS_N], float osc_hz)
{
    reiniciar_i2c();               /* las pull-ups internas quedan activas: ayudan a las del módulo */

    s_osc_hz = osc_hz;
    float pre = osc_hz / (4096.0f * (float)SERVO_FRECUENCIA_HZ) - 1.0f;
    if (pre < 3.0f)   pre = 3.0f;
    if (pre > 255.0f) pre = 255.0f;
    s_prescale = (uint32_t)(pre + 0.5f);

    for (unsigned i = 0; i < SERVOS_N; i++) {
        s_angulo[i]   = angulo_inicial_deg[i];
        s_pulso_us[i] = angulo_a_us(s_angulo[i]);
    }
    s_habilitados = false;      /* canales en FULL OFF (ver más abajo) */
    armar_trama();

    /* Dormir (obligatorio para cambiar el prescaler), fijar 50 Hz y salidas push-pull. */
    const uint8_t dormir[2]   = { REG_MODE1, MODE1_SLEEP | MODE1_AI };
    const uint8_t prescale[2] = { REG_PRE_SCALE, (uint8_t)s_prescale };
    const uint8_t modo2[2]    = { REG_MODE2, MODE2_OUTDRV };
    bool ok = escribir_registros(dormir, 2) && escribir_registros(prescale, 2) &&
              escribir_registros(modo2, 2);

    /* Canales en FULL OFF: los servos arrancan sueltos y no saltan a ninguna posición
       hasta el comando `motores on`. */
    uint8_t canales[N_TRAMA];
    for (unsigned k = 0; k < N_TRAMA; k++) canales[k] = (uint8_t)(s_trama[k] & 0xFFu);
    ok = ok && escribir_registros(canales, N_TRAMA);

    /* Despertar: el oscilador necesita 500 µs para estabilizarse. */
    const uint8_t despertar[2] = { REG_MODE1, MODE1_AI };
    ok = ok && escribir_registros(despertar, 2);
    busy_wait_us(500);

    /* Canal de DMA para las escrituras en operación: memoria -> IC_DATA_CMD. */
    s_dma = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config((uint)s_dma);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_16);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    channel_config_set_dreq(&c, i2c_get_dreq(I2C_PCA, true));
    dma_channel_configure((uint)s_dma, &c, &i2c_get_hw(I2C_PCA)->data_cmd, s_trama,
                          N_TRAMA, false);

    if (!ok) s_errores++;
    return ok;
}

/**
 * @brief Lleva cada servo hacia su ángulo pedido (con rampa) y envía la trama por DMA.
 *        Se llama una vez por período de control; nunca espera al bus I2C.
 * @param angulo_deg  ángulo absoluto pedido a cada servo (0..180°)
 */
void servos_escribir(const float angulo_deg[SERVOS_N])
{
    for (unsigned i = 0; i < SERVOS_N; i++) {
        float paso = angulo_deg[i] - s_angulo[i];
        const float lim = s_paso_max_deg;
        if (paso >  lim) paso =  lim;
        if (paso < -lim) paso = -lim;
        s_angulo[i] += paso;
        s_pulso_us[i] = angulo_a_us(s_angulo[i]);
    }

    if (s_bus_pausado) {
        return;                       /* el lazo principal está usando el bus */
    }
    i2c_hw_t *hw = i2c_get_hw(I2C_PCA);
    if (hw->raw_intr_stat & I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS) {
        s_errores++;                  /* la trama anterior no fue reconocida (NACK) */
        s_abort_op = hw->tx_abrt_source;
        (void)hw->clr_tx_abrt;
    }
    if (dma_channel_is_busy((uint)s_dma)) {
        s_errores++;                  /* la trama anterior no salió: periférico atascado */
        s_atascos++;
        return;
    }
    s_atascos = 0u;
    armar_trama();
    dma_channel_transfer_from_buffer_now((uint)s_dma, s_trama, N_TRAMA);
}

/**
 * @brief Activa o suelta los servos (comando `motores`). Al activarlos, el primer pulso
 *        lleva cada servo a su ángulo actual a la velocidad propia del servo: la rampa solo
 *        limita los movimientos siguientes.
 */
void servos_habilitar(bool si)
{
    s_habilitados = si;
}

bool servos_habilitados(void) { return s_habilitados; }

/* ---- Sondeo I2C por software (diagnóstico): permite probar SDA y SCL intercambiados,
        cosa que el periférico no puede (GP4 solo es SDA y GP5 solo es SCL). ---- */
static void bb_soltar(uint pin) { gpio_set_dir(pin, GPIO_IN); }               /* 1 por pull-up */
static void bb_bajar(uint pin)  { gpio_put(pin, 0); gpio_set_dir(pin, GPIO_OUT); }
static void bb_medio(void)      { busy_wait_us(10); }                          /* ≈ 50 kHz */

/** ¿Responde (ACK) la dirección `dir` con SDA en `sda` y SCL en `scl`? */
static bool bb_sondear(uint sda, uint scl, uint8_t dir)
{
    bb_soltar(sda); bb_soltar(scl); bb_medio();
    bb_bajar(sda); bb_medio(); bb_bajar(scl); bb_medio();          /* START */
    const uint8_t byte = (uint8_t)(dir << 1);                       /* escritura */
    for (int b = 7; b >= 0; b--) {
        if (byte & (1u << b)) bb_soltar(sda); else bb_bajar(sda);
        bb_medio(); bb_soltar(scl); bb_medio(); bb_bajar(scl);
    }
    bb_soltar(sda); bb_medio(); bb_soltar(scl); bb_medio();
    const bool ack = !gpio_get(sda);                                /* ACK = SDA en 0 */
    bb_bajar(scl); bb_medio();
    bb_bajar(sda); bb_medio(); bb_soltar(scl); bb_medio(); bb_soltar(sda); bb_medio();  /* STOP */
    return ack;
}

static uint8_t s_bb_normal, s_bb_cruzado;
static bool    s_resp_400k;                 /**< 0x40 respondió por hardware a 400 kHz */

uint32_t servos_abort_fuente(void)    { return s_abort_op; }
uint32_t servos_recuperaciones(void)  { return s_recuperaciones; }

bool servos_responde_400k(void) { return s_resp_400k; }   /**< primera dirección que respondió (0 = ninguna) */

/** Tiempo de subida de una línea (0 -> 1 por las pull-ups), en ciclos de 125 MHz (8 ns). */
static uint32_t medir_subida(uint pin)
{
    bb_bajar(pin);
    busy_wait_us(20);
    const uint32_t irq = save_and_disable_interrupts();
    systick_hw->rvr = 0x00FFFFFFu;
    systick_hw->cvr = 0u;
    systick_hw->csr = 0x5u;                           /* reloj del procesador, sin IRQ */
    const uint32_t t0 = systick_hw->cvr;
    gpio_set_dir(pin, GPIO_IN);
    uint32_t t = t0;
    while (!gpio_get(pin)) {
        t = systick_hw->cvr;
        if (((t0 - t) & 0x00FFFFFFu) > 125000u) break;  /* 1 ms: no sube */
    }
    t = systick_hw->cvr;
    systick_hw->csr = 0u;
    restore_interrupts(irq);
    return (t0 - t) & 0x00FFFFFFu;
}

static uint32_t s_subida_sda, s_subida_scl;   /**< ciclos de 8 ns */
static bool     s_resp_10k;

void servos_diag_bus(uint32_t *subida_sda_ns, uint32_t *subida_scl_ns, bool *resp_10k)
{
    *subida_sda_ns = s_subida_sda * 8u;
    *subida_scl_ns = s_subida_scl * 8u;
    *resp_10k = s_resp_10k;
}

static uint8_t bb_escanear(uint sda, uint scl)
{
    for (uint8_t dir = 0x08u; dir < 0x78u; dir++) {
        watchdog_update();
        if (bb_sondear(sda, scl, dir)) return dir;
    }
    return 0u;
}

void servos_sondeo_software(uint8_t *normal, uint8_t *cruzado)
{
    *normal = s_bb_normal;
    *cruzado = s_bb_cruzado;
}

/** Espera a que la última trama del control termine de salir y le quita el bus. */
static void tomar_bus(void)
{
    s_bus_pausado = true;
    busy_wait_ms(25);                 /* más de dos períodos: la trama en curso termina */
    if (s_dma >= 0) {
        dma_channel_abort((uint)s_dma);   /* que no queden palabras pendientes de la trama */
    }
    i2c_hw_t *hw = i2c_get_hw(I2C_PCA);
    (void)hw->clr_tx_abrt;
}

/** Configura el PCA9685 (dormir, prescaler, MODE2, canales, despertar). Con espera. */
static bool configurar_pca(void)
{
    const uint8_t dormir[2]   = { REG_MODE1, MODE1_SLEEP | MODE1_AI };
    const uint8_t prescale[2] = { REG_PRE_SCALE, (uint8_t)s_prescale };
    const uint8_t modo2[2]    = { REG_MODE2, MODE2_OUTDRV };
    bool ok = escribir_registros(dormir, 2) && escribir_registros(prescale, 2) &&
              escribir_registros(modo2, 2);
    armar_trama();
    uint8_t canales[N_TRAMA];
    for (unsigned k = 0; k < N_TRAMA; k++) canales[k] = (uint8_t)(s_trama[k] & 0xFFu);
    ok = ok && escribir_registros(canales, N_TRAMA);
    const uint8_t despertar[2] = { REG_MODE1, MODE1_AI };
    ok = ok && escribir_registros(despertar, 2);
    busy_wait_us(500);
    return ok;
}

/**
 * @brief Diagnóstico: busca dispositivos en el bus I2C (direcciones 0x08 a 0x77).
 *        Solo desde el lazo principal; detiene las tramas del control mientras dura.
 *        Si encuentra el PCA9685, lo vuelve a configurar (por si no tenía alimentación
 *        al arrancar) y deja el bus listo para el control.
 * @param encontrados  direcciones que respondieron
 * @param max          tamaño del arreglo
 * @return cantidad de direcciones que respondieron
 */
unsigned servos_escanear_i2c(uint8_t *encontrados, unsigned max,
                             bool *sda_alto, bool *scl_alto, uint32_t *duracion_us)
{
    tomar_bus();
    watchdog_update();

    /* Nivel de las líneas en reposo: con el bus libre, las pull-up las dejan en 1.
       Un 0 indica la línea en corto a GND o un dispositivo que la retiene. */
    gpio_set_function(PIN_I2C_SDA, GPIO_FUNC_SIO);
    gpio_set_function(PIN_I2C_SCL, GPIO_FUNC_SIO);
    gpio_set_dir(PIN_I2C_SDA, GPIO_IN);
    gpio_set_dir(PIN_I2C_SCL, GPIO_IN);
    /* Pull-up interna (~50 kΩ): un cable suelto lee 1; solo un corto o un chip
       que retiene la línea la deja en 0. */
    gpio_pull_up(PIN_I2C_SDA);
    gpio_pull_up(PIN_I2C_SCL);
    busy_wait_us(200);
    *sda_alto = gpio_get(PIN_I2C_SDA);
    *scl_alto = gpio_get(PIN_I2C_SCL);
    /* Con pull-down interna, la línea solo queda en 1 si hay una pull-up externa: las
       resistencias del módulo PCA9685, que existen solo si su VCC está alimentado y el
       cable hace contacto. */
    gpio_pull_down(PIN_I2C_SDA);
    gpio_pull_down(PIN_I2C_SCL);
    busy_wait_us(200);
    s_pullup_ext_sda = gpio_get(PIN_I2C_SDA);
    s_pullup_ext_scl = gpio_get(PIN_I2C_SCL);
    gpio_pull_up(PIN_I2C_SDA);
    gpio_pull_up(PIN_I2C_SCL);
    busy_wait_us(200);
    s_subida_sda = medir_subida(PIN_I2C_SDA);
    s_subida_scl = medir_subida(PIN_I2C_SCL);
    s_bb_normal  = bb_escanear(PIN_I2C_SDA, PIN_I2C_SCL);
    s_bb_cruzado = bb_escanear(PIN_I2C_SCL, PIN_I2C_SDA);
    bb_soltar(PIN_I2C_SDA);
    bb_soltar(PIN_I2C_SCL);
    gpio_set_function(PIN_I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(PIN_I2C_SCL, GPIO_FUNC_I2C);

    /* Sondeo crudo a la velocidad de operación, con el registro de causa del abort. */
    /* El periférico pudo quedar atascado (ver reiniciar_i2c): se reinicia siempre. */
    reiniciar_i2c();

    /* Diagnóstico de velocidad: ¿responde 0x40 por hardware a 400 kHz? */
    {
        uint8_t b;
        i2c_set_baudrate(I2C_PCA, 400000u);
        s_resp_400k = i2c_read_timeout_us(I2C_PCA, PCA9685_DIRECCION, &b, 1, false, 2000u) >= 0;
        i2c_set_baudrate(I2C_PCA, 10000u);
        s_resp_10k = i2c_read_timeout_us(I2C_PCA, PCA9685_DIRECCION, &b, 1, false, 20000u) >= 0;
        i2c_set_baudrate(I2C_PCA, PCA9685_I2C_HZ);
    }

    const uint32_t t0 = time_us_32();
    unsigned n = 0;
    for (uint8_t dir = 0x08u; dir < 0x78u; dir++) {
        uint8_t b;
        watchdog_update();
        if (i2c_read_timeout_us(I2C_PCA, dir, &b, 1, false, 2000u) >= 0) {
            if (n < max) encontrados[n] = dir;
            n++;
        }
    }
    *duracion_us = time_us_32() - t0;
    watchdog_update();
    /* Reconfigurar el PCA9685 (también deja la dirección de destino del I2C en él). */
    if (configurar_pca()) {
        s_errores = 0u;
    }
    s_bus_pausado = false;
    return n;
}

/**
 * @brief Llamar desde el lazo principal (no desde una interrupción): si las tramas llevan
 *        10 ciclos (100 ms) sin salir, reinicia el periférico I2C y reconfigura el PCA9685.
 *        Los servos conservan su último pulso mientras tanto (el PCA9685 lo mantiene).
 */
void servos_vigilar(void)
{
    if (s_atascos < 10u) {
        return;
    }
    tomar_bus();
    reiniciar_i2c();
    if (configurar_pca()) {
        s_recuperaciones++;
    }
    s_atascos = 0u;
    s_bus_pausado = false;
}

/** @brief Velocidad máxima de la rampa, en grados de servo por segundo (comando `vel`). */
void servos_fijar_vel(float deg_s)
{
    if (deg_s < 1.0f)   deg_s = 1.0f;
    if (deg_s > 600.0f) deg_s = 600.0f;
    s_paso_max_deg = deg_s / (float)CTRL_FRECUENCIA_HZ;
}

float servos_vel(void) { return s_paso_max_deg * (float)CTRL_FRECUENCIA_HZ; }

/** @brief Cambia el oscilador usado para convertir µs a pasos (comando `osc`). */
void servos_fijar_osc(float osc_hz)
{
    s_osc_hz = osc_hz;
}

void servos_pullups_externas(bool *sda, bool *scl) { *sda = s_pullup_ext_sda; *scl = s_pullup_ext_scl; }
float    servos_angulo(unsigned i)   { return (i < SERVOS_N) ? s_angulo[i] : 0.0f; }
uint16_t servos_pulso_us(unsigned i) { return (i < SERVOS_N) ? s_pulso_us[i] : 0u; }
/** @brief Tramas I2C no reconocidas o perdidas desde el arranque (0 = bus sano). */
uint32_t servos_errores(void)        { return s_errores; }
