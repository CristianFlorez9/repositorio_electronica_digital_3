/**
 * @file panel_adc.c
 * @brief Panel resistivo de 4 hilos conectado directo a la Pico: SIO + ADC + FIFO + DMA.
 *
 * Principio de medida (divisor de tensión):
 *
 * | Fase | Se excita              | Se deja en alta Z | Se lee (ADC)   | Resultado               |
 * |------|------------------------|-------------------|----------------|-------------------------|
 * | X    | X+ = 3,3 V, X− = 0 V   | Y−                | Y+  (ADC1)     | posición en X           |
 * | Y    | Y+ = 3,3 V, Y− = 0 V   | X−                | X+  (ADC0)     | posición en Y           |
 * | Z    | Y− = 3,3 V, X− = 0 V   | —                 | X+ y Y+ (RR)   | Zb − Za ∝ R de contacto |
 *
 * En la fase Z la corriente solo circula si las capas se tocan: sin contacto, X+ queda a
 * 0 V (unido a X− por su capa) y Y+ a 3,3 V (unido a Y−), así que Zb − Za ≈ 4095. Con
 * contacto, la diferencia es la caída en la resistencia de contacto: más presión, menor
 * diferencia. Se usa el modo round-robin del ADC para leer X+ y Y+ en la misma ráfaga.
 *
 * Secuencia en un período de 10 ms (todo por interrupciones, sin esperas activas):
 *
 *     ALARM0 (t = 0) ──> fase X: conmutar pines, ALARM1 en +ASENTAMIENTO
 *     ALARM1         ──> ADC en modo continuo, la DMA lleva RAFAGA muestras de la FIFO
 *     DMA_IRQ_0      ──> parar el ADC, promediar, fase Y: conmutar, ALARM1 ...
 *     ...            ──> fase Z ... DMA_IRQ_0: pines en alta Z, publicar y avisar
 *
 * Detalles del RP2040:
 * - GP26 y GP27 quedan con la función SIO y la entrada digital deshabilitada (IE = 0): la
 *   entrada analógica del ADC está siempre unida al pad, así que el mismo pin sirve como
 *   salida (fases en que se excita) y como entrada analógica (salida en alta Z, OE = 0).
 *   Conmutar es escribir GPIO_OE_SET/CLR y GPIO_OUT_SET/CLR del SIO: un ciclo, atómico.
 * - Entre medidas todos los pines quedan en alta Z: el panel no consume corriente el
 *   ~96 % del tiempo.
 * - ADC a 500 kS/s (CLKDIV = 0: 96 ciclos de 48 MHz por conversión, 2 µs). La FIFO pide
 *   DMA con DREQ_ADC en cada muestra (umbral 1).
 * - Las primeras muestras de cada ráfaga se descartan: el condensador de muestreo y la
 *   capacidad del panel terminan de asentarse.
 */
#include "panel.h"
#include "pines.h"
#include "temporizador.h"
#include "config_control.h"

#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/structs/sio.h"

#define RAFAGA            16u   /**< muestras por fase */
#define DESCARTE           2u   /**< muestras iniciales descartadas (por canal) */
#define ASENTAMIENTO_US  100u   /**< espera tras conmutar los pines */

#define M_XP (1u << PIN_PANEL_XP)
#define M_YP (1u << PIN_PANEL_YP)
#define M_XM (1u << PIN_PANEL_XM)
#define M_YM (1u << PIN_PANEL_YM)
#define M_TODOS (M_XP | M_YP | M_XM | M_YM)

typedef enum { FASE_X = 0, FASE_Y, FASE_Z, FASE_LIBRE } fase_t;

static uint16_t          s_buf[RAFAGA];
static int               s_dma;
static volatile fase_t   s_fase = FASE_LIBRE;
static panel_muestra_t   s_parcial;
static panel_muestra_t   s_ultima;
static panel_fin_cb_t    s_al_terminar;
static uint32_t          s_t0;
static volatile uint32_t s_duracion_us;
static volatile uint32_t s_errores;
static volatile uint16_t s_umbral = PANEL_Z_UMBRAL;

/* ----------------------------------------------------------------------------------- */
/* Conmutación de pines por SIO: primero se sueltan las salidas que pasan a entrada,     */
/* luego se fijan los niveles y al final se habilitan las salidas.                        */
/* ----------------------------------------------------------------------------------- */
static inline void excitar(uint32_t alto, uint32_t bajo)
{
    sio_hw->gpio_oe_clr = M_TODOS & ~(alto | bajo);
    sio_hw->gpio_set    = alto;
    sio_hw->gpio_clr    = bajo;
    sio_hw->gpio_oe_set = alto | bajo;
}

static inline void soltar_todo(void)
{
    sio_hw->gpio_oe_clr = M_TODOS;
    sio_hw->gpio_clr    = M_TODOS;
}

static void __not_in_flash_func(configurar_fase)(fase_t f)
{
    switch (f) {
    case FASE_X: excitar(M_XP, M_XM); adc_select_input(ADC_CANAL_YP); break;
    case FASE_Y: excitar(M_YP, M_YM); adc_select_input(ADC_CANAL_XP); break;
    case FASE_Z: excitar(M_YM, M_XM); adc_select_input(ADC_CANAL_XP); break;
    default: break;
    }
}

/** Callback de ALARM1: el panel ya se asentó; arrancar la ráfaga del ADC con DMA. */
static void __not_in_flash_func(arrancar_rafaga)(void)
{
    if (s_fase == FASE_Z) {
        /* Round-robin: X+ (canal 0) y Y+ (canal 1) alternados, empezando por X+. */
        adc_set_round_robin((1u << ADC_CANAL_XP) | (1u << ADC_CANAL_YP));
    }
    dma_channel_set_write_addr((uint)s_dma, s_buf, false);
    dma_channel_set_trans_count((uint)s_dma, RAFAGA, true);   /* arma y dispara */
    adc_run(true);
}

/** Promedio y dispersión de las muestras buf[ini], buf[ini+paso], ... */
static void __not_in_flash_func(resumir)(unsigned ini, unsigned paso,
                                          uint16_t *prom, uint16_t *disp)
{
    uint32_t suma = 0u, n = 0u;
    uint16_t mn = 0xFFFFu, mx = 0u;
    for (unsigned i = ini; i < RAFAGA; i += paso) {
        const uint16_t v = s_buf[i];
        suma += v;
        n++;
        if (v < mn) mn = v;
        if (v > mx) mx = v;
    }
    *prom = (uint16_t)((suma + n / 2u) / n);
    *disp = (uint16_t)(mx - mn);
}

/** DMA_IRQ_0: terminó la ráfaga de una fase. */
static void __not_in_flash_func(isr_dma)(void)
{
    dma_hw->ints0 = 1u << (uint)s_dma;     /* reconocer */

    adc_run(false);
    adc_fifo_drain();                       /* espera la conversión en curso (≤ 2 µs) */
    adc_set_round_robin(0u);

    uint16_t disp;
    switch (s_fase) {
    case FASE_X:
        resumir(DESCARTE, 1u, &s_parcial.x, &s_parcial.disp_x);
        s_fase = FASE_Y;
        break;
    case FASE_Y:
        resumir(DESCARTE, 1u, &s_parcial.y, &s_parcial.disp_y);
        s_fase = FASE_Z;
        break;
    case FASE_Z:
        resumir(2u * DESCARTE,      2u, &s_parcial.za, &disp);   /* índices pares: X+ */
        resumir(2u * DESCARTE + 1u, 2u, &s_parcial.zb, &disp);   /* impares: Y+ */
        s_fase = FASE_LIBRE;
        break;
    default:
        s_errores++;
        s_fase = FASE_LIBRE;
        break;
    }

    if (s_fase != FASE_LIBRE) {
        configurar_fase(s_fase);
        temporizador_retardo(ASENTAMIENTO_US, arrancar_rafaga);
        return;
    }

    /* Fin de la medida. */
    soltar_todo();
    const int32_t dz = (int32_t)s_parcial.zb - (int32_t)s_parcial.za;
    s_parcial.contacto = (dz >= 0) && (dz < (int32_t)s_umbral);
    s_ultima = s_parcial;
    s_duracion_us = temporizador_ahora_us() - s_t0;
    gpio_put(PIN_TEST_PANEL, 0);
    s_al_terminar();
}

/* ----------------------------------------------------------------------------------- */
/**
 * @brief Configura pines, ADC, FIFO, DMA e interrupción.
 * @param al_terminar  función llamada en la ISR de la DMA al completar una medida
 */
void panel_iniciar(panel_fin_cb_t al_terminar)
{
    s_al_terminar = al_terminar;

    /* Los 4 hilos como GPIO por SIO, en alta Z y sin resistencias internas. */
    gpio_init_mask(M_TODOS);
    soltar_todo();
    const uint pines[4] = { PIN_PANEL_XP, PIN_PANEL_YP, PIN_PANEL_XM, PIN_PANEL_YM };
    for (unsigned i = 0; i < 4u; i++) {
        gpio_disable_pulls(pines[i]);
        gpio_set_drive_strength(pines[i], GPIO_DRIVE_STRENGTH_12MA);
    }
    /* X+ y Y+ también son entradas analógicas: se apaga su entrada digital. */
    gpio_set_input_enabled(PIN_PANEL_XP, false);
    gpio_set_input_enabled(PIN_PANEL_YP, false);

    adc_init();
    adc_set_clkdiv(0.0f);                       /* 500 kS/s */
    adc_fifo_setup(true,   /* FIFO habilitada */
                   true,   /* DREQ hacia la DMA */
                   1,      /* DREQ con 1 muestra */
                   false,  /* sin bit de error en la FIFO */
                   false); /* muestras de 12 bits en 16 bits */

    s_dma = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config((uint)s_dma);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_16);
    channel_config_set_read_increment(&c, false);    /* siempre ADC FIFO */
    channel_config_set_write_increment(&c, true);    /* recorre s_buf */
    channel_config_set_dreq(&c, DREQ_ADC);
    dma_channel_configure((uint)s_dma, &c, s_buf, &adc_hw->fifo, RAFAGA, false);

    dma_channel_set_irq0_enabled((uint)s_dma, true);
    irq_set_exclusive_handler(DMA_IRQ_0, isr_dma);
    irq_set_priority(DMA_IRQ_0, 0x40);
    irq_set_enabled(DMA_IRQ_0, true);

    s_fase = FASE_LIBRE;
}

/**
 * @brief Empieza una medida (X, Y, Z). Se llama desde la ISR del temporizador, así que
 *        la conmutación de pines queda sincronizada con el período de muestreo.
 */
void __not_in_flash_func(panel_iniciar_lectura)(void)
{
    if (s_fase != FASE_LIBRE) {
        s_errores++;          /* la medida anterior no terminó: no se pisa */
        return;
    }
    gpio_put(PIN_TEST_PANEL, 1);
    s_t0 = temporizador_ahora_us();
    s_fase = FASE_X;
    configurar_fase(FASE_X);
    temporizador_retardo(ASENTAMIENTO_US, arrancar_rafaga);
}

/** @brief Copia la última medida completa (con interrupciones deshabilitadas un instante). */
void panel_ultima_muestra(panel_muestra_t *m)
{
    const uint32_t est = save_and_disable_interrupts();
    *m = s_ultima;
    restore_interrupts(est);
}

/** @brief Contacto si Zb − Za < umbral (sin contacto vale ≈ 4095). */
void panel_fijar_umbral(uint16_t umbral) { s_umbral = umbral; }

uint32_t panel_duracion_us(void) { return s_duracion_us; }
uint32_t panel_errores(void)     { return s_errores; }
