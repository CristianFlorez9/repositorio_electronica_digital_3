/**
 * @file comandos.c
 * @brief Implementación del intérprete de comandos (ver comandos.h).
 *
 * Se ejecuta en el lazo principal. No toca el estado del control directamente: todo pasa
 * por la cola de sisyphus_enviar, que el ciclo de control atiende al inicio del período.
 * La excepción es `guardar`, que lee una copia de la calibración vigente y la escribe en
 * la flash.
 */
#include "comandos.h"
#include "sisyphus.h"
#include "telemetria.h"
#include "tarea_control.h"
#include "servos_pca9685.h"
#include "pico/bootrom.h"
#include "hardware/watchdog.h"
#include "pico/time.h"
#include "cinematica.h"
#include "calibracion.h"
#include "config_control.h"
#include "memoria_flash.h"
#include "temporizador.h"

#include <stdlib.h>
#include <string.h>
#include "hardware/sync.h"

#define MAX_TOKENS 7

/** Servo con un barrido de `rango` en curso (0..2), o −1. */
static int s_barrido = -1;

static void responder(const char *s) { telemetria_texto(s); }

/** Escribe "etiqueta" seguido del número con `dec` decimales. */
static void num(const char *etq, float v, unsigned dec)
{
    char b[96];
    size_t n = 0;
    while (etq[n] != '\0' && n < 80u) { b[n] = etq[n]; n++; }
    n += tel_fmt_fijo(b + n, v, dec);
    b[n] = '\0';
    responder(b);
}

static void enviar5(cmd_tipo_t tipo, float a, float b, float c, float d, float e)
{
    const sisyphus_cmd_t cmd = { tipo, a, b, c, d, e };
    if (!sisyphus_enviar(&cmd)) {
        responder("#ERROR cola de comandos llena\n");
    }
}
static void enviar(cmd_tipo_t tipo, float a, float b, float c) { enviar5(tipo, a, b, c, 0, 0); }
static void evento(evento_t ev) { enviar(CMD_EVENTO, (float)ev, 0.0f, 0.0f); }

/** Espera (como mucho 50 ms) a que el ciclo de control atienda los comandos pendientes,
    para que `estado` y `guardar` vean el efecto de los comandos recién enviados. */
static void esperar_cola(void)
{
    const uint32_t t0 = temporizador_ahora_us();
    while (!sisyphus_cola_vacia() && (temporizador_ahora_us() - t0) < 50000u) {
        __wfi();
    }
}

static void copia(sisyphus_estado_t *e)
{
    tel_tiempos_t t;
    esperar_cola();
    tarea_control_copiar(e, &t);
}

static void ayuda(void)
{
    responder("#Modo:      estado | run | pausa | init | cal | centro\n"
              "#Control:   kp V | ki V | kd V | pid KP KI KD | alfa V\n"
              "#Prueba:    ref X Y | circulo R T | inc TX TY | servo N GRADOS\n"
              "#Servos:    motores on|off | vel GRADOS_S | neutro N GRADOS | signo [N] +1|-1 | osc HZ\n"
              "#Rango:     rango | rango N + | rango N - | rango N MIN MAX  (limite seguro de cada servo)\n"
              "#Panel:     lim | lim fin | umbral N | ejes I X Y | rot GRADOS | area ANCHO ALTO\n"
              "#Geometria: geo LP L1 L2 LB H   (mm)\n"
              "#Memoria:   guardar | fabrica | bootsel (modo de carga de programa)\n"
              "#Prueba:    i2c (busca el PCA9685 y lo reconfigura)\n"
              "#Telemetria: tel csv|plot|pid|crudo|off\n");
}

/** Imprime la calibración vigente y el estado. */
static void estado(void)
{
    sisyphus_estado_t e;
    tel_tiempos_t t;
    esperar_cola();
    tarea_control_copiar(&e, &t);
    const calibracion_t *c = &e.cal;

    num("#modo ", (float)e.modo, 0);           num(" causa ", (float)e.causa, 0);
    num(" origen_x ", e.x0, 1);                num(" origen_y ", e.y0, 1);
    responder("\n");
    num("#pid kp ", c->kp, 3); num(" ki ", c->ki, 3); num(" kd ", c->kd, 3);
    num(" alfa ", c->alfa, 2);
    responder("\n");
    num("#panel x_min ", (float)c->x_min, 0);  num(" x_max ", (float)c->x_max, 0);
    num(" y_min ", (float)c->y_min, 0);        num(" y_max ", (float)c->y_max, 0);
    num(" umbral ", (float)c->z_umbral, 0);
    responder("\n");
    num("#ejes intercambiar ", (float)c->intercambiar_xy, 0);
    num(" invertir_x ", (float)c->invertir_x, 0); num(" invertir_y ", (float)c->invertir_y, 0);
    num(" rot ", c->rotacion_deg, 1);
    num(" area ", c->ancho_mm, 1);             num(" x ", c->alto_mm, 1);
    responder("\n");
    num("#servos neutro ", c->neutro_deg[0], 1); num(" ", c->neutro_deg[1], 1);
    num(" ", c->neutro_deg[2], 1);
    num(" signo ", c->signo[0], 0); num(" ", c->signo[1], 0); num(" ", c->signo[2], 0);
    num(" osc_khz ", c->osc_hz / 1000.0f, 1);
    responder("\n");
    num("#rango min ", c->rango_min_deg[0], 1); num(" ", c->rango_min_deg[1], 1);
    num(" ", c->rango_min_deg[2], 1);
    num(" max ", c->rango_max_deg[0], 1); num(" ", c->rango_max_deg[1], 1);
    num(" ", c->rango_max_deg[2], 1);
    num(" recortes ", (float)e.recortes_rango, 0);
    responder("\n");
    responder(servos_habilitados() ? "#motores ON" : "#motores OFF (sueltos)");
    num(" vel ", servos_vel(), 0);
    num(" angulos ", servos_angulo(0), 1); num(" ", servos_angulo(1), 1);
    num(" ", servos_angulo(2), 1);
    responder("\n");
    num("#geo lp ", c->geo_lp, 2); num(" l1 ", c->geo_l1, 2); num(" l2 ", c->geo_l2, 2);
    num(" lb ", c->geo_lb, 2);     num(" h ", c->geo_h, 2);
    num(" incl_max ", cinematica_inclinacion_max(), 1);
    num(" geo_rechazos ", (float)e.geo_rechazos, 0);
    responder("\n");
    num("#contadores sin_solucion ", (float)e.sin_solucion, 0);
    num(" desbordes ", (float)t.desbordes, 0);
    num(" err_panel ", (float)t.err_panel, 0);
    num(" err_servos ", (float)t.err_servos, 0);
    num(" i2c_reinicios ", (float)servos_recuperaciones(), 0);
    responder("\n");
}

/** Convierte un argumento; false si falta o no es número. */
static bool numero(const char *s, float *v)
{
    if (s == 0) return false;
    char *fin;
    *v = strtof(s, &fin);
    return fin != s && *fin == '\0';
}

static bool es(const char *a, const char *b) { return strcmp(a, b) == 0; }

static void hex32(const char *etq, uint32_t v)
{
    char b[48];
    size_t n = 0;
    while (etq[n] != '\0' && n < 30u) { b[n] = etq[n]; n++; }
    b[n++] = '0'; b[n++] = 'x';
    for (int k = 7; k >= 0; k--) b[n++] = "0123456789ABCDEF"[(v >> (4 * k)) & 0xFu];
    b[n] = '\0';
    responder(b);
}

/** Imprime el rango seguro de un servo y avisa si su neutro queda fuera. */
static void imprimir_rango(const calibracion_t *c, unsigned i)
{
    num("#rango servo ", (float)(i + 1u), 0);
    num(" min ", c->rango_min_deg[i], 1);
    num(" max ", c->rango_max_deg[i], 1);
    num(" (neutro ", c->neutro_deg[i], 1);
    responder(")");
    if (c->neutro_deg[i] < c->rango_min_deg[i] || c->neutro_deg[i] > c->rango_max_deg[i]) {
        responder(" AVISO: el neutro queda fuera del rango; el servo se recorta");
    }
    responder("\n");
}

/** Informa cómo terminó el barrido de `rango` y deja de seguirlo. */
static void informar_barrido(void)
{
    sisyphus_estado_t e;
    copia(&e);
    s_barrido = -1;
    const unsigned n = (unsigned)e.barrido_servo;
    switch (e.barrido_res) {
    case BARRIDO_OK:
        num("#tope del servo ", (float)(n + 1u), 0);
        num(" en ", e.barrido_tope_deg, 1);
        responder(" grados; limite con margen de");
        num(" ", SERVO_RANGO_MARGEN_DEG, 0);
        responder(" grados (sin guardar)\n");
        break;
    case BARRIDO_RF03:
        num("#el servo ", (float)(n + 1u), 0);
        responder(" llego al limite de RF-03 (1,0-2,0 ms) sin tocar: ese queda como limite (sin guardar)\n");
        break;
    case BARRIDO_ANGOSTO:
        responder("#ERROR el rango quedaria menor que el minimo; no se cambio. Revise el otro limite\n");
        break;
    case BARRIDO_CANCELADO:
    default:
        responder("#barrido cancelado (cambio el modo o se soltaron los motores); sin cambios\n");
        return;
    }
    imprimir_rango(&e.cal, n);
}

/**
 * @brief Llamar periódicamente desde el lazo principal: informa si el barrido de `rango`
 *        terminó solo (límite de RF-03 o cancelación).
 */
void comandos_periodico(void)
{
    if (s_barrido >= 0 && sisyphus_barrido_activo() < 0) {
        informar_barrido();
    }
}

/** Comando `rango`. */
static void rango(char *const tok[])
{
    sisyphus_estado_t e;
    float a, b, d;
    if (tok[1] == 0) {
        copia(&e);
        for (unsigned i = 0; i < 3u; i++) imprimir_rango(&e.cal, i);
        return;
    }
    if (!numero(tok[1], &a) || a < 1.0f || a > 3.0f) {
        responder("#ERROR uso: rango | rango N + | rango N - | rango N MIN MAX\n"); return;
    }
    const unsigned n = (unsigned)a - 1u;
    if (tok[2] == 0) {
        copia(&e);
        imprimir_rango(&e.cal, n);
        return;
    }
    if (es(tok[2], "+") || es(tok[2], "-")) {
        if (!servos_habilitados()) {
            responder("#ERROR primero 'motores on' (y 'vel 10' para moverlos despacio)\n"); return;
        }
        enviar(CMD_BARRIDO, (float)n, es(tok[2], "+") ? 1.0f : -1.0f, 0);
        esperar_cola();
        if (sisyphus_barrido_activo() != (int)n) {
            if (sisyphus_estado()->barrido_res == BARRIDO_RF03) {
                responder("#el servo ya esta en el limite de RF-03 en ese sentido: no hay mas recorrido\n");
            } else {
                responder("#ERROR no se pudo empezar el barrido\n");
            }
            return;
        }
        s_barrido = (int)n;
        num("#barriendo servo ", (float)(n + 1u), 0);
        responder(es(tok[2], "+") ? " hacia angulos mayores (+)" : " hacia angulos menores (-)");
        num(" a ", SERVO_BARRIDO_DEG_S, 0);
        responder(" grados/s. Cuando el brazo TOQUE, escriba cualquier cosa (p. ej. t) y Enter\n");
        return;
    }
    if (!numero(tok[2], &b) || !numero(tok[3], &d) || b < SERVO_ANG_RF03_MIN_DEG - 0.01f ||
        d > SERVO_ANG_RF03_MAX_DEG + 0.01f || d - b < SERVO_RANGO_ANCHO_MIN_DEG) {
        responder("#ERROR uso: rango N MIN MAX  (45..135 grados, al menos 10 de ancho)\n"); return;
    }
    enviar(CMD_RANGO, (float)n, b, d);
    copia(&e);
    imprimir_rango(&e.cal, n);
}

/** Guarda en la flash la calibración vigente. Solo con el control detenido. */
static void guardar(void)
{
    sisyphus_estado_t e;
    copia(&e);
    if (e.modo == MODO_RUN) {
        responder("#ERROR primero 'pausa' (guardar detiene el control unos 100 ms)\n");
        return;
    }
    calibracion_t c = e.cal;
    calibracion_sellar(&c);
    if (memoria_escribir(&c, sizeof c, WATCHDOG_MS)) {
        responder("#ok calibracion guardada en la flash; se cargara al encender\n");
    } else {
        responder("#ERROR la verificacion de la flash fallo; intente de nuevo\n");
    }
}


void comandos_procesar(char *linea)
{
    char *tok[MAX_TOKENS] = { 0 };
    unsigned n = 0;
    for (char *p = strtok(linea, " \t,"); p != 0 && n < MAX_TOKENS; p = strtok(0, " \t,")) {
        tok[n++] = p;
    }
    /* Durante el barrido de `rango`, cualquier línea es el aviso de que el brazo tocó. */
    if (s_barrido >= 0) {
        enviar(CMD_BARRIDO, (float)s_barrido, 0.0f, 0.0f);
        informar_barrido();
        if (n == 0u || !es(tok[0], "motores")) {
            return;          /* `motores off` además suelta los servos */
        }
    }
    if (n == 0u) return;
    const char *c = tok[0];
    float a = 0.0f, b = 0.0f, d = 0.0f, f = 0.0f, g = 0.0f;

    /* ---- Modo ---- */
    if (es(c, "ayuda") || es(c, "?")) { ayuda(); return; }
    if (es(c, "estado"))  { estado(); return; }
    if (es(c, "run"))     { evento(EV_CMD_RUN);     responder("#ok run\n");   return; }
    if (es(c, "pausa"))   { evento(EV_CMD_PAUSA);   responder("#ok pausa\n"); return; }
    if (es(c, "init"))    { evento(EV_CMD_INIT);    responder("#ok init\n");  return; }
    if (es(c, "cal"))     { evento(EV_CMD_CAL); responder("#ok cal\n");   return; }
    if (es(c, "centro"))  { enviar(CMD_ORIGEN_CENTRO, 0, 0, 0); responder("#ok centro\n"); return; }

    /* ---- Control ---- */
    if (es(c, "kp") || es(c, "ki") || es(c, "kd")) {
        if (!numero(tok[1], &a) || a < 0.0f) { responder("#ERROR uso: kp|ki|kd VALOR\n"); return; }
        sisyphus_estado_t e;
        copia(&e);
        float kp = e.cal.kp, ki = e.cal.ki, kd = e.cal.kd;
        if (c[1] == 'p') kp = a; else if (c[1] == 'i') ki = a; else kd = a;
        enviar(CMD_GANANCIAS, kp, ki, kd);
        responder("#ok ganancias\n");
        return;
    }
    if (es(c, "pid")) {
        if (!numero(tok[1], &a) || !numero(tok[2], &b) || !numero(tok[3], &d)) {
            responder("#ERROR uso: pid KP KI KD\n"); return;
        }
        enviar(CMD_GANANCIAS, a, b, d);
        responder("#ok ganancias\n");
        return;
    }
    if (es(c, "alfa")) {
        if (!numero(tok[1], &a) || a <= 0.0f || a > 1.0f) { responder("#ERROR uso: alfa 0..1\n"); return; }
        enviar(CMD_ALFA, a, 0, 0);
        responder("#ok alfa\n");
        return;
    }

    /* ---- Pruebas ---- */
    if (es(c, "ref")) {
        if (!numero(tok[1], &a) || !numero(tok[2], &b)) { responder("#ERROR uso: ref X Y\n"); return; }
        enviar(CMD_REFERENCIA, a, b, 0);
        responder("#ok ref\n");
        return;
    }
    if (es(c, "circulo")) {
        if (!numero(tok[1], &a)) { responder("#ERROR uso: circulo R T\n"); return; }
        if (!numero(tok[2], &b)) b = 4.0f;
        enviar(CMD_CIRCULO, a, b, 0);
        responder("#ok circulo\n");
        return;
    }
    if (es(c, "inc")) {
        if (!numero(tok[1], &a) || !numero(tok[2], &b)) { responder("#ERROR uso: inc TX TY\n"); return; }
        enviar(CMD_INCLINACION, a, b, 0);
        responder("#ok manual\n");
        return;
    }
    if (es(c, "servo")) {
        if (!numero(tok[1], &a) || !numero(tok[2], &b) || a < 1.0f || a > 3.0f) {
            responder("#ERROR uso: servo 1..3 GRADOS\n"); return;
        }
        enviar(CMD_SERVO, a - 1.0f, b, 0);
        responder("#ok manual\n");
        return;
    }

    /* ---- Calibración de servos ---- */
    if (es(c, "neutro")) {
        if (!numero(tok[1], &a) || !numero(tok[2], &b) || a < 1.0f || a > 3.0f ||
            b < 0.0f || b > 180.0f) {
            responder("#ERROR uso: neutro 1..3 GRADOS(0..180)\n"); return;
        }
        enviar(CMD_NEUTRO, a - 1.0f, b, 0);
        responder("#ok neutro (sin guardar)\n");
        return;
    }
    if (es(c, "signo")) {
        /* "signo -1" (los tres) o "signo 2 -1" (solo S2) */
        if (n == 2u && numero(tok[1], &b) && (b == 1.0f || b == -1.0f)) {
            enviar(CMD_SIGNO, -1.0f, b, 0);
        } else if (n == 3u && numero(tok[1], &a) && numero(tok[2], &b) &&
                   a >= 1.0f && a <= 3.0f && (b == 1.0f || b == -1.0f)) {
            enviar(CMD_SIGNO, a - 1.0f, b, 0);
        } else {
            responder("#ERROR uso: signo +1|-1   o   signo N +1|-1\n"); return;
        }
        responder("#ok signo (sin guardar)\n");
        return;
    }

    /* ---- Calibración del panel ---- */
    if (es(c, "lim")) {
        if (tok[1] != 0 && es(tok[1], "fin")) {
            enviar(CMD_LIMITES, 0, 0, 0);
            sisyphus_estado_t e;
            copia(&e);
            num("#lim: muestras ", (float)e.lim_muestras, 0);
            num(" descartadas por ruido ", (float)e.lim_descartes, 0);
            num(" | capturado x ", (float)e.lim_cap[0], 0); num("..", (float)e.lim_cap[1], 0);
            num(" y ", (float)e.lim_cap[2], 0); num("..", (float)e.lim_cap[3], 0);
            num(" | presion mas debil (zb-za) ", (float)e.lim_dz_max, 0);
            num(" umbral actual ", (float)e.cal.z_umbral, 0);
            num("\n#lim: rechazadas por presion debil ", (float)e.lim_rech[0], 0);
            num(", X en el riel ", (float)e.lim_rech[1], 0);
            num(", Y en el riel ", (float)e.lim_rech[2], 0);
            responder(e.lim_aplicado ? "\n#ok limites aplicados (sin guardar)\n"
                                     : "\n#ERROR no se aplicaron: hace falta recorrer mas de 1000 cuentas en x y en y\n");
        } else {
            enviar(CMD_LIMITES, 1, 0, 0);
            responder("#capturando: recorra todo el borde del panel y envie 'lim fin'\n");
        }
        return;
    }
    if (es(c, "i2c")) {
        uint8_t dir[16];
        bool sda, scl;
        uint32_t dur;
        const unsigned n = servos_escanear_i2c(dir, 16u, &sda, &scl, &dur);
        responder(sda ? "#i2c: SDA en reposo = 1 (bien)" : "#i2c: SDA en reposo = 0 (en corto a GND o retenida)");
        responder(scl ? ", SCL en reposo = 1 (bien)" : ", SCL en reposo = 0 (en corto a GND o retenida)");
        num(", barrido en ", (float)(dur / 1000u), 0);
        responder(" ms\n");
        bool psda, pscl;
        servos_pullups_externas(&psda, &pscl);
        responder(psda ? "#i2c: pull-up externa en SDA: SI" : "#i2c: pull-up externa en SDA: NO");
        responder(pscl ? ", en SCL: SI\n" : ", en SCL: NO\n");
        if (!psda && !pscl) {
            responder("#i2c: sin pull-ups del modulo: revisar VCC de la PCA (3V3, pin 36), GND comun y que los cables hagan contacto\n");
        } else if (!psda || !pscl) {
            responder("#i2c: falta la pull-up en una linea: ese cable no llega a la PCA\n");
        }
        responder(servos_responde_400k() ? "#i2c: a 400 kHz el PCA9685 responde\n"
                                         : "#i2c: a 400 kHz el PCA9685 NO responde (se usa 100 kHz)\n");
        if (servos_abort_fuente() != 0u) {
            hex32("#i2c: causa del ultimo NACK en operacion (TX_ABRT_SOURCE) ", servos_abort_fuente());
            responder("\n");
        }
        uint32_t ts, tc; bool r10;
        servos_diag_bus(&ts, &tc, &r10);
        num("#i2c: subida SDA ", (float)ts, 0); num(" ns, SCL ", (float)tc, 0);
        responder(" ns (a 100 kHz debe ser < 1000 ns)\n");
        responder(r10 ? "#i2c: a 10 kHz por hardware el PCA9685 SI responde\n"
                      : "#i2c: a 10 kHz por hardware el PCA9685 NO responde\n");
        uint8_t bn, bc;
        servos_sondeo_software(&bn, &bc);
        if (bn != 0u) {
            responder("#i2c por software (SDA=GP4, SCL=GP5): responde la direccion");
            num(" ", (float)bn, 0);
            responder(" (decimal; el PCA9685 es 64)\n");
        } else {
            responder("#i2c por software (SDA=GP4, SCL=GP5): nadie responde\n");
        }
        if (bc != 0u) {
            responder("#i2c por software CRUZADO (SDA=GP5, SCL=GP4): responde la direccion");
            num(" ", (float)bc, 0);
            responder(" -> SDA y SCL estan INTERCAMBIADOS: cruce los dos cables\n");
        } else {
            responder("#i2c por software cruzado: nadie responde (no estan intercambiados)\n");
        }
        if (n == 0u) {
            responder("#i2c: ningun dispositivo responde (revisar SDA GP4, SCL GP5, VCC 3V3 y GND)\n");
            return;
        }
        char b[96];
        size_t k = 0;
        const char *t = "#i2c: responden";
        while (*t) b[k++] = *t++;
        for (unsigned i = 0; i < n && i < 16u && k < 80u; i++) {
            static const char hex[] = "0123456789ABCDEF";
            b[k++] = ' '; b[k++] = '0'; b[k++] = 'x';
            b[k++] = hex[dir[i] >> 4]; b[k++] = hex[dir[i] & 0xFu];
        }
        b[k++] = '\n'; b[k] = '\0';
        responder(b);
        responder(servos_errores() == 0u ? "#PCA9685 configurado y respondiendo\n"
                                         : "#el PCA9685 (0x40) no respondio a la configuracion\n");
        return;
    }
    if (es(c, "bootsel")) {
        responder("#Reiniciando en modo de carga (RPI-RP2). Los servos quedan donde estan.\n");
        watchdog_disable();                      /* la espera es más larga que el watchdog */
        busy_wait_ms(200);                       /* dar tiempo a que salga el mensaje */
        reset_usb_boot(0u, 0u);
        return;
    }
    if (es(c, "rango")) { rango(tok); return; }
    if (es(c, "motores")) {
        if (tok[1] != 0 && es(tok[1], "on")) {
            servos_habilitar(true);
            responder("#ok motores ON: los servos van a los angulos que muestra 'estado'\n");
        } else if (tok[1] != 0 && es(tok[1], "off")) {
            servos_habilitar(false);
            responder("#ok motores OFF: servos sueltos\n");
        } else {
            responder("#ERROR uso: motores on|off\n");
        }
        return;
    }
    if (es(c, "vel")) {
        if (!numero(tok[1], &a) || a < 1.0f || a > 600.0f) { responder("#ERROR uso: vel 1..600 (grados/s)\n"); return; }
        servos_fijar_vel(a);
        responder("#ok vel (no se guarda; al encender vuelve a la de config_control.h)\n");
        return;
    }
    if (es(c, "osc")) {
        if (!numero(tok[1], &a) || a < 20.0e6f || a > 30.0e6f) {
            responder("#ERROR uso: osc HZ  (20000000..30000000; nominal 25000000)\n"); return;
        }
        enviar(CMD_OSC, a, 0, 0);
        responder("#ok osc (sin guardar)\n");
        return;
    }
    if (es(c, "umbral")) {
        if (!numero(tok[1], &a) || a < 1.0f || a > 4095.0f) { responder("#ERROR uso: umbral 1..4095\n"); return; }
        enviar(CMD_UMBRAL, a, 0, 0);
        responder("#ok umbral (sin guardar)\n");
        return;
    }
    if (es(c, "ejes")) {
        if (!numero(tok[1], &a) || !numero(tok[2], &b) || !numero(tok[3], &d)) {
            responder("#ERROR uso: ejes INTERCAMBIAR INVERTIR_X INVERTIR_Y  (0 o 1)\n"); return;
        }
        enviar(CMD_EJES, a, b, d);
        responder("#ok ejes (sin guardar)\n");
        return;
    }
    if (es(c, "rot")) {
        if (!numero(tok[1], &a) || a < -45.0f || a > 45.0f) { responder("#ERROR uso: rot -45..45\n"); return; }
        enviar(CMD_ROTACION, a, 0, 0);
        responder("#ok rotacion (sin guardar)\n");
        return;
    }
    if (es(c, "area")) {
        if (!numero(tok[1], &a) || !numero(tok[2], &b)) { responder("#ERROR uso: area ANCHO ALTO (mm)\n"); return; }
        enviar(CMD_AREA, a, b, 0);
        responder("#ok area (sin guardar)\n");
        return;
    }

    /* ---- Geometría ---- */
    if (es(c, "geo")) {
        if (!numero(tok[1], &a) || !numero(tok[2], &b) || !numero(tok[3], &d) ||
            !numero(tok[4], &f) || !numero(tok[5], &g)) {
            responder("#ERROR uso: geo LP L1 L2 LB H  (mm)\n"); return;
        }
        sisyphus_estado_t e;
        copia(&e);
        const uint32_t rech = e.geo_rechazos;
        enviar5(CMD_GEOMETRIA, a, b, d, f, g);
        copia(&e);
        if (e.geo_rechazos != rech) {
            responder("#ERROR esa geometria no tiene solucion en plano; se mantiene la anterior\n");
        } else {
            num("#ok geometria (sin guardar); inclinacion maxima ", cinematica_inclinacion_max(), 1);
            responder(" grados\n");
        }
        return;
    }

    /* ---- Memoria ---- */
    if (es(c, "guardar")) { guardar(); return; }
    if (es(c, "fabrica")) {
        enviar(CMD_FABRICA, 0, 0, 0);
        responder("#ok valores de config_control.h (sin guardar; 'guardar' para fijarlos)\n");
        return;
    }

    /* ---- Telemetría ---- */
    if (es(c, "tel") && tok[1] != 0) {
        const char *fm = tok[1];
        if      (es(fm, "csv"))   telemetria_formato(TEL_CSV);
        else if (es(fm, "plot"))  telemetria_formato(TEL_PLOT);
        else if (es(fm, "pid"))   telemetria_formato(TEL_PID);
        else if (es(fm, "crudo")) telemetria_formato(TEL_CRUDO);
        else if (es(fm, "off"))   telemetria_formato(TEL_OFF);
        else responder("#ERROR uso: tel csv|plot|pid|crudo|off\n");
        return;
    }
    responder("#ERROR comando desconocido (ayuda)\n");
}
