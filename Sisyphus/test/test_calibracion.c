/**
 * @file test_calibracion.c
 * @brief Pruebas de la calibración guardable y de los comandos de calibración.
 *
 * 1. Registro: los valores por defecto son válidos; una flash borrada (0xFF), un byte
 *    alterado, otra versión o valores absurdos se rechazan.
 * 2. Comandos sobre el núcleo de control real (los mismos que llegan por el puerto serial):
 *    neutro, signo, ejes, rot, umbral, geo (válida y absurda), rango (manual y por
 *    barrido), lim y fabrica.
 */
#include "prueba.h"
#include "calibracion.h"
#include "sisyphus.h"
#include "config_control.h"
#include <string.h>

extern bool  g_servos_on;
extern float g_servos_ang[3];

/** Un ciclo de control; el servo "llega" al ángulo pedido (rampa ideal). */
static void ciclo(const panel_muestra_t *m, sisyphus_salida_t *s)
{
    sisyphus_procesar(m, s);
    for (unsigned i = 0; i < 3u; i++) g_servos_ang[i] = s->servo_deg[i];
}

static void cmd(cmd_tipo_t t, float a, float b, float c, float d, float e)
{
    const sisyphus_cmd_t k = { t, a, b, c, d, e };
    sisyphus_enviar(&k);
}

/** Una medida con la bola en (x, y) mm del panel (marco del panel, sin calibrar ejes). */
static panel_muestra_t muestra(float x_mm, float y_mm)
{
    panel_muestra_t m;
    memset(&m, 0, sizeof m);
    m.x = (uint16_t)(0.5f * (PANEL_X_CRUDO_MIN + PANEL_X_CRUDO_MAX) +
                     x_mm * (float)(PANEL_X_CRUDO_MAX - PANEL_X_CRUDO_MIN) / PANEL_ANCHO_MM);
    m.y = (uint16_t)(0.5f * (PANEL_Y_CRUDO_MIN + PANEL_Y_CRUDO_MAX) +
                     y_mm * (float)(PANEL_Y_CRUDO_MAX - PANEL_Y_CRUDO_MIN) / PANEL_ALTO_MM);
    m.za = 1500; m.zb = 2000; m.disp_x = 10; m.disp_y = 10; m.contacto = true;
    return m;
}

int main(void)
{
    /* ---------------- 1. Registro ---------------- */
    calibracion_t c, r;
    calibracion_por_defecto(&c);
    VERIFICAR(calibracion_valida(&c), "los valores por defecto son válidos");
    VERIFICAR(sizeof c <= 256u, "cabe en una página de flash (%u bytes)", (unsigned)sizeof c);

    memset(&r, 0xFF, sizeof r);
    VERIFICAR(!calibracion_valida(&r), "flash borrada (0xFF) se rechaza");

    r = c; ((uint8_t *)&r)[20] ^= 0x01u;
    VERIFICAR(!calibracion_valida(&r), "un bit alterado se detecta por CRC");

    r = c; r.version = 99u; calibracion_sellar(&r); r.version = 99u;
    VERIFICAR(!calibracion_valida(&r), "otra versión se rechaza");

    r = c; r.neutro_deg[1] = 250.0f; calibracion_sellar(&r);
    VERIFICAR(!calibracion_valida(&r), "neutro fuera de 0..180 se rechaza aunque el CRC cuadre");
    VERIFICAR(CERCA(c.rango_min_deg[1], 45.0, 1e-3) && CERCA(c.rango_max_deg[1], 135.0, 1e-3),
              "rango por defecto = RF-03 (45..135)");
    r = c; r.rango_max_deg[2] = 150.0f; calibracion_sellar(&r);
    VERIFICAR(!calibracion_valida(&r), "rango fuera de RF-03 se rechaza");
    r = c; r.rango_min_deg[2] = 100.0f; r.rango_max_deg[2] = 105.0f; calibracion_sellar(&r);
    VERIFICAR(!calibracion_valida(&r), "rango de menos de 10° se rechaza");

    r = c; r.kp = 0.2f; r.neutro_deg[2] = 93.5f; calibracion_sellar(&r);
    VERIFICAR(calibracion_valida(&r), "un registro modificado y vuelto a sellar es válido");
    /* CRC de referencia: "123456789" -> 0xCBF43926 (CRC-32 estándar). */
    VERIFICAR(calibracion_crc32("123456789", 9) == 0xCBF43926u, "CRC-32 estándar");

    /* ---------------- 2. Comandos ---------------- */
    VERIFICAR(sisyphus_iniciar(&c), "inicio con la calibración por defecto");
    sisyphus_salida_t s;
    panel_muestra_t m = muestra(0, 0);

    sisyphus_procesar(&m, &s);
    VERIFICAR(CERCA(s.servo_deg[0], 90.0, 1e-4) && CERCA(s.servo_deg[2], 90.0, 1e-4),
              "en INIT los servos están en su neutro");

    cmd(CMD_NEUTRO, 0, 92.5f, 0, 0, 0);
    cmd(CMD_NEUTRO, 2, 87.0f, 0, 0, 0);
    sisyphus_procesar(&m, &s);
    VERIFICAR(CERCA(s.servo_deg[0], 92.5, 1e-4) && CERCA(s.servo_deg[1], 90.0, 1e-4) &&
              CERCA(s.servo_deg[2], 87.0, 1e-4), "neutro mueve solo el servo indicado, al instante");

    /* Sentido: con inclinación +X el brazo S1 sube (Δ > 0); con signo −1 el servo baja. */
    cmd(CMD_INCLINACION, 5.0f, 0, 0, 0, 0);
    sisyphus_procesar(&m, &s);
    const float con_menos = s.servo_deg[0];
    VERIFICAR(con_menos < 92.5f, "signo −1: inc 5 0 baja el ángulo del servo S1 (%.2f)", (double)con_menos);
    cmd(CMD_SIGNO, -1, 1.0f, 0, 0, 0);
    sisyphus_procesar(&m, &s);
    VERIFICAR(s.servo_deg[0] > 92.5f && CERCA(s.servo_deg[0] - 92.5f, 92.5f - con_menos, 1e-3),
              "signo +1 invierte el sentido de los tres");
    cmd(CMD_SIGNO, 1, -1.0f, 0, 0, 0);
    sisyphus_procesar(&m, &s);
    VERIFICAR(sisyphus_estado()->cal.signo[0] == 1.0f && sisyphus_estado()->cal.signo[1] == -1.0f,
              "signo N cambia solo ese servo");
    cmd(CMD_EVENTO, (float)EV_CMD_PAUSA, 0, 0, 0, 0);

    /* Ejes del panel: bola en +X del panel. */
    m = muestra(30.0f, 0.0f);
    for (int k = 0; k < 10; k++) sisyphus_procesar(&m, &s);
    VERIFICAR(CERCA(sisyphus_estado()->x, 30.0, 0.5), "sin corrección: x = +30 (%.1f)",
              (double)sisyphus_estado()->x);
    cmd(CMD_EJES, 0, 1, 0, 0, 0);
    for (int k = 0; k < 10; k++) sisyphus_procesar(&m, &s);
    VERIFICAR(CERCA(sisyphus_estado()->x, -30.0, 0.5), "invertir X: x = −30 (%.1f)",
              (double)sisyphus_estado()->x);
    cmd(CMD_EJES, 1, 0, 0, 0, 0);
    for (int k = 0; k < 10; k++) sisyphus_procesar(&m, &s);
    VERIFICAR(CERCA(sisyphus_estado()->y, 30.0, 0.5) && CERCA(sisyphus_estado()->x, 0.0, 0.5),
              "intercambiar: la X del panel pasa a ser Y");
    cmd(CMD_EJES, 0, 0, 0, 0, 0);
    cmd(CMD_ROTACION, 90.0f, 0, 0, 0, 0);
    for (int k = 0; k < 10; k++) sisyphus_procesar(&m, &s);
    VERIFICAR(CERCA(sisyphus_estado()->y, 30.0, 0.5), "rot 90: +X del panel -> +Y");
    cmd(CMD_ROTACION, 0, 0, 0, 0, 0);

    /* Umbral y área. */
    cmd(CMD_UMBRAL, 2500, 0, 0, 0, 0);
    cmd(CMD_AREA, 160.0f, 120.0f, 0, 0, 0);
    sisyphus_procesar(&m, &s);
    VERIFICAR(sisyphus_estado()->cal.z_umbral == 2500u, "umbral guardado en la calibración");
    VERIFICAR(CERCA(sisyphus_estado()->cal.ancho_mm, 160.0, 1e-4), "área guardada");

    /* Oscilador del PCA9685: un valor razonable se acepta, uno absurdo no. */
    cmd(CMD_OSC, 26.5e6f, 0, 0, 0, 0);
    sisyphus_procesar(&m, &s);
    VERIFICAR(CERCA(sisyphus_estado()->cal.osc_hz, 26.5e6, 1.0), "osc guardado en la calibración");
    cmd(CMD_OSC, 5.0e6f, 0, 0, 0, 0);
    sisyphus_procesar(&m, &s);
    VERIFICAR(CERCA(sisyphus_estado()->cal.osc_hz, 26.5e6, 1.0), "osc fuera de rango rechazado");

    /* Geometría: una válida se acepta, una imposible se rechaza y se conserva la anterior. */
    cmd(CMD_GEOMETRIA, 75.0f, 65.0f, 50.0f, 42.0f, 90.0f);
    sisyphus_procesar(&m, &s);
    VERIFICAR(CERCA(sisyphus_estado()->cal.geo_h, 90.0, 1e-4) && sisyphus_estado()->geo_rechazos == 0u,
              "geometría válida aceptada");
    VERIFICAR(cinematica_inclinacion_max() > 5.0f, "inclinación máxima recalculada (%.1f°)",
              (double)cinematica_inclinacion_max());
    cmd(CMD_GEOMETRIA, 75.0f, 65.0f, 50.0f, 42.0f, 400.0f);
    sisyphus_procesar(&m, &s);
    VERIFICAR(CERCA(sisyphus_estado()->cal.geo_h, 90.0, 1e-4) && sisyphus_estado()->geo_rechazos == 1u,
              "geometría imposible rechazada; se mantiene la anterior");

    /* Rango seguro: manual, recorte y barrido. */
    m = muestra(0, 0);
    cmd(CMD_INCLINACION, 0, 0, 0, 0, 0);
    cmd(CMD_RANGO, 1, 60.0f, 120.0f, 0, 0);
    cmd(CMD_RANGO, 1, 100.0f, 105.0f, 0, 0);          /* angosto: se ignora */
    ciclo(&m, &s);
    VERIFICAR(CERCA(sisyphus_estado()->cal.rango_min_deg[1], 60.0, 1e-4) &&
              CERCA(sisyphus_estado()->cal.rango_max_deg[1], 120.0, 1e-4), "rango N MIN MAX");
    cmd(CMD_SERVO, 1, 130.0f, 0, 0, 0);
    const uint32_t rec0 = sisyphus_estado()->recortes_rango;
    ciclo(&m, &s);
    VERIFICAR(CERCA(s.servo_deg[1], 120.0, 1e-4) && sisyphus_estado()->recortes_rango == rec0 + 1u,
              "servo 2 130 se recorta a 120 y se cuenta (%.1f)", (double)s.servo_deg[1]);
    cmd(CMD_NEUTRO, 0, 140.0f, 0, 0, 0);
    ciclo(&m, &s);
    VERIFICAR(CERCA(s.servo_deg[0], 135.0, 1e-4), "un neutro fuera del rango también se recorta");
    cmd(CMD_NEUTRO, 0, 92.5f, 0, 0, 0);
    cmd(CMD_INCLINACION, 0, 0, 0, 0, 0);
    for (int k = 0; k < 3; k++) ciclo(&m, &s);

    /* Barrido hacia + del servo 1 durante 1 s y aviso de "tocó". */
    cmd(CMD_BARRIDO, 0, 1.0f, 0, 0, 0);
    ciclo(&m, &s);
    VERIFICAR(sisyphus_barrido_activo() == 0, "el barrido empieza");
    for (int k = 0; k < 99; k++) ciclo(&m, &s);
    VERIFICAR(CERCA(s.servo_deg[0], 92.5 + 5.0, 0.05) && CERCA(s.servo_deg[1], 90.0, 1e-3),
              "a 5°/s: 1 s después va 5° más; los otros quietos (%.2f)", (double)s.servo_deg[0]);
    cmd(CMD_BARRIDO, 0, 0, 0, 0, 0);
    ciclo(&m, &s);
    const sisyphus_estado_t *es = sisyphus_estado();
    VERIFICAR(sisyphus_barrido_activo() < 0 && es->barrido_res == BARRIDO_OK, "el aviso termina el barrido");
    VERIFICAR(CERCA(es->cal.rango_max_deg[0], 97.5 - SERVO_RANGO_MARGEN_DEG, 0.05) &&
              CERCA(es->cal.rango_min_deg[0], 45.0, 1e-3),
              "límite = tope − margen; el otro lado intacto (%.2f)", (double)es->cal.rango_max_deg[0]);
    VERIFICAR(CERCA(s.servo_deg[0], 92.5, 1e-3) && s.servo_deg[0] <= es->cal.rango_max_deg[0],
              "el servo vuelve a su neutro (se aleja del tope) (%.2f)", (double)s.servo_deg[0]);

    /* Barrido hacia − del servo 3 sin aviso: se detiene solo en el límite de RF-03. */
    cmd(CMD_BARRIDO, 2, -1.0f, 0, 0, 0);
    for (int k = 0; k < 1200; k++) ciclo(&m, &s);
    VERIFICAR(es->barrido_res == BARRIDO_RF03 && CERCA(es->cal.rango_min_deg[2], 45.0, 1e-3) &&
              CERCA(s.servo_deg[2], 87.0, 1e-3), "sin aviso, el barrido para en 45° (RF-03) y vuelve al neutro (87)");

    /* Cancelación: pausa o motores sueltos en medio del barrido no cambian el rango. */
    const float max3 = es->cal.rango_max_deg[2];
    cmd(CMD_BARRIDO, 2, 1.0f, 0, 0, 0);
    for (int k = 0; k < 20; k++) ciclo(&m, &s);
    cmd(CMD_EVENTO, (float)EV_CMD_PAUSA, 0, 0, 0, 0);
    ciclo(&m, &s);
    VERIFICAR(es->barrido_res == BARRIDO_CANCELADO && es->cal.rango_max_deg[2] == max3,
              "pausa cancela el barrido sin cambios");
    cmd(CMD_BARRIDO, 2, 1.0f, 0, 0, 0);
    ciclo(&m, &s);
    g_servos_on = false;
    ciclo(&m, &s);
    VERIFICAR(es->barrido_res == BARRIDO_CANCELADO, "soltar los motores cancela el barrido");
    cmd(CMD_BARRIDO, 2, 1.0f, 0, 0, 0);
    ciclo(&m, &s);
    VERIFICAR(sisyphus_barrido_activo() < 0, "con los motores sueltos no empieza");
    g_servos_on = true;
    cmd(CMD_EVENTO, (float)EV_CMD_PAUSA, 0, 0, 0, 0);
    ciclo(&m, &s);

    /* Límites del panel por captura. */
    cmd(CMD_LIMITES, 1, 0, 0, 0, 0);
    const float pts[4][2] = { { -80, -60 }, { 80, -60 }, { 80, 60 }, { -80, 60 } };
    for (int k = 0; k < 4; k++) { m = muestra(pts[k][0], pts[k][1]); sisyphus_procesar(&m, &s); }
    cmd(CMD_LIMITES, 0, 0, 0, 0, 0);
    sisyphus_procesar(&m, &s);
    const calibracion_t *v = &sisyphus_estado()->cal;
    VERIFICAR(v->x_min < PANEL_X_CRUDO_MIN + 100 && v->x_max > PANEL_X_CRUDO_MAX - 100,
              "lim: límites capturados (%u..%u)", v->x_min, v->x_max);

    /* La calibración vigente se puede sellar y vuelve a ser válida (lo que hace guardar). */
    r = *v;
    calibracion_sellar(&r);
    VERIFICAR(calibracion_valida(&r), "la calibración modificada se puede guardar");
    VERIFICAR(r.neutro_deg[0] == 92.5f && r.z_umbral == 2500u && r.osc_hz == 26.5e6f &&
              r.rango_min_deg[1] == 60.0f, "y conserva lo ajustado (incluido el rango)");

    /* Fábrica. */
    cmd(CMD_FABRICA, 0, 0, 0, 0, 0);
    sisyphus_procesar(&m, &s);
    VERIFICAR(memcmp(&sisyphus_estado()->cal, &c, sizeof c) == 0, "fabrica vuelve a config_control.h");
    VERIFICAR(CERCA(cinematica_angulo_plano(0), 28.0763, 0.01), "y a la geometría por defecto");

    RESUMEN("test_calibracion");
}
