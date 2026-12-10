/**
 * @file test_lazo.c
 * @brief Simulación en lazo cerrado con el núcleo de control real (app/sisyphus.c).
 *
 * Se ejecuta el mismo código que corre en la Pico (sisyphus_procesar, PID, filtro, máquina
 * de estados y cinemática) contra un modelo de la planta:
 *
 * - Bola maciza que rueda sin deslizar: ẍ = −(5/7)·g·sen θx − c·ẋ (θx > 0 levanta +X).
 * - Servos: la consigna se refresca a 50 Hz (período del PWM), con retardo de primer
 *   orden de 40 ms y velocidad máxima de inclinación de 230 °/s.
 * - Plataforma desnivelada 0,5° en X (para que el integral tenga trabajo).
 * - Panel: conversión inversa de la calibración, ruido gaussiano de 4 cuentas (≈ 0,2 mm)
 *   y cuantización a 12 bits. Se mide al inicio de cada período de 10 ms.
 *
 * Escenarios y criterios (requisitos del informe):
 * 1. Escalón de 5 cm: tiempo de asentamiento a ±5 mm < 3 s (RNF-02).
 * 2. Error en estado estacionario < 10 mm (RNF-01).
 * 3. Escalón diagonal (30, −40) mm.
 * 4. Retiro de la bola: PAUSE y plataforma plana a los 500 ms (RF-05).
 * 5. Regreso de la bola: reanuda solo a los 300 ms y se asienta.
 * 6. Seguimiento de un círculo de 30 mm en 4 s.
 * 7. Recalibración del origen con la bola fuera del centro (RF-04, comando `cal`).
 * 8. Pausa manual que no se reanuda sola, y reanudación con `run`.
 *
 * Con el argumento "csv" escribe la simulación completa en lazo.csv.
 */
#include "prueba.h"
#include "sisyphus.h"
#include "config_control.h"
#include "calibracion.h"
#include <stdlib.h>
#include <string.h>

#define G_MM_S2      9810.0
#define DT_SIM       0.001          /* paso de integración: 1 ms */
#define PASOS_CTRL   10             /* control cada 10 ms */
#define PASOS_PWM    20             /* PWM de 50 Hz */
#define TAU_SERVO    0.040
#define VEL_INCL_MAX 230.0          /* °/s */
#define DESNIVEL_X   2.0            /* ° (medido en el montaje: ≈ 2° con nivel de burbuja) */
#define DESNIVEL_Y   1.0            /* ° */
#define RUIDO_CUENTAS 4.0

typedef struct {
    double x, y, vx, vy;            /* bola (mm, mm/s), marco de la plataforma */
    double tx, ty;                  /* inclinación real (°) */
    double cx, cy;                  /* consigna retenida por el PWM */
    bool   presente;
} planta_t;

static double gauss(void)
{
    const double u1 = ((double)rand() + 1.0) / ((double)RAND_MAX + 2.0);
    const double u2 = ((double)rand() + 1.0) / ((double)RAND_MAX + 2.0);
    return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

static uint16_t a_crudo(double mm, int mn, int mx, double largo)
{
    double c = 0.5 * (mn + mx) + mm * (mx - mn) / largo + RUIDO_CUENTAS * gauss();
    if (c < 0) c = 0;
    if (c > 4095) c = 4095;
    return (uint16_t)lround(c);
}

static panel_muestra_t medir(const planta_t *p)
{
    panel_muestra_t m;
    memset(&m, 0, sizeof m);
    if (!p->presente) {
        m.x = (uint16_t)(rand() % 4096); m.y = (uint16_t)(rand() % 4096);
        m.za = 0; m.zb = 4095; m.disp_x = 900; m.disp_y = 900; m.contacto = false;
        return m;
    }
    m.x = a_crudo(p->x, PANEL_X_CRUDO_MIN, PANEL_X_CRUDO_MAX, PANEL_ANCHO_MM);
    m.y = a_crudo(p->y, PANEL_Y_CRUDO_MIN, PANEL_Y_CRUDO_MAX, PANEL_ALTO_MM);
    m.za = 1500; m.zb = 2100;           /* Zb − Za = 600: contacto firme */
    m.disp_x = 15; m.disp_y = 15;
    m.contacto = true;
    return m;
}

static void avanzar_planta(planta_t *p, int paso)
{
    if (paso % PASOS_PWM == 0) {        /* el servo recibe la consigna nueva cada 20 ms */
        const sisyphus_estado_t *e = sisyphus_estado();
        p->cx = e->ux;
        p->cy = e->uy;
    }
    const double lim = VEL_INCL_MAX * DT_SIM;
    double dx = (p->cx - p->tx) * DT_SIM / TAU_SERVO;
    double dy = (p->cy - p->ty) * DT_SIM / TAU_SERVO;
    if (dx > lim)  dx = lim;
    if (dx < -lim) dx = -lim;
    if (dy > lim)  dy = lim;
    if (dy < -lim) dy = -lim;
    p->tx += dx;
    p->ty += dy;
    if (!p->presente) return;
    const double k = 5.0 / 7.0 * G_MM_S2;
    const double ax = -k * sin((p->tx + DESNIVEL_X) * M_PI / 180.0) - 0.3 * p->vx;
    const double ay = -k * sin((p->ty + DESNIVEL_Y) * M_PI / 180.0) - 0.3 * p->vy;
    p->vx += ax * DT_SIM; p->vy += ay * DT_SIM;
    p->x  += p->vx * DT_SIM; p->y += p->vy * DT_SIM;
}

static void evento(evento_t ev)
{
    const sisyphus_cmd_t c = { CMD_EVENTO, (float)ev, 0, 0, 0, 0 };
    sisyphus_enviar(&c);
}

static FILE *g_csv;
static planta_t P;
static int g_paso;

/** Simula `seg` segundos. */
static void simular(double seg)
{
    const int n = (int)lround(seg / DT_SIM);
    for (int k = 0; k < n; k++, g_paso++) {
        if (g_paso % PASOS_CTRL == 0) {
            const panel_muestra_t m = medir(&P);
            sisyphus_salida_t s;
            sisyphus_procesar(&m, &s);
            if (g_csv) {
                const sisyphus_estado_t *e = sisyphus_estado();
                fprintf(g_csv, "%.3f,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f\n",
                        g_paso * DT_SIM, e->modo, P.x - e->x0, P.y - e->y0, e->x, e->y,
                        e->ref_x, e->ref_y, e->ux, e->uy, P.tx, P.ty);
            }
        }
        avanzar_planta(&P, g_paso);
    }
}

static double radio(void)
{
    const sisyphus_estado_t *e = sisyphus_estado();
    return hypot(P.x - e->x0 - e->ref_x, P.y - e->y0 - e->ref_y);
}

/** Tiempo hasta quedar dentro de ±tol mm sin volver a salir (simula `max_s`). */
static double asentamiento(double tol, double max_s)
{
    double t_entrada = -1.0;
    const int n = (int)lround(max_s / (PASOS_CTRL * DT_SIM));
    for (int k = 0; k < n; k++) {
        simular(PASOS_CTRL * DT_SIM);
        const double r = radio();
        if (r <= tol) { if (t_entrada < 0) t_entrada = (k + 1) * PASOS_CTRL * DT_SIM; }
        else t_entrada = -1.0;
    }
    return t_entrada;
}

static double error_max(double seg)
{
    double emax = 0.0;
    const int n = (int)lround(seg / (PASOS_CTRL * DT_SIM));
    for (int k = 0; k < n; k++) {
        simular(PASOS_CTRL * DT_SIM);
        if (radio() > emax) emax = radio();
    }
    return emax;
}

int main(int argc, char **argv)
{
    srand(7);
    if (argc > 1 && !strcmp(argv[1], "csv")) {
        g_csv = fopen("lazo.csv", "w");
        fprintf(g_csv, "t,modo,x_real,y_real,x_med,y_med,ref_x,ref_y,ux,uy,tx_real,ty_real\n");
    }
    calibracion_t cal;
    calibracion_por_defecto(&cal);
    VERIFICAR(sisyphus_iniciar(&cal), "inicio");
    memset(&P, 0, sizeof P);
    P.presente = true;
    P.x = 3.0; P.y = -2.0;                       /* la bola puesta "en el centro" a mano */

    /* INIT: plataforma plana mientras no se pulse (la bola rueda por el desnivel). */
    simular(0.05);
    VERIFICAR(sisyphus_estado()->modo == MODO_INIT, "arranca en INIT");
    evento(EV_CMD_CAL);                          /* origen = posición de la bola, RUN */
    simular(0.02);
    VERIFICAR(sisyphus_estado()->modo == MODO_RUN, "cal en INIT -> RUN");
    simular(3.0);
    printf("  origen fijado en (%.1f, %.1f) mm\n", (double)sisyphus_estado()->x0,
           (double)sisyphus_estado()->y0);

    /* 1. Escalón de 5 cm: se levanta la bola 0,2 s y se pone 50 mm a la derecha. */
    const sisyphus_estado_t *e = sisyphus_estado();
    P.presente = false;
    simular(0.2);
    P.presente = true;
    P.x = e->x0 + 50.0; P.y = e->y0; P.vx = P.vy = 0.0;
    double ts = asentamiento(5.0, 8.0);
    printf("  escalón 50 mm: asentamiento a ±5 mm = %.2f s\n", ts);
    VERIFICAR(ts > 0 && ts < 3.0, "RNF-02: asentamiento < 3 s (%.2f s)", ts);

    /* 2. Estado estacionario. */
    double emax = error_max(3.0);
    printf("  error máximo en régimen (3 s): %.2f mm\n", emax);
    VERIFICAR(emax < 10.0, "RNF-01: error estacionario < 10 mm (%.2f)", emax);
    VERIFICAR(fabs((double)sisyphus_estado()->ix) > 0.2,
              "el integral compensa el desnivel (I = %.2f°)", (double)sisyphus_estado()->ix);

    /* 3. Escalón diagonal sin perder el contacto (empujón brusco). */
    P.x = e->x0 + 30.0; P.y = e->y0 - 40.0; P.vx = P.vy = 0.0;
    ts = asentamiento(5.0, 8.0);
    printf("  escalón diagonal (30, −40): asentamiento = %.2f s\n", ts);
    VERIFICAR(ts > 0 && ts < 3.0, "diagonal < 3 s");

    /* 4. Retiro de la bola (RF-05). */
    P.presente = false;
    int t_pausa = -1, t_plano = -1;
    for (int k = 1; k <= 100; k++) {
        simular(0.01);
        if (t_pausa < 0 && sisyphus_estado()->modo == MODO_PAUSE) t_pausa = k * 10;
        if (t_plano < 0 && t_pausa > 0 && fabs(P.tx) < 0.2 && fabs(P.ty) < 0.2) t_plano = k * 10;
    }
    printf("  retiro: PAUSE a los %d ms, plataforma plana (±0,2°) a los %d ms\n", t_pausa, t_plano);
    VERIFICAR(t_pausa >= 500 && t_pausa <= 510, "RF-05: PAUSE a los 500 ms (%d)", t_pausa);
    VERIFICAR(sisyphus_estado()->causa == PAUSA_SIN_BOLA, "causa = sin bola");

    /* 5. Regreso de la bola. */
    P.presente = true; P.x = e->x0 + 20.0; P.y = e->y0 + 20.0; P.vx = P.vy = 0.0;
    int t_run = -1;
    for (int k = 1; k <= 60 && t_run < 0; k++) {
        simular(0.01);
        if (sisyphus_estado()->modo == MODO_RUN) t_run = k * 10;
    }
    printf("  regreso: RUN a los %d ms\n", t_run);
    VERIFICAR(t_run >= 300 && t_run <= 320, "reanuda a los 300 ms (%d)", t_run);
    ts = asentamiento(5.0, 6.0);
    VERIFICAR(ts > 0 && ts < 3.5, "se asienta tras el regreso (%.2f s)", ts);

    /* 6. Círculo de 30 mm en 4 s. */
    const sisyphus_cmd_t circ = { CMD_CIRCULO, 30.0f, 4.0f, 0, 0, 0 };
    sisyphus_enviar(&circ);
    simular(4.0);                                /* transitorio */
    double s2 = 0; int n = 0;
    for (int k = 0; k < 800; k++) { simular(0.01); s2 += radio() * radio(); n++; }
    const double rms = sqrt(s2 / n);
    printf("  círculo r = 30 mm, T = 4 s: error RMS = %.1f mm\n", rms);
    VERIFICAR(rms < 12.0, "seguimiento del círculo (RMS %.1f mm)", rms);
    const sisyphus_cmd_t parar = { CMD_CIRCULO, 0.0f, 0.0f, 0, 0, 0 };
    sisyphus_enviar(&parar);
    simular(4.0);

    /* 7. Recalibración del origen (RF-04): la bola fuera del centro pasa a ser el origen. */
    const sisyphus_cmd_t ref = { CMD_REFERENCIA, 25.0f, 10.0f, 0, 0, 0 };
    sisyphus_enviar(&ref);
    simular(4.0);
    const float x0_ant = sisyphus_estado()->x0;
    evento(EV_CMD_CAL);
    simular(0.02);
    printf("  recalibración: origen x0 %.1f -> %.1f mm\n", (double)x0_ant, (double)sisyphus_estado()->x0);
    VERIFICAR(fabs((double)(sisyphus_estado()->x0 - x0_ant) - 25.0) < 3.0, "RF-04: origen redefinido");
    emax = error_max(3.0);
    VERIFICAR(emax < 6.0, "se queda en el nuevo origen (%.2f mm)", emax);

    /* 8. Pausa y reanudación manual por comando. */
    evento(EV_CMD_PAUSA);
    simular(0.02);
    VERIFICAR(sisyphus_estado()->modo == MODO_PAUSE && sisyphus_estado()->causa == PAUSA_MANUAL,
              "pausa -> PAUSE manual");
    simular(1.0);
    VERIFICAR(sisyphus_estado()->modo == MODO_PAUSE, "la pausa manual no se reanuda sola");
    evento(EV_CMD_RUN);
    simular(0.02);
    VERIFICAR(sisyphus_estado()->modo == MODO_RUN, "run -> RUN");
    VERIFICAR(sisyphus_estado()->sin_solucion == 0u, "la cinemática siempre tuvo solución");

    if (g_csv) fclose(g_csv);
    RESUMEN("test_lazo");
}
