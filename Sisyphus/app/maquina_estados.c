/**
 * @file maquina_estados.c
 * @brief Implementación de la máquina de estados (ver maquina_estados.h).
 */
#include "maquina_estados.h"
#include "config_control.h"

#define TICKS_SIN_BOLA     ((TIEMPO_SIN_BOLA_MS * CTRL_FRECUENCIA_HZ) / 1000u)
#define TICKS_BOLA_ESTABLE ((TIEMPO_BOLA_ESTABLE_MS * CTRL_FRECUENCIA_HZ) / 1000u)

static modo_t        s_modo;
static causa_pausa_t s_causa;
static uint32_t      s_ticks_sin_bola;
static uint32_t      s_ticks_con_bola;

static uint32_t entrar_pausa(causa_pausa_t causa)
{
    s_modo  = MODO_PAUSE;
    s_causa = causa;
    s_ticks_con_bola = 0u;
    return ACC_CONGELAR_PID;
}

static uint32_t entrar_run(void)
{
    s_modo  = MODO_RUN;
    s_causa = PAUSA_NINGUNA;
    s_ticks_sin_bola = 0u;
    return ACC_CONGELAR_PID;
}

/** Arrancar el control si hay bola; si no, esperarla en PAUSE. */
static uint32_t arrancar(bool hay_bola)
{
    return hay_bola ? entrar_run() : entrar_pausa(PAUSA_SIN_BOLA);
}

void estados_iniciar(void)
{
    s_modo  = MODO_INIT;
    s_causa = PAUSA_NINGUNA;
    s_ticks_sin_bola = 0u;
    s_ticks_con_bola = 0u;
}

/**
 * @brief Atiende un evento recibido por el puerto serial.
 * @return acciones (ACC_*) que debe ejecutar el ciclo de control
 */
uint32_t estados_evento(evento_t ev, bool hay_bola)
{
    switch (ev) {
    case EV_CMD_CAL:
        if (s_modo == MODO_INIT) {
            if (hay_bola) return ACC_RECALIBRAR | arrancar(true);
            return ACC_ORIGEN_CENTRO | arrancar(false);
        }
        /* RF-04: en cualquier otro modo, redefinir el origen donde está la bola. */
        return hay_bola ? (ACC_RECALIBRAR | ACC_CONGELAR_PID) : ACC_NINGUNA;

    case EV_CMD_RUN:
        return arrancar(hay_bola);

    case EV_CMD_PAUSA:
        return entrar_pausa(PAUSA_MANUAL);

    case EV_CMD_INIT:
        estados_iniciar();
        return ACC_REINICIAR_PID;

    case EV_CMD_MANUAL:
        s_modo  = MODO_MANUAL;
        s_causa = PAUSA_NINGUNA;
        return ACC_REINICIAR_PID;

    default:
        return ACC_NINGUNA;
    }
}

/**
 * @brief Se llama una vez por período de control con la validez de la medida.
 *
 * Implementa RF-05 (sin bola > 500 ms -> PAUSE con plataforma plana) y la reanudación
 * automática cuando la bola vuelve y permanece 300 ms.
 */
uint32_t estados_tick(bool hay_bola)
{
    if (s_modo == MODO_RUN) {
        if (hay_bola) {
            s_ticks_sin_bola = 0u;
        } else if (++s_ticks_sin_bola >= TICKS_SIN_BOLA) {
            return entrar_pausa(PAUSA_SIN_BOLA);
        }
    } else if (s_modo == MODO_PAUSE && s_causa == PAUSA_SIN_BOLA) {
        if (!hay_bola) {
            s_ticks_con_bola = 0u;
        } else if (++s_ticks_con_bola >= TICKS_BOLA_ESTABLE) {
            return entrar_run();
        }
    }
    return ACC_NINGUNA;
}

modo_t        estados_modo(void)      { return s_modo; }
causa_pausa_t estados_causa(void)     { return s_causa; }
/** @brief true si el ciclo debe ejecutar el PID; false si debe mantener la plataforma plana. */
bool          estados_controlar(void) { return s_modo == MODO_RUN; }
