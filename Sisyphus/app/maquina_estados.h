/**
 * @file maquina_estados.h
 * @brief Modos de operación del sistema.
 *
 * Modos:
 * - INIT (calibración): servos en posición plana. El comando `cal` registra la posición
 *   de la bola como origen (x0, y0) y pasa a RUN. Sin bola, el origen queda en el centro
 *   del panel y el sistema espera la bola en PAUSE.
 * - RUN (control): lazo PID activo a 100 Hz.
 * - PAUSE (seguridad): servos a plano y acumulador integral en pausa (congelado: conserva
 *   la compensación del desnivel de la plataforma, pero no integra). Causas:
 *   sin bola durante más de 500 ms (RF-05; se reanuda sola al volver la bola) o pausa
 *   manual (comando `pausa`; se reanuda con `run`).
 * - MANUAL: inclinación o ángulo de servo fijados por el puerto serial, para calibrar el
 *   montaje.
 *
 * Todos los eventos llegan como comandos del puerto serial (USB de la Pico). `cal`
 * redefine el origen donde está la bola (RF-04) en cualquier modo.
 *
 * Independiente del hardware. Se ejecuta solo en el contexto del ciclo de control,
 * así que no necesita protección contra concurrencia.
 */
#ifndef MAQUINA_ESTADOS_H
#define MAQUINA_ESTADOS_H

#include <stdbool.h>
#include <stdint.h>

/** Modos de operación (el valor numérico aparece en la telemetría). */
typedef enum {
    MODO_INIT   = 0,
    MODO_RUN    = 1,
    MODO_PAUSE  = 2,
    MODO_MANUAL = 3
} modo_t;

/** Motivo de la pausa. */
typedef enum {
    PAUSA_NINGUNA  = 0,
    PAUSA_SIN_BOLA = 1,
    PAUSA_MANUAL   = 2
} causa_pausa_t;

/** Eventos externos (comandos del puerto serial). */
typedef enum {
    EV_CMD_CAL,        /**< `cal`: origen = posición de la bola (y arranca desde INIT) */
    EV_CMD_RUN,
    EV_CMD_PAUSA,
    EV_CMD_INIT,
    EV_CMD_MANUAL
} evento_t;

/** Acciones que la máquina pide al ciclo de control (máscara de bits). */
enum {
    ACC_NINGUNA       = 0u,
    ACC_RECALIBRAR    = 1u << 0,  /**< origen := posición actual de la bola */
    ACC_ORIGEN_CENTRO = 1u << 1,  /**< origen := centro del panel */
    ACC_REINICIAR_PID = 1u << 2,  /**< borrar integral y derivada (INIT, MANUAL) */
    ACC_CONGELAR_PID  = 1u << 3   /**< conservar el integral, olvidar la derivada */
};

void          estados_iniciar(void);
uint32_t      estados_evento(evento_t ev, bool hay_bola);
uint32_t      estados_tick(bool hay_bola);
modo_t        estados_modo(void);
causa_pausa_t estados_causa(void);
bool          estados_controlar(void);

#endif /* MAQUINA_ESTADOS_H */
