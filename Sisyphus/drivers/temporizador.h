/**
 * @file temporizador.h
 * @brief Interrupción periódica de hardware que fija el período de muestreo.
 *
 * - Alarma 0 del timer del RP2040: período fijo (100 Hz). La siguiente alarma se programa
 *   en tiempo absoluto (objetivo += período), no "ahora + período", para que la latencia de
 *   la ISR no se acumule como deriva: el período medio es exacto.
 * - Alarma 1: retardo de una sola vez, que usa el driver del panel para esperar el
 *   asentamiento eléctrico tras conmutar los pines.
 * - Las ISR están en RAM, tienen la máxima prioridad del NVIC y solo llaman al callback.
 * - Si un objetivo ya pasó (período perdido), se cuenta como desborde y se reprograma.
 *
 * El timer del RP2040 cuenta microsegundos a partir del tick de 1 MHz; la alarma dispara
 * cuando los 32 bits bajos (TIMERAWL) coinciden con el registro ALARMn.
 *
 * La alarma 3 queda libre para el alarm pool del SDK (no se usa en este firmware).
 */
#ifndef TEMPORIZADOR_H
#define TEMPORIZADOR_H

#include <stdint.h>
#include "hardware/structs/timer.h"

typedef void (*temporizador_cb_t)(void);

void     temporizador_iniciar(uint32_t periodo_us, temporizador_cb_t al_vencer);
void     temporizador_retardo(uint32_t us, temporizador_cb_t al_vencer);
uint32_t temporizador_desbordes(void);

/** @brief Tiempo actual en µs (32 bits bajos del timer, lectura sin bloqueo). */
static inline uint32_t temporizador_ahora_us(void)
{
    return timer_hw->timerawl;
}

#endif /* TEMPORIZADOR_H */
