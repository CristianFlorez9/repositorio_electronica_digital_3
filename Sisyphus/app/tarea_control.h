/**
 * @file tarea_control.h
 * @brief Encadenamiento en tiempo real: temporizador -> panel -> ciclo de control -> servos.
 *
 * Prioridades del NVIC (Cortex-M0+: 4 niveles, menor valor = más prioridad):
 *
 * | IRQ                         | Prioridad | Qué hace                                        |
 * |-----------------------------|-----------|-------------------------------------------------|
 * | TIMER_IRQ_0 / TIMER_IRQ_1   | 0x00      | inicio de período / fin del asentamiento        |
 * | DMA_IRQ_0                   | 0x40      | fin de ráfaga del ADC o de la trama SPI          |
 * | IRQ de usuario (control)    | 0x40      | ciclo de control (PID + cinemática + trama I2C) |
 * | USBCTRL_IRQ y tarea del USB | 0x80      | puerto serial (SDK, prioridad por defecto)      |
 *
 * El ciclo de control corre en una IRQ "de software": las IRQ 26 a 31 del RP2040 no están
 * conectadas a ningún periférico y solo se disparan escribiendo en NVIC_ISPR
 * (irq_set_pending). La ISR de la DMA, al terminar la medida, la deja pendiente. Así:
 * - las ISR de hardware siguen siendo cortas (solo conmutan pines y mueven datos);
 * - el control se ejecuta exactamente una vez por período, sincronizado con la medida,
 *   sin depender de qué esté haciendo el lazo principal;
 * - el temporizador (0x00) puede interrumpirlo para empezar el muestreo siguiente, pero el
 *   USB (0x80) nunca lo retrasa. La DMA comparte su nivel (0x40): no se anidan, y la
 *   ráfaga que termina deja pendiente el control, que corre al salir la ISR de la DMA.
 *
 * La trama I2C hacia el PCA9685 tampoco ocupa a la CPU: la mueve un canal de DMA.
 *
 * GPIO_TEST (GP16) queda en alto mientras corre el ciclo de control (PA-01, RNF-03) y
 * GP17 mientras se adquiere el panel.
 */
#ifndef TAREA_CONTROL_H
#define TAREA_CONTROL_H

#include <stdbool.h>
#include <stdint.h>
#include "sisyphus.h"
#include "telemetria.h"

bool     tarea_control_iniciar(const calibracion_t *cal);
uint32_t tarea_control_ciclos(void);
void     tarea_control_copiar(sisyphus_estado_t *e, tel_tiempos_t *t);

#endif /* TAREA_CONTROL_H */
