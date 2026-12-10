/**
 * @file temporizador.c
 * @brief Implementación del temporizador por registros (ver temporizador.h).
 *
 * Registros del bloque TIMER usados:
 * - TIMERAWL: contador de µs (lectura sin enclavamiento).
 * - ALARM0, ALARM1: escribirlos arma la alarma correspondiente.
 * - INTE: habilitación de la interrupción de cada alarma.
 * - INTR: escribir 1 en el bit borra la interrupción pendiente.
 */
#include "temporizador.h"
#include "hardware/timer.h"
#include "hardware/irq.h"

#define ALARMA_PERIODO 0u
#define ALARMA_RETARDO 1u
/** Si el objetivo está a menos de esto, ya no se alcanza a armar la alarma a tiempo. */
#define MARGEN_US      3u

static temporizador_cb_t s_cb_periodo;
static temporizador_cb_t s_cb_retardo;
static uint32_t          s_periodo_us;
static uint32_t          s_objetivo;
static volatile uint32_t s_desbordes;

static void __not_in_flash_func(isr_periodo)(void)
{
    timer_hw->intr = 1u << ALARMA_PERIODO;           /* reconocer la interrupción */

    s_objetivo += s_periodo_us;
    const uint32_t ahora = timer_hw->timerawl;
    if ((int32_t)(s_objetivo - ahora) < (int32_t)MARGEN_US) {
        /* Se perdió al menos un período: se cuenta y se reprograma hacia adelante. */
        s_desbordes++;
        s_objetivo = ahora + s_periodo_us;
    }
    timer_hw->alarm[ALARMA_PERIODO] = s_objetivo;    /* armar la siguiente */

    s_cb_periodo();
}

static void __not_in_flash_func(isr_retardo)(void)
{
    timer_hw->intr = 1u << ALARMA_RETARDO;
    s_cb_retardo();
}

/**
 * @brief Arranca la interrupción periódica.
 * @param periodo_us  período en µs (10 000 para 100 Hz)
 * @param al_vencer   función llamada en la ISR al inicio de cada período
 */
void temporizador_iniciar(uint32_t periodo_us, temporizador_cb_t al_vencer)
{
    s_periodo_us = periodo_us;
    s_cb_periodo = al_vencer;

    hardware_alarm_claim(ALARMA_PERIODO);
    hardware_alarm_claim(ALARMA_RETARDO);

    const uint irq_p = hardware_alarm_get_irq_num(ALARMA_PERIODO);
    const uint irq_r = hardware_alarm_get_irq_num(ALARMA_RETARDO);
    irq_set_exclusive_handler(irq_p, isr_periodo);
    irq_set_exclusive_handler(irq_r, isr_retardo);
    irq_set_priority(irq_p, 0x00);   /* máxima prioridad: el muestreo no debe esperar */
    irq_set_priority(irq_r, 0x00);

    hw_set_bits(&timer_hw->inte, (1u << ALARMA_PERIODO) | (1u << ALARMA_RETARDO));
    irq_set_enabled(irq_r, true);
    irq_set_enabled(irq_p, true);

    s_objetivo = timer_hw->timerawl + periodo_us;
    timer_hw->alarm[ALARMA_PERIODO] = s_objetivo;
}

/**
 * @brief Programa una llamada única dentro de `us` microsegundos (alarma 1).
 *        Se usa desde otras ISR; no bloquea.
 */
void __not_in_flash_func(temporizador_retardo)(uint32_t us, temporizador_cb_t al_vencer)
{
    if (us < MARGEN_US) us = MARGEN_US;
    s_cb_retardo = al_vencer;
    timer_hw->alarm[ALARMA_RETARDO] = timer_hw->timerawl + us;
}

uint32_t temporizador_desbordes(void)
{
    return s_desbordes;
}
