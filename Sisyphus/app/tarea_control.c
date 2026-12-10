/**
 * @file tarea_control.c
 * @brief Implementación del encadenamiento en tiempo real (ver tarea_control.h).
 */
#include "tarea_control.h"
#include "config_control.h"
#include "panel.h"
#include "pines.h"
#include "servos_pca9685.h"
#include "temporizador.h"

#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"

static int               s_irq_control = -1;
static volatile uint32_t s_ciclos;
static volatile uint32_t s_t_max_us;

/** TIMER_IRQ_0, cada 10 ms: arrancar la medida del panel. */
static void __not_in_flash_func(inicio_periodo)(void)
{
    panel_iniciar_lectura();
}

/** DMA_IRQ_0, al completar la medida: dejar pendiente el ciclo de control. */
static void __not_in_flash_func(fin_adquisicion)(void)
{
    irq_set_pending((uint)s_irq_control);
}

/** IRQ de usuario (prioridad 0x40): un ciclo de control completo. */
static void isr_control(void)
{
    gpio_put(PIN_TEST_CONTROL, 1);
    const uint32_t t0 = temporizador_ahora_us();

    panel_muestra_t m;
    sisyphus_salida_t salida;
    panel_ultima_muestra(&m);
    sisyphus_procesar(&m, &salida);
    servos_escribir(salida.servo_deg);
    panel_fijar_umbral(sisyphus_estado()->cal.z_umbral);   /* por si cambió por comando */
    servos_fijar_osc(sisyphus_estado()->cal.osc_hz);

    const uint32_t dt = temporizador_ahora_us() - t0;
    if (dt > s_t_max_us) s_t_max_us = dt;
    s_ciclos = s_ciclos + 1u;
    gpio_put(PIN_TEST_CONTROL, 0);
}

/**
 * @brief Inicia el núcleo de control, el panel, la IRQ de software y el temporizador.
 * @param cal  calibración inicial (la de la flash o la de config_control.h)
 * @return false si la geometría de esa calibración no tiene solución en plano
 */
bool tarea_control_iniciar(const calibracion_t *cal)
{
    if (!sisyphus_iniciar(cal)) {
        return false;
    }
    s_irq_control = user_irq_claim_unused(true);
    irq_set_exclusive_handler((uint)s_irq_control, isr_control);
    irq_set_priority((uint)s_irq_control, 0x40);
    irq_set_enabled((uint)s_irq_control, true);

    panel_iniciar(fin_adquisicion);
    panel_fijar_umbral(cal->z_umbral);
    temporizador_iniciar(CTRL_PERIODO_US, inicio_periodo);
    return true;
}

/** @brief Ciclos de control completados (el lazo principal lo usa como "latido"). */
uint32_t tarea_control_ciclos(void)
{
    return s_ciclos;
}

/**
 * @brief Copia consistente del estado para la telemetría y reinicia el máximo de tiempo.
 *        Las interrupciones se deshabilitan solo durante la copia (unos µs).
 */
void tarea_control_copiar(sisyphus_estado_t *e, tel_tiempos_t *t)
{
    const uint32_t est = save_and_disable_interrupts();
    *e = *sisyphus_estado();
    t->t_ctrl_max_us = s_t_max_us;
    s_t_max_us = 0u;
    for (unsigned i = 0; i < SERVOS_N; i++) t->servo_deg[i] = servos_angulo(i);
    restore_interrupts(est);

    t->t_panel_us    = panel_duracion_us();
    t->err_panel     = panel_errores();
    t->desbordes     = temporizador_desbordes();
    t->err_servos    = servos_errores();
}
