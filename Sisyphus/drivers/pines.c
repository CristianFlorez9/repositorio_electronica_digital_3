/**
 * @file pines.c
 * @brief Pines de prueba para el osciloscopio y LED de la placa.
 *
 * Los pines de prueba se manejan con los registros SIO de set y clear (gpio_put en línea),
 * que toman un ciclo y no alteran el tiempo medido.
 *
 * El LED de la placa indica el modo con su parpadeo:
 * INIT = 1 destello por segundo, RUN = encendido, PAUSE = parpadeo rápido,
 * MANUAL = 2 destellos por segundo.
 */
#include "pines.h"
#include <stdbool.h>
#include "hardware/gpio.h"

void pines_iniciar(void)
{
    const uint32_t mascara = (1u << PIN_TEST_CONTROL) | (1u << PIN_TEST_PANEL) |
                             (1u << PIN_LED_PLACA);
    gpio_init_mask(mascara);
    gpio_clr_mask(mascara);
    gpio_set_dir_out_masked(mascara);
}

/** @brief Actualiza el LED de la placa según el modo (valores de modo_t). */
void led_placa_mostrar(uint32_t modo, uint32_t ahora_ms)
{
    const uint32_t t = ahora_ms % 1000u;
    bool on;
    switch (modo) {
    case 0u: on = t < 100u; break;                          /* INIT */
    case 1u: on = true; break;                              /* RUN */
    case 2u: on = ((ahora_ms / 125u) & 1u) != 0u; break;    /* PAUSE */
    case 3u: on = (t < 100u) || (t >= 250u && t < 350u); break; /* MANUAL */
    default: on = false; break;
    }
    gpio_put(PIN_LED_PLACA, on);
}
