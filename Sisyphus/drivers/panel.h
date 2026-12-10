/**
 * @file panel.h
 * @brief Lectura de la posición de la bola en el panel resistivo de 4 hilos (183 × 141 mm).
 *
 * Responsabilidades:
 * - Excitar y leer el panel en tres fases por período (X, Y y presión Z), sincronizadas
 *   con la interrupción del temporizador para no mezclar una lectura de X con una de Y.
 * - Entregar las medidas en unidades crudas (0..4095) e indicar si hay contacto.
 * - No filtra, no calibra y no interpreta: solo entrega la medida.
 *
 * Hay dos implementaciones con esta misma interfaz; se elige al compilar
 * (opción CMake SISYPHUS_PANEL):
 * - ADC (por defecto, panel_adc.c): el panel se conecta directo a la Pico. Los pines se
 *   conmutan por SIO, el ADC convierte en ráfaga con FIFO y la DMA guarda las muestras.
 * - XPT2046 (panel_xpt2046.c): el panel se conecta a un digitalizador XPT2046 y este a la
 *   Pico por SPI; la secuencia de comandos se transmite completa por DMA.
 *
 * Esta cabecera no incluye el SDK: la usan también las pruebas en el computador.
 */
#ifndef PANEL_H
#define PANEL_H

#include <stdbool.h>
#include <stdint.h>

/** Una medida completa del panel (un período de control). */
typedef struct {
    uint16_t x;        /**< promedio crudo del eje X (0..4095) */
    uint16_t y;        /**< promedio crudo del eje Y (0..4095) */
    uint16_t za;       /**< presión: lectura baja (X+ en ADC; Z1 en XPT2046) */
    uint16_t zb;       /**< presión: lectura alta (Y+ en ADC; Z2 en XPT2046) */
    uint16_t disp_x;   /**< dispersión (máx − mín) de la ráfaga de X */
    uint16_t disp_y;   /**< dispersión (máx − mín) de la ráfaga de Y */
    bool contacto;     /**< true si la presión indica que algo toca el panel */
} panel_muestra_t;

/** Función llamada (en contexto de interrupción) cuando termina una medida. */
typedef void (*panel_fin_cb_t)(void);

void panel_iniciar(panel_fin_cb_t al_terminar);
void panel_iniciar_lectura(void);
void panel_ultima_muestra(panel_muestra_t *m);
void panel_fijar_umbral(uint16_t umbral);
uint32_t panel_duracion_us(void);
uint32_t panel_errores(void);

#endif /* PANEL_H */
