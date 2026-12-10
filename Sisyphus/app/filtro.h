/**
 * @file filtro.h
 * @brief Suavizado de la posición medida antes del PID (el panel resistivo es ruidoso).
 *
 * - Pasa-bajas de primer orden por canal: y[k] = y[k−1] + α·(x[k] − y[k−1]).
 * - Rechazo de saltos: una muestra que se aleja más de salto_max del valor filtrado en un
 *   solo período es físicamente imposible para la bola (sería > 3 m/s) y se descarta.
 * - Cada instancia guarda su propio estado; se reinicia cuando la bola se retira, para no
 *   arrastrar valores viejos al volver a ponerla.
 * - Independiente del hardware (test/test_filtro.c).
 */
#ifndef FILTRO_H
#define FILTRO_H

#include <stdbool.h>

/** Estado de un canal del filtro. */
typedef struct {
    float alfa;       /**< 0 < α ≤ 1; 1 = sin filtrar */
    float salto_max;  /**< diferencia máxima aceptada en un período */
    float y;          /**< salida filtrada */
    bool  iniciado;   /**< false hasta recibir la primera muestra */
    unsigned rechazos;/**< muestras descartadas seguidas */
    bool  reiniciado; /**< true si la última muestra reinició el filtro (salto real) */
} filtro_t;

void  filtro_iniciar(filtro_t *f, float alfa, float salto_max);
void  filtro_reiniciar(filtro_t *f);
bool  filtro_actualizar(filtro_t *f, float x);
float filtro_valor(const filtro_t *f);

#endif /* FILTRO_H */
