/**
 * @file cinematica.h
 * @brief Cinemática inversa de la plataforma 3-RRS: inclinación deseada -> ángulo de cada brazo.
 *
 * - Recibe las salidas de los dos PID (inclinación en X e Y, en grados).
 * - Calcula el ángulo de cada uno de los 3 brazos, dispuestos a 0°, 120° y 240°.
 * - Limita el módulo de la inclinación al máximo pedido y al máximo alcanzable con la
 *   geometría real (este último se calcula al iniciar).
 * - Independiente del hardware: se prueba en el computador (test/test_cinematica.c).
 *
 * Modelo (el mismo del proyecto de referencia, reescrito en forma geométrica):
 * el centro de la plataforma queda fijo en P = (0, 0, h) y su normal es
 * n ∝ (−tan θx, −tan θy, 1), es decir, la pendiente de la plataforma en X es tan θx.
 * La rótula superior del brazo i está en el plano vertical del brazo, a distancia lp de P
 * sobre la plataforma. El codo se halla como la intersección de dos circunferencias en
 * ese plano vertical: radio l2 alrededor del eje del servo y radio l1 alrededor de la rótula.
 *
 * Convención: θx > 0 levanta el lado +X; θy > 0 levanta el lado +Y.
 * El ángulo de brazo se entrega como diferencia respecto a la plataforma plana
 * (positivo = brazo hacia arriba).
 */
#ifndef CINEMATICA_H
#define CINEMATICA_H

#include <stdbool.h>

#define CINEMATICA_BRAZOS 3

/** Geometría de la plataforma, en mm. */
typedef struct {
    float lp;          /**< radio de la plataforma (centro a rótula) */
    float l1;          /**< longitud de la varilla superior (rótula a codo) */
    float l2;          /**< longitud del brazo del servo (eje a codo) */
    float lb;          /**< radio de la base (centro a eje del servo) */
    float h;           /**< altura de trabajo del centro de la plataforma */
    bool  codo_afuera; /**< elección de la rama de la solución */
} cinematica_geom_t;

bool  cinematica_iniciar(const cinematica_geom_t *g, float incl_max_pedida_deg);
bool  cinematica_resolver(float incl_x_deg, float incl_y_deg,
                          float delta_brazo_deg[CINEMATICA_BRAZOS]);
void  cinematica_limitar(float *incl_x_deg, float *incl_y_deg);
float cinematica_inclinacion_max(void);
float cinematica_angulo_plano(unsigned brazo);

/* Para las pruebas: ángulo absoluto del brazo y posición de la rótula. */
bool  cinematica_brazo(unsigned brazo, float incl_x_deg, float incl_y_deg,
                       float *theta_deg, float rotula[3]);

#endif /* CINEMATICA_H */
