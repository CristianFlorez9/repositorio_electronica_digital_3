/**
 * @file calibracion.h
 * @brief Todos los valores que se ajustan en el laboratorio, en una sola estructura.
 *
 * Flujo:
 * - Al arrancar se lee el registro guardado en la flash. Si no hay registro, o si su
 *   versión o su CRC no coinciden, se usan los valores de config_control.h.
 * - Durante la calibración cada comando del puerto serial cambia el valor en RAM y el efecto es
 *   inmediato (no hay que recompilar).
 * - El comando `guardar` escribe la estructura completa en el último sector de la flash;
 *   desde ese momento es la que se carga al encender.
 * - `fabrica` vuelve a los valores de config_control.h (en RAM; `guardar` los fija).
 *
 * Este módulo no toca el hardware: el driver memoria_flash solo mueve los bytes.
 */
#ifndef CALIBRACION_H
#define CALIBRACION_H

#include <stdbool.h>
#include <stdint.h>

#define CALIBRACION_MAGIA   0x53495359u  /**< "SISY" */
#define CALIBRACION_VERSION 3u           /**< subir si cambia la estructura (2: PCA9685, 3: rango) */

/** Calibración completa. Se guarda tal cual en la flash. */
typedef struct {
    uint32_t magia;          /**< CALIBRACION_MAGIA */
    uint32_t version;        /**< CALIBRACION_VERSION */
    uint32_t tam;            /**< sizeof(calibracion_t) */

    /* Control */
    float kp, ki, kd;        /**< ganancias PID (ambos ejes) */
    float alfa;              /**< filtro de posición */

    /* Panel */
    uint16_t x_min, x_max;   /**< lecturas crudas en los bordes del área activa */
    uint16_t y_min, y_max;
    uint16_t z_umbral;       /**< umbral de contacto (ver panel.h) */
    uint8_t  intercambiar_xy;/**< 1 = intercambiar ejes del panel */
    uint8_t  invertir_x;     /**< 1 = invertir X (tras el intercambio) */
    uint8_t  invertir_y;     /**< 1 = invertir Y */
    uint8_t  reservado[3];
    float    rotacion_deg;   /**< giro fino del panel */
    float    ancho_mm;       /**< área activa del panel */
    float    alto_mm;

    /* Servos */
    float neutro_deg[3];     /**< ángulo de servo con la plataforma plana */
    float signo[3];          /**< +1 o −1: sentido de montaje */
    float osc_hz;            /**< oscilador real del PCA9685 */
    float rango_min_deg[3];  /**< rango seguro de cada servo (comando `rango`) */
    float rango_max_deg[3];

    /* Geometría 3-RRS (mm) */
    float geo_lp, geo_l1, geo_l2, geo_lb, geo_h;

    uint32_t crc;            /**< CRC-32 de todo lo anterior */
} calibracion_t;

void     calibracion_por_defecto(calibracion_t *c);
void     calibracion_sellar(calibracion_t *c);
bool     calibracion_valida(const calibracion_t *c);
uint32_t calibracion_crc32(const void *datos, uint32_t n);

#endif /* CALIBRACION_H */
