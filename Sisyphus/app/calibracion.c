/**
 * @file calibracion.c
 * @brief Valores por defecto y verificación de la calibración (ver calibracion.h).
 */
#include "calibracion.h"
#include "config_control.h"
#include <stddef.h>
#include <string.h>

/** @brief Llena la estructura con los valores de config_control.h. */
void calibracion_por_defecto(calibracion_t *c)
{
    static const float neutro[3] = SERVO_NEUTRO_DEG;
    static const float signo[3]  = SERVO_SIGNO;

    memset(c, 0, sizeof *c);
    c->kp = PID_KP;
    c->ki = PID_KI;
    c->kd = PID_KD;
    c->alfa = FILTRO_ALFA;

    c->x_min = PANEL_X_CRUDO_MIN;
    c->x_max = PANEL_X_CRUDO_MAX;
    c->y_min = PANEL_Y_CRUDO_MIN;
    c->y_max = PANEL_Y_CRUDO_MAX;
    c->z_umbral = PANEL_Z_UMBRAL;
    c->intercambiar_xy = PANEL_INTERCAMBIAR_XY;
    c->invertir_x = PANEL_INVERTIR_X;
    c->invertir_y = PANEL_INVERTIR_Y;
    c->rotacion_deg = PANEL_ROTACION_DEG;
    c->ancho_mm = PANEL_ANCHO_MM;
    c->alto_mm = PANEL_ALTO_MM;

    for (unsigned i = 0; i < 3u; i++) {
        c->neutro_deg[i] = neutro[i];
        c->signo[i] = signo[i];
        c->rango_min_deg[i] = SERVO_ANG_RF03_MIN_DEG;
        c->rango_max_deg[i] = SERVO_ANG_RF03_MAX_DEG;
    }
    c->osc_hz = PCA9685_OSC_HZ;

    c->geo_lp = GEO_RADIO_PLATAFORMA_MM;
    c->geo_l1 = GEO_BRAZO_SUPERIOR_MM;
    c->geo_l2 = GEO_BRAZO_INFERIOR_MM;
    c->geo_lb = GEO_RADIO_BASE_MM;
    c->geo_h  = GEO_ALTURA_MM;

    calibracion_sellar(c);
}

/** @brief CRC-32 (polinomio 0xEDB88320, el de zip/Ethernet), bit a bit: sin tablas. */
uint32_t calibracion_crc32(const void *datos, uint32_t n)
{
    const uint8_t *p = (const uint8_t *)datos;
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < n; i++) {
        crc ^= p[i];
        for (unsigned b = 0; b < 8u; b++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

/** @brief Completa magia, versión, tamaño y CRC antes de guardar. */
void calibracion_sellar(calibracion_t *c)
{
    c->magia = CALIBRACION_MAGIA;
    c->version = CALIBRACION_VERSION;
    c->tam = (uint32_t)sizeof *c;
    c->crc = calibracion_crc32(c, (uint32_t)offsetof(calibracion_t, crc));
}

/**
 * @brief Comprueba que un registro leído de la flash sea de esta versión, esté completo
 *        y tenga valores con sentido. Una flash nueva (todo 0xFF) no pasa.
 */
bool calibracion_valida(const calibracion_t *c)
{
    if (c->magia != CALIBRACION_MAGIA || c->version != CALIBRACION_VERSION ||
        c->tam != (uint32_t)sizeof *c) {
        return false;
    }
    if (c->crc != calibracion_crc32(c, (uint32_t)offsetof(calibracion_t, crc))) {
        return false;
    }
    /* Defensa adicional: rangos físicos. */
    if (c->x_max <= c->x_min || c->y_max <= c->y_min) return false;
    if (!(c->alfa > 0.0f && c->alfa <= 1.0f))         return false;
    if (!(c->osc_hz >= 20.0e6f && c->osc_hz <= 30.0e6f)) return false;
    for (unsigned i = 0; i < 3u; i++) {
        if (!(c->neutro_deg[i] >= 0.0f && c->neutro_deg[i] <= 180.0f)) return false;
        if (c->signo[i] != 1.0f && c->signo[i] != -1.0f)                return false;
        if (!(c->rango_min_deg[i] >= SERVO_ANG_RF03_MIN_DEG - 0.01f &&
              c->rango_max_deg[i] <= SERVO_ANG_RF03_MAX_DEG + 0.01f &&
              c->rango_max_deg[i] - c->rango_min_deg[i] >= SERVO_RANGO_ANCHO_MIN_DEG - 0.01f)) {
            return false;
        }
    }
    return true;
}
