/**
 * @file telemetria.h
 * @brief Mensajes de monitoreo por el puerto serial USB cada 50 ms (RF-06).
 *
 * - Arma una línea de texto con la posición, el error, la salida del PID y el modo.
 * - La pasa al driver del puerto serial (si no hay un terminal abierto, la línea se descarta y
 *   se cuenta).
 * - Formatos, seleccionables con el comando `tel`:
 *   - csv:   una fila por línea para guardar el .csv de las pruebas (encabezado con #).
 *   - plot:  pares etiqueta:valor para el Serial Plotter de Arduino IDE 2.
 *   - pid:   aportes P, I y D de cada eje, para sintonizar.
 *   - crudo: lecturas crudas del panel, para calibrarlo.
 *   - off:   sin telemetría periódica.
 * - No usa printf: el formato numérico es propio (más liviano y sin memoria dinámica).
 * - Arranca apagada (`off`): el mismo puerto lleva los comandos y una línea cada 50 ms
 *   taparía lo que se escribe. `tel csv` la activa.
 */
#ifndef TELEMETRIA_H
#define TELEMETRIA_H

#include <stdint.h>
#include <stddef.h>
#include "sisyphus.h"

typedef enum { TEL_CSV = 0, TEL_PLOT, TEL_PID, TEL_CRUDO, TEL_OFF } tel_formato_t;

/** Tiempos y contadores del firmware que acompañan al estado del control. */
typedef struct {
    uint32_t t_ms;            /**< tiempo desde el arranque */
    uint32_t t_ctrl_max_us;   /**< máximo del ciclo de control en la ventana (RNF-03) */
    uint32_t t_panel_us;      /**< duración de la última adquisición del panel */
    uint32_t desbordes;       /**< períodos del temporizador perdidos */
    uint32_t err_panel;       /**< errores del driver del panel */
    uint32_t serial_perdidos; /**< bytes descartados porque no había terminal abierto */
    uint32_t err_servos;      /**< tramas I2C al PCA9685 no reconocidas */
    float    servo_deg[3];    /**< ángulo efectivamente pedido a cada servo */
} tel_tiempos_t;

void telemetria_formato(tel_formato_t f);
tel_formato_t telemetria_formato_actual(void);
void telemetria_encabezado(void);
void telemetria_enviar(const sisyphus_estado_t *e, const tel_tiempos_t *t);
void telemetria_texto(const char *s);

/* Utilidades de formato (también las usa el intérprete de comandos). */
size_t tel_fmt_int(char *dst, int32_t v);
size_t tel_fmt_fijo(char *dst, float v, unsigned decimales);

#endif /* TELEMETRIA_H */
