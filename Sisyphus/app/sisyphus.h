/**
 * @file sisyphus.h
 * @brief Núcleo del ciclo de control: une panel, filtro, PID, máquina de estados y cinemática.
 *
 * Responsabilidades:
 * - Convertir la medida cruda del panel a mm en el marco de la plataforma (calibración,
 *   intercambio, inversión y giro de ejes), con la calibración vigente en RAM.
 * - Validar la medida (contacto, dispersión de la ráfaga, salto imposible) y, si no es
 *   válida, no actualizar el PID con datos inválidos: se retiene la última salida y se
 *   avisa a la máquina de estados, que pasa a PAUSE tras 500 ms.
 * - Filtrar, calcular el error respecto a la referencia y evaluar los dos PID.
 * - Aplicar la cinemática inversa y convertir el ángulo de cada brazo en ángulo de servo
 *   (neutro + signo · Δbrazo).
 * - Atender los comandos que llegan del lazo principal (comandos del puerto serial) a través de una
 *   cola sin bloqueo de un productor y un consumidor.
 * - Publicar su estado para la telemetría.
 *
 * Este módulo no toca el hardware: tarea_control.c lo llama desde la interrupción y
 * test/test_lazo.c lo llama desde una simulación en el computador. Su tiempo de ejecución
 * se mide en GPIO_TEST (RNF-03: < 2 ms).
 */
#ifndef SISYPHUS_H
#define SISYPHUS_H

#include <stdbool.h>
#include <stdint.h>
#include "panel.h"
#include "maquina_estados.h"
#include "cinematica.h"
#include "calibracion.h"

/** Comandos del lazo principal al ciclo de control. */
typedef enum {
    CMD_EVENTO,        /**< a = (float)evento_t */
    CMD_GANANCIAS,     /**< a = kp, b = ki, c = kd */
    CMD_REFERENCIA,    /**< a, b = desplazamiento de la referencia respecto al origen (mm) */
    CMD_CIRCULO,       /**< a = radio (mm), b = período (s); radio 0 = detener */
    CMD_INCLINACION,   /**< a, b = inclinación manual X, Y (grados); entra a MANUAL */
    CMD_SERVO,         /**< a = servo (0..2), b = ángulo de servo (grados); entra a MANUAL */
    CMD_ORIGEN_CENTRO, /**< origen := centro del panel */
    CMD_LIMITES,       /**< a = 1 empezar / 0 terminar la captura de límites del panel */
    CMD_ALFA,          /**< a = constante del filtro de posición */
    CMD_NEUTRO,        /**< a = servo (0..2), b = ángulo neutro (grados) */
    CMD_SIGNO,         /**< a = servo (0..2, o −1 = los tres), b = +1 o −1 */
    CMD_EJES,          /**< a = intercambiar, b = invertir X, c = invertir Y (0 o 1) */
    CMD_ROTACION,      /**< a = giro del panel (grados) */
    CMD_AREA,          /**< a = ancho, b = alto del área activa (mm) */
    CMD_GEOMETRIA,     /**< a..e = lp, l1, l2, lb, h (mm) */
    CMD_UMBRAL,        /**< a = umbral de contacto del panel */
    CMD_OSC,           /**< a = oscilador real del PCA9685 (Hz) */
    CMD_FABRICA,       /**< volver a los valores de config_control.h */
    CMD_RANGO,         /**< a = servo (0..2), b = mínimo, c = máximo (grados de servo) */
    CMD_BARRIDO        /**< a = servo (0..2), b = +1/−1 empezar el barrido; 0 = tocó: capturar */
} cmd_tipo_t;

/** Resultado del último barrido de `rango`. */
typedef enum {
    BARRIDO_NADA = 0,
    BARRIDO_OK,          /**< el usuario avisó el tope: límite = tope − margen */
    BARRIDO_RF03,        /**< llegó al límite de RF-03 sin tocar: límite = RF-03 */
    BARRIDO_CANCELADO,   /**< cambió el modo o se soltaron los motores: sin cambios */
    BARRIDO_ANGOSTO      /**< el rango resultante era menor que el mínimo: sin cambios */
} barrido_res_t;

/** Un comando. */
typedef struct {
    cmd_tipo_t tipo;
    float a, b, c, d, e;
} sisyphus_cmd_t;

/** Salida de un ciclo hacia los servos: ángulo absoluto de cada servo (antes de la rampa). */
typedef struct {
    float servo_deg[CINEMATICA_BRAZOS];
} sisyphus_salida_t;

/** Estado publicado para la telemetría. */
typedef struct {
    uint32_t n;                /**< número de ciclo */
    modo_t   modo;
    causa_pausa_t causa;
    bool     valida;           /**< medida válida en este ciclo */
    panel_muestra_t crudo;     /**< última medida cruda */
    float x, y;                /**< posición filtrada respecto al origen (mm) */
    float ref_x, ref_y;        /**< referencia respecto al origen (mm) */
    float x0, y0;              /**< origen respecto al centro del panel (mm) */
    float ex, ey;              /**< error (mm) */
    float ux, uy;              /**< salida de los PID = inclinación pedida (grados) */
    float px, ix, dx;          /**< aportes P, I, D en X */
    float py, iy, dy;          /**< aportes P, I, D en Y */
    float delta[CINEMATICA_BRAZOS];
    calibracion_t cal;         /**< calibración vigente (lo que guarda `guardar`) */
    bool  capturando_limites;
    uint32_t sin_solucion;     /**< ciclos en que la cinemática no tuvo solución */
    uint32_t geo_rechazos;     /**< geometrías pedidas por comando que no tenían solución */
    uint32_t cmd_perdidos;     /**< comandos descartados por cola llena */
    uint32_t recortes_rango;   /**< ciclos en que algún servo se recortó a su rango seguro */
    barrido_res_t barrido_res; /**< resultado del último barrido */
    int      barrido_servo;    /**< servo del último barrido (0..2) */
    float    barrido_tope_deg; /**< ángulo donde se detuvo el último barrido */
    uint16_t lim_cap[4];       /**< última captura de `lim`: x_min, x_max, y_min, y_max */
    uint32_t lim_muestras;     /**< muestras válidas en la última captura */
    uint32_t lim_descartes;    /**< muestras con contacto descartadas por dispersión */
    bool     lim_aplicado;     /**< la última captura se aplicó a la calibración */
    uint16_t lim_dz_max;       /**< presión más débil (zb − za mayor) vista en la captura */
    uint32_t lim_rech[3];      /**< muestras con algo de señal rechazadas por: presión, X en riel, Y en riel */
} sisyphus_estado_t;

bool sisyphus_iniciar(const calibracion_t *cal);
void sisyphus_procesar(const panel_muestra_t *m, sisyphus_salida_t *salida);
bool sisyphus_enviar(const sisyphus_cmd_t *cmd);
bool sisyphus_cola_vacia(void);
const sisyphus_estado_t *sisyphus_estado(void);
int  sisyphus_barrido_activo(void);

#endif /* SISYPHUS_H */
