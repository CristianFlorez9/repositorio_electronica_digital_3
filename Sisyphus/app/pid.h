/**
 * @file pid.h
 * @brief Controlador PID discreto genérico, usado una vez por eje (X e Y).
 *
 * - Mantiene el estado de cada instancia (ganancias, integral, derivada filtrada, límites).
 * - Calcula la salida con el período de muestreo fijo Ts que impone el temporizador.
 * - Derivada sobre la medida menos la velocidad conocida de la referencia: cambiar la
 *   referencia a saltos o recalibrar el origen no produce un golpe en la salida
 *   ("derivative kick"), y una referencia en movimiento (círculo) sí se sigue sin retraso.
 * - Derivada filtrada con un pasa-bajas de primer orden (constante tau_d), porque el panel
 *   resistivo es ruidoso y derivar ruido lo amplifica.
 * - Anti-windup triple: integración condicional (no se integra si la salida está saturada y
 *   el error la empujaría más), banda de integración (solo se integra con |e| < banda: en
 *   un escalón grande el integral no se carga durante la aproximación y no hay sobrepaso
 *   por esa causa) y límite absoluto del término integral.
 * - pid_congelar (modo PAUSE): conserva el acumulador integral, que compensa el desnivel
 *   de la plataforma, y olvida la derivada; pid_reiniciar lo borra todo (INIT, MANUAL).
 * - Si la medida no es válida, basta con no llamar a pid_actualizar: el estado no cambia.
 * - Independiente del hardware: se prueba en el computador (test/test_pid.c).
 *
 * Convención de signos: error = medida − referencia. Con ganancias positivas, una bola en
 * +X produce una inclinación positiva, que levanta el lado +X y la devuelve al centro.
 */
#ifndef PID_H
#define PID_H

#include <stdbool.h>

/** Estado y parámetros de un PID. Nombre distinto de pid_t para no chocar con POSIX. */
typedef struct {
    float kp;        /**< ganancia proporcional (grados/mm) */
    float ki;        /**< ganancia integral (grados/(mm·s)) */
    float kd;        /**< ganancia derivativa (grados/(mm/s)) */
    float tau_d;     /**< constante de tiempo del filtro de la derivada (s) */
    float ts;        /**< período de muestreo (s) */
    float u_max;     /**< saturación simétrica de la salida (grados) */
    float i_max;     /**< límite del término integral (grados) */
    float banda_i;   /**< solo se integra si |error| < banda_i (mm) */

    float integral;  /**< término integral acumulado (ya multiplicado por ki) */
    float derivada;  /**< derivada filtrada de la medida (mm/s) */
    float medida_ant;/**< medida del período anterior */
    bool  primera;   /**< true hasta la primera actualización tras un reinicio */

    float p, i, d;   /**< aportes del último cálculo, para telemetría */
    float u;         /**< última salida saturada */
} pid_ctrl_t;

void  pid_iniciar(pid_ctrl_t *c, float kp, float ki, float kd, float tau_d,
                  float ts, float u_max, float i_max, float banda_i);
void  pid_ganancias(pid_ctrl_t *c, float kp, float ki, float kd);
void  pid_reiniciar(pid_ctrl_t *c);
void  pid_congelar(pid_ctrl_t *c);
float pid_actualizar(pid_ctrl_t *c, float referencia, float vel_referencia, float medida);

#endif /* PID_H */
