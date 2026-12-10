/**
 * @file servos_falso.c
 * @brief Sustituto del driver de servos para las pruebas en el computador: el núcleo de
 *        control solo le pregunta si los motores están activos y en qué ángulo va cada servo.
 */
#include "servos_pca9685.h"

bool  g_servos_on = true;              /**< lo que responde servos_habilitados() */
float g_servos_ang[SERVOS_N] = { 90.0f, 90.0f, 90.0f };   /**< lo que responde servos_angulo() */

bool  servos_habilitados(void) { return g_servos_on; }
float servos_angulo(unsigned i) { return (i < SERVOS_N) ? g_servos_ang[i] : 0.0f; }
