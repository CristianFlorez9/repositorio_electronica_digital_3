/**
 * @file comandos.h
 * @brief Intérprete de comandos de texto recibidos por el puerto serial USB de la Pico.
 *
 * Permite calibrar y sintonizar sin volver a compilar: cada comando cambia el valor en RAM
 * con efecto inmediato y `guardar` lo deja en la flash. Las respuestas empiezan con '#'
 * para poder filtrarlas del archivo .csv de telemetría. Comandos:
 *
 * | Comando                    | Efecto                                                |
 * |----------------------------|-------------------------------------------------------|
 * | ayuda  o  ?                | lista de comandos                                     |
 * | estado                     | toda la calibración vigente, modo y contadores        |
 * | run / pausa / init         | cambiar de modo                                       |
 * | cal / centro               | origen = posición de la bola / centro del panel       |
 * | kp V / ki V / kd V         | una ganancia (ambos ejes)                             |
 * | pid KP KI KD / alfa V      | las tres ganancias / filtro de posición               |
 * | ref X Y / circulo R T      | referencia fija o círculo (pruebas)                   |
 * | inc TX TY / servo N G      | modo MANUAL: inclinación fija / un servo a G grados   |
 * | neutro N G                 | ángulo del servo N con la plataforma plana            |
 * | signo +1|-1 / signo N +1|-1| sentido de montaje de los servos                      |
 * | osc HZ                     | oscilador real del PCA9685 (ajusta el ancho de pulso) |
 * | lim / lim fin              | capturar los límites crudos del panel                 |
 * | umbral N                   | umbral de contacto del panel                          |
 * | ejes I X Y / rot G         | intercambiar e invertir ejes / giro del panel         |
 * | area ANCHO ALTO            | área activa del panel (mm)                            |
 * | geo LP L1 L2 LB H          | geometría de la plataforma (mm)                       |
 * | guardar / fabrica          | escribir en la flash / volver a config_control.h      |
 * | tel csv|plot|pid|crudo|off | formato de la telemetría (arranca en off)             |
 */
#ifndef COMANDOS_H
#define COMANDOS_H

void comandos_procesar(char *linea);
void comandos_periodico(void);

#endif /* COMANDOS_H */
