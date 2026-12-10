/**
 * @file servos_pca9685.h
 * @brief Tres servomotores MG996R a través del driver PCA9685 por I2C (RF-03).
 *
 * - El PCA9685 genera los pulsos de 50 Hz con su propio oscilador y su contador de 12 bits
 *   (4096 pasos por período: ≈ 4,9 µs por paso a 50 Hz). La Pico solo le escribe, una vez
 *   por período de control, el ancho de pulso de cada canal.
 * - Configuración al arrancar (con espera, antes de que corra el control): prescaler para
 *   50 Hz, salidas push-pull, autoincremento de registro y pulsos iniciales en el neutro.
 * - En operación no se espera nunca al bus: la trama de 13 bytes (registro inicial + 4 bytes
 *   por canal, el último con STOP) se pone en el FIFO de TX del I2C con un canal de DMA.
 *   A 100 kHz la trama tarda ≈ 1,2 ms en salir, muy por debajo de los 10 ms del período.
 * - Con MODE2.OCH = 0 el PCA9685 aplica los valores nuevos al recibir el STOP: los tres
 *   canales cambian a la vez.
 * - Convierte ángulo de servo a ancho de pulso, satura a [1,0 ms, 2,0 ms] y limita la
 *   velocidad de cada servo (rampa).
 * - Los servos arrancan sueltos (canales en FULL OFF) hasta el comando `motores on`: así
 *   nunca saltan solos al encender con los brazos ya montados.
 * - La velocidad de la rampa se puede bajar en caliente (comando `vel`) para mover los
 *   servos despacio mientras se calibra.
 * - El oscilador interno del PCA9685 no es exacto (nominal 25 MHz); la calibración guarda
 *   su valor real (comando `osc`) y con él se calcula el número de pasos de cada pulso.
 */
#ifndef SERVOS_PCA9685_H
#define SERVOS_PCA9685_H

#include <stdbool.h>
#include <stdint.h>

#define SERVOS_N 3u

bool     servos_iniciar(const float angulo_inicial_deg[SERVOS_N], float osc_hz);
void     servos_escribir(const float angulo_deg[SERVOS_N]);
void     servos_fijar_osc(float osc_hz);
void     servos_habilitar(bool si);
bool     servos_habilitados(void);
void     servos_fijar_vel(float deg_s);
float    servos_vel(void);
float    servos_angulo(unsigned i);
uint16_t servos_pulso_us(unsigned i);
uint32_t servos_errores(void);
void     servos_pullups_externas(bool *sda, bool *scl);
void     servos_sondeo_software(uint8_t *normal, uint8_t *cruzado);
bool     servos_responde_400k(void);
uint32_t servos_abort_fuente(void);
uint32_t servos_recuperaciones(void);
void     servos_vigilar(void);
void     servos_diag_bus(uint32_t *subida_sda_ns, uint32_t *subida_scl_ns, bool *resp_10k);
unsigned servos_escanear_i2c(uint8_t *encontrados, unsigned max,
                             bool *sda_alto, bool *scl_alto, uint32_t *duracion_us);

#endif /* SERVOS_PCA9685_H */
