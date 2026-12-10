/**
 * @file pines.h
 * @brief Asignación de GPIO, para poder cambiar el cableado en un solo lugar.
 *
 * | Función                           | GPIO | Pin físico Pico |
 * |-----------------------------------|------|-----------------|
 * | I2C0 SDA -> SDA del PCA9685        | GP4  | 6               |
 * | I2C0 SCL -> SCL del PCA9685        | GP5  | 7               |
 * | GPIO_TEST: ciclo de control       | GP16 | 21              |
 * | GPIO_TEST: adquisición del panel  | GP17 | 22              |
 * | Panel X− (salida digital)         | GP21 | 27              |
 * | Panel Y− (salida digital)         | GP22 | 29              |
 * | Panel X+ (ADC0 / salida)          | GP26 | 31              |
 * | Panel Y+ (ADC1 / salida)          | GP27 | 32              |
 * | XPT2046 (opcional) SCK  SPI1      | GP10 | 14              |
 * | XPT2046 (opcional) DIN  SPI1 TX   | GP11 | 15              |
 * | XPT2046 (opcional) DOUT SPI1 RX   | GP12 | 16              |
 * | XPT2046 (opcional) CS             | GP13 | 17              |
 * | LED de la placa (estado)          | GP25 | —               |
 *
 * Los comandos y la telemetría van por el conector micro-USB de la Pico (no usan GPIO).
 * Los servos S1, S2 y S3 se conectan a los canales 0, 1 y 2 del PCA9685.
 */
#ifndef PINES_H
#define PINES_H

#include <stdint.h>

/* Bus I2C0 hacia el driver de servos PCA9685 */
#define PIN_I2C_SDA        4u
#define PIN_I2C_SCL        5u

/* LED de la placa: única indicación visual (parpadeo según el modo) */
#define PIN_LED_PLACA      25u

/* Pines de prueba para el osciloscopio (PA-01, RNF-03); opcionales */
#define PIN_TEST_CONTROL   16u
#define PIN_TEST_PANEL     17u

/* Panel resistivo directo al ADC. X+ y Y+ deben ser GPIO26..28 (entradas del ADC). */
#define PIN_PANEL_XP       26u
#define PIN_PANEL_YP       27u
#define PIN_PANEL_XM       21u
#define PIN_PANEL_YM       22u
#define ADC_CANAL_XP       (PIN_PANEL_XP - 26u)
#define ADC_CANAL_YP       (PIN_PANEL_YP - 26u)

/* Alternativa: digitalizador XPT2046 por SPI1 */
#define PIN_XPT_SCK        10u
#define PIN_XPT_MOSI       11u
#define PIN_XPT_MISO       12u
#define PIN_XPT_CS         13u

void pines_iniciar(void);
void led_placa_mostrar(uint32_t modo, uint32_t ahora_ms);

#endif /* PINES_H */
