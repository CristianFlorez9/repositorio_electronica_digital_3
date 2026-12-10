/**
 * @file serial_usb.h
 * @brief Puerto serial por el USB de la Pico (clase CDC): comandos y telemetría.
 *
 * - La Pico aparece en el PC como un puerto COM (Windows) o /dev/ttyACM0 (Linux). Se abre
 *   con cualquier terminal serial; la velocidad que se elija no importa (es USB).
 * - Usa la pila USB del SDK (TinyUSB, módulo pico_stdio_usb). Su tarea de fondo corre en
 *   una IRQ de usuario con la prioridad por defecto (0x80); el ciclo de control tiene más
 *   prioridad (0x40), así que el USB nunca lo retrasa.
 * - Solo se usa desde el lazo principal, nunca desde una interrupción.
 * - Escritura: si no hay un terminal abierto, el texto se descarta (y se cuenta). Con un
 *   terminal abierto, la espera máxima por línea es de 2 ms
 *   (PICO_STDIO_USB_STDOUT_TIMEOUT_US en CMakeLists.txt).
 * - Lectura sin espera: arma una línea de comando terminada en LF o CR.
 */
#ifndef SERIAL_USB_H
#define SERIAL_USB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void     serial_iniciar(void);
size_t   serial_escribir(const uint8_t *datos, size_t n);
bool     serial_linea(char *destino, size_t max);
bool     serial_conectado(void);
uint32_t serial_perdidos(void);

#endif /* SERIAL_USB_H */
