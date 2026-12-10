/**
 * @file memoria_flash.h
 * @brief Guarda y lee un bloque de datos en el último sector (4 kB) de la flash QSPI.
 *
 * La flash del Pico es de 2 MB y el programa ocupa unos 60 kB desde el inicio, así que el
 * último sector nunca choca con el código. Lectura: directa a través del XIP, como si fuera
 * memoria. Escritura: borrar el sector y programar páginas de 256 bytes.
 *
 * Mientras se borra o programa, el XIP no está disponible: nada puede ejecutarse desde la
 * flash. Por eso la escritura deshabilita todas las interrupciones (las rutinas de borrado
 * del SDK están en RAM). El borrado de un sector tarda de decenas a cientos de ms; durante
 * ese tiempo el control no corre (los servos mantienen su último pulso, que el PWM sigue
 * generando por hardware). Por eso solo se permite guardar con el control detenido, y el
 * watchdog se alarga mientras dura la operación.
 */
#ifndef MEMORIA_FLASH_H
#define MEMORIA_FLASH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void memoria_leer(void *destino, size_t n);
bool memoria_escribir(const void *origen, size_t n, uint32_t watchdog_ms);

#endif /* MEMORIA_FLASH_H */
