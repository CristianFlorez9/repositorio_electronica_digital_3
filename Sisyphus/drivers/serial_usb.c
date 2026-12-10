/**
 * @file serial_usb.c
 * @brief Implementación del puerto serial por USB (ver serial_usb.h).
 */
#include "serial_usb.h"

#include "pico/stdio.h"
#include "pico/stdio_usb.h"
#include "pico/error.h"

#define LINEA_MAX 64u

static char     s_acum[LINEA_MAX];
static uint32_t s_n;
static uint32_t s_perdidos;

void serial_iniciar(void)
{
    stdio_usb_init();
}

/** @brief true si hay un terminal abierto en el PC (DTR activo). */
bool serial_conectado(void)
{
    return stdio_usb_connected();
}

/**
 * @brief Envía n bytes al terminal. LF se traduce a CR LF.
 * @return n si se enviaron; 0 si no hay terminal abierto (se descartan y se cuentan)
 */
size_t serial_escribir(const uint8_t *datos, size_t n)
{
    if (!stdio_usb_connected()) {
        s_perdidos += (uint32_t)n;
        return 0u;
    }
    stdio_put_string((const char *)datos, (int)n, false, true);
    return n;
}

/**
 * @brief Lee sin esperar lo que haya llegado y devuelve una línea completa, si la hay.
 * @return true si se copió una línea en destino (sin el fin de línea)
 */
bool serial_linea(char *destino, size_t max)
{
    int c;
    while ((c = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
        if (c == '\n' || c == '\r') {
            if (s_n == 0u) continue;            /* línea vacía o el LF de un CR LF */
            size_t i = 0;
            for (; i + 1u < max && i < s_n; i++) destino[i] = s_acum[i];
            destino[i] = '\0';
            s_n = 0u;
            return true;
        }
        if (s_n < LINEA_MAX - 1u) {
            s_acum[s_n++] = (char)c;
        }
    }
    return false;
}

uint32_t serial_perdidos(void)
{
    return s_perdidos;
}
