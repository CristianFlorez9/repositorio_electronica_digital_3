/**
 * @file memoria_flash.c
 * @brief Implementación del almacenamiento en flash (ver memoria_flash.h).
 */
#include "memoria_flash.h"

#include <string.h>
#include "hardware/flash.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "hardware/regs/addressmap.h"

/** Desplazamiento del último sector, contado desde el inicio de la flash. */
#define SECTOR_OFFSET (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)
/** Tope de lo que se guarda: una página basta para la calibración. */
#define MAX_BYTES     FLASH_PAGE_SIZE
/** Watchdog durante el borrado: el peor caso de borrar un sector es ~0,4 s. */
#define WATCHDOG_FLASH_MS 2000u

/** @brief Copia n bytes del último sector (lectura por XIP). */
void memoria_leer(void *destino, size_t n)
{
    memcpy(destino, (const void *)(XIP_BASE + SECTOR_OFFSET), n);
}

/**
 * @brief Borra el último sector y escribe n bytes (n <= 256).
 * @param origen       datos a guardar
 * @param n            cantidad de bytes (como mucho 256)
 * @param watchdog_ms  tiempo normal del watchdog, que se restablece al terminar
 * @return true si lo leído después coincide con lo escrito
 */
bool memoria_escribir(const void *origen, size_t n, uint32_t watchdog_ms)
{
    if (n > MAX_BYTES) {
        return false;
    }
    static uint8_t pagina[FLASH_PAGE_SIZE];       /* se programa una página completa */
    memset(pagina, 0xFF, sizeof pagina);
    memcpy(pagina, origen, n);

    watchdog_enable(WATCHDOG_FLASH_MS, true);

    const uint32_t est = save_and_disable_interrupts();
    flash_range_erase(SECTOR_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(SECTOR_OFFSET, pagina, FLASH_PAGE_SIZE);
    restore_interrupts(est);

    watchdog_enable(watchdog_ms, true);

    return memcmp((const void *)(XIP_BASE + SECTOR_OFFSET), origen, n) == 0;
}
