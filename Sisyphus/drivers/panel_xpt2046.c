/**
 * @file panel_xpt2046.c
 * @brief Alternativa: panel de 4 hilos leído por un digitalizador XPT2046 en SPI1 con DMA.
 *
 * Se compila en lugar de panel_adc.c con  -DSISYPHUS_PANEL=XPT2046.
 *
 * El XPT2046 conmuta internamente los hilos del panel y convierte con referencia
 * diferencial (ratiométrica). Cada conversión es una trama de 3 bytes:
 * [comando][dato alto][dato bajo]; el resultado de 12 bits es (alto << 8 | bajo) >> 3.
 *
 * Comando: S=1 | A2..A0 (canal) | MODE=0 (12 bits) | SER/DFR=0 (diferencial) | PD1..PD0.
 * Canales: X = 101, Y = 001, Z1 = 011, Z2 = 100.
 *
 * Toda la secuencia de un período (X repetido, Y repetido, Z1, Z2) se arma una sola vez
 * en un búfer. En cada período se baja CS y dos canales de DMA mueven el búfer al FIFO de
 * TX (DREQ_SPI1_TX) y las respuestas del FIFO de RX a memoria (DREQ_SPI1_RX). Al terminar
 * la DMA de RX, su interrupción sube CS, decodifica y avisa: la CPU no espera ningún byte.
 *
 * Contacto: Z1 > umbral (sin contacto Z1 ≈ 0). El umbral se ajusta con el comando `umbral`.
 */
#include "panel.h"
#include "pines.h"
#include "temporizador.h"
#include "config_control.h"

#include "hardware/spi.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"


#define SPI_XPT        spi1
#define SPI_HZ         2000000u
#define DREQ_TX        DREQ_SPI1_TX
#define DREQ_RX        DREQ_SPI1_RX

#define CMD_X   0xD1u   /* 1 101 0 0 01: X, ADC encendido entre conversiones */
#define CMD_Y   0x91u   /* 1 001 0 0 01 */
#define CMD_Z1  0xB1u   /* 1 011 0 0 01 */
#define CMD_Z2  0xC1u   /* 1 100 0 0 01 */
#define CMD_FIN 0x90u   /* lectura de Y con PD = 00: apaga y rehabilita PENIRQ */

#define N_XY    7u      /* conversiones de X y de Y (la primera se descarta) */
#define N_Z     3u      /* conversiones de Z1 y de Z2 (la primera se descarta) */
#define N_CONV  (2u * N_XY + 2u * N_Z + 1u)
#define N_BYTES (3u * N_CONV)

static uint8_t           s_tx[N_BYTES];
static uint8_t           s_rx[N_BYTES];
static int               s_dma_tx, s_dma_rx;
static volatile bool     s_ocupado;
static panel_muestra_t   s_ultima;
static panel_fin_cb_t    s_al_terminar;
static uint32_t          s_t0;
static volatile uint32_t s_duracion_us;
static volatile uint32_t s_errores;
static volatile uint16_t s_umbral = PANEL_Z_UMBRAL;

static inline uint16_t conv(unsigned k)
{
    return (uint16_t)((((uint16_t)s_rx[3u * k + 1u] << 8) | s_rx[3u * k + 2u]) >> 3);
}

/** Promedio y dispersión de las conversiones [ini+1, ini+n) (descarta la primera). */
static void __not_in_flash_func(resumir)(unsigned ini, unsigned n, uint16_t *prom, uint16_t *disp)
{
    uint32_t suma = 0u;
    uint16_t mn = 0xFFFFu, mx = 0u;
    for (unsigned k = ini + 1u; k < ini + n; k++) {
        const uint16_t v = conv(k);
        suma += v;
        if (v < mn) mn = v;
        if (v > mx) mx = v;
    }
    *prom = (uint16_t)((suma + (n - 1u) / 2u) / (n - 1u));
    if (disp != 0) *disp = (uint16_t)(mx - mn);
}

static void __not_in_flash_func(isr_dma)(void)
{
    dma_hw->ints0 = 1u << (uint)s_dma_rx;
    gpio_put(PIN_XPT_CS, 1);

    panel_muestra_t m;
    resumir(0u,                N_XY, &m.x,  &m.disp_x);
    resumir(N_XY,              N_XY, &m.y,  &m.disp_y);
    resumir(2u * N_XY,         N_Z,  &m.za, 0);
    resumir(2u * N_XY + N_Z,   N_Z,  &m.zb, 0);
    m.contacto = (m.za > s_umbral);
    s_ultima = m;

    s_ocupado = false;
    s_duracion_us = temporizador_ahora_us() - s_t0;
    gpio_put(PIN_TEST_PANEL, 0);
    s_al_terminar();
}

void panel_iniciar(panel_fin_cb_t al_terminar)
{
    s_al_terminar = al_terminar;

    /* Secuencia fija de comandos. */
    unsigned k = 0;
    for (unsigned i = 0; i < N_XY; i++) { s_tx[3u * k] = CMD_X;  k++; }
    for (unsigned i = 0; i < N_XY; i++) { s_tx[3u * k] = CMD_Y;  k++; }
    for (unsigned i = 0; i < N_Z;  i++) { s_tx[3u * k] = CMD_Z1; k++; }
    for (unsigned i = 0; i < N_Z;  i++) { s_tx[3u * k] = CMD_Z2; k++; }
    s_tx[3u * k] = CMD_FIN;

    spi_init(SPI_XPT, SPI_HZ);                    /* modo 0, 8 bits */
    gpio_set_function(PIN_XPT_SCK,  GPIO_FUNC_SPI);
    gpio_set_function(PIN_XPT_MOSI, GPIO_FUNC_SPI);
    gpio_set_function(PIN_XPT_MISO, GPIO_FUNC_SPI);
    gpio_init(PIN_XPT_CS);
    gpio_put(PIN_XPT_CS, 1);
    gpio_set_dir(PIN_XPT_CS, GPIO_OUT);

    s_dma_tx = dma_claim_unused_channel(true);
    s_dma_rx = dma_claim_unused_channel(true);

    dma_channel_config ct = dma_channel_get_default_config((uint)s_dma_tx);
    channel_config_set_transfer_data_size(&ct, DMA_SIZE_8);
    channel_config_set_read_increment(&ct, true);
    channel_config_set_write_increment(&ct, false);
    channel_config_set_dreq(&ct, DREQ_TX);
    dma_channel_configure((uint)s_dma_tx, &ct, &spi_get_hw(SPI_XPT)->dr, s_tx, N_BYTES, false);

    dma_channel_config cr = dma_channel_get_default_config((uint)s_dma_rx);
    channel_config_set_transfer_data_size(&cr, DMA_SIZE_8);
    channel_config_set_read_increment(&cr, false);
    channel_config_set_write_increment(&cr, true);
    channel_config_set_dreq(&cr, DREQ_RX);
    dma_channel_configure((uint)s_dma_rx, &cr, s_rx, &spi_get_hw(SPI_XPT)->dr, N_BYTES, false);

    dma_channel_set_irq0_enabled((uint)s_dma_rx, true);
    irq_set_exclusive_handler(DMA_IRQ_0, isr_dma);
    irq_set_priority(DMA_IRQ_0, 0x40);
    irq_set_enabled(DMA_IRQ_0, true);
    s_ocupado = false;
}

void __not_in_flash_func(panel_iniciar_lectura)(void)
{
    if (s_ocupado) {
        s_errores++;
        return;
    }
    s_ocupado = true;
    gpio_put(PIN_TEST_PANEL, 1);
    s_t0 = temporizador_ahora_us();
    gpio_put(PIN_XPT_CS, 0);
    dma_channel_set_read_addr((uint)s_dma_tx, s_tx, false);
    dma_channel_set_write_addr((uint)s_dma_rx, s_rx, false);
    /* Arrancar ambos canales a la vez con el registro MULTI_CHAN_TRIGGER. */
    dma_channel_set_trans_count((uint)s_dma_rx, N_BYTES, false);
    dma_channel_set_trans_count((uint)s_dma_tx, N_BYTES, false);
    dma_start_channel_mask((1u << (uint)s_dma_tx) | (1u << (uint)s_dma_rx));
}

void panel_ultima_muestra(panel_muestra_t *m)
{
    const uint32_t est = save_and_disable_interrupts();
    *m = s_ultima;
    restore_interrupts(est);
}

/** @brief Contacto si Z1 > umbral. */
void panel_fijar_umbral(uint16_t umbral) { s_umbral = umbral; }

uint32_t panel_duracion_us(void) { return s_duracion_us; }
uint32_t panel_errores(void)     { return s_errores; }
