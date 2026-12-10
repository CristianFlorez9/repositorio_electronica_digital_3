/**
 * @file main.c
 * @brief Punto de entrada de Sisyphus: balanceador de bola sobre plataforma 3-RRS con
 *        panel resistivo de 4 hilos, servos MG996R en un driver PCA9685 y
 *        Raspberry Pi Pico (RP2040).
 *
 * Secuencia:
 * 1. Reloj del sistema a 125 MHz explícito (los divisores del ADC dependen de él).
 * 2. Calibración: la guardada en la flash con `guardar`; si no hay o no es válida, la de
 *    config_control.h.
 * 3. Drivers: pines de prueba y LED de la placa, puerto serial USB, y el PCA9685 por I2C
 *    con los servos ya en su neutro (plataforma plana).
 * 4. Aplicación: núcleo de control, panel, IRQ de software y temporizador de 100 Hz.
 * 5. Watchdog de 100 ms.
 * 6. Lazo principal, despertado por cualquier interrupción (WFI):
 *    - cada ciclo de control completado alimenta el watchdog: si la cadena
 *      temporizador -> panel -> control se detiene, el RP2040 se reinicia;
 *    - atiende los comandos del puerto serial;
 *    - envía telemetría cada 50 ms (si está activa) y actualiza el LED de la placa.
 *
 * El lazo principal no calcula nada del control: eso ocurre en interrupciones.
 *
 * Si el RP2040 se reinicia, el PCA9685 conserva los últimos pulsos (los servos se quedan
 * donde estaban) hasta que el arranque los devuelve al neutro.
 */
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/watchdog.h"
#include "hardware/sync.h"

#include "drivers/pines.h"
#include "drivers/serial_usb.h"
#include "drivers/servos_pca9685.h"
#include "drivers/temporizador.h"
#include "drivers/memoria_flash.h"
#include "app/calibracion.h"
#include "app/config_control.h"
#include "app/sisyphus.h"
#include "app/tarea_control.h"
#include "app/telemetria.h"
#include "app/comandos.h"

#define CICLOS_TELEMETRIA  (TELEMETRIA_PERIODO_MS * CTRL_FRECUENCIA_HZ / 1000u)

/** Mensajes de arranque, que se repiten al abrir el terminal (se perderían si el
    terminal se abre después de encender). */
static bool s_reinicio_wdt, s_de_flash, s_pca_ok, s_geo_defecto;

/** Una línea de la bienvenida, con una pausa corta para que el USB la alcance a enviar
    (si no, el final del saludo se pierde y con él los avisos importantes). */
static void linea_bienvenida(const char *s)
{
    telemetria_texto(s);
    watchdog_update();
    busy_wait_ms(4);
}

static void bienvenida(void)
{
    linea_bienvenida("#Sisyphus - Equipo Lobos - Electronica Digital 3\n");
    if (s_reinicio_wdt) linea_bienvenida("#AVISO: reinicio causado por el watchdog\n");
    linea_bienvenida(s_de_flash ? "#Calibracion cargada de la flash\n"
                                : "#Calibracion por defecto (config_control.h); 'guardar' la fija\n");
    if (s_geo_defecto) {
        linea_bienvenida("#AVISO: la geometria guardada no tiene solucion; se usa la de config_control.h\n");
    }
    if (!s_pca_ok) {
        linea_bienvenida("#ERROR: el PCA9685 no responde por I2C (revisar SDA GP4, SCL GP5, VCC 3V3, GND)\n");
    }
    linea_bienvenida(servos_habilitados() ? "#Motores ON\n"
                                          : "#Motores OFF: servos sueltos. 'motores on' los activa.\n");
    linea_bienvenida("#Modo INIT: ponga la bola en el centro y escriba 'cal'. 'ayuda' lista los comandos.\n");
    telemetria_encabezado();
}

int main(void)
{
    set_sys_clock_khz(125000, true);
    s_reinicio_wdt = watchdog_caused_reboot();

    /* Calibración guardada, o la de config_control.h. */
    static calibracion_t cal;
    memoria_leer(&cal, sizeof cal);
    s_de_flash = calibracion_valida(&cal);
    if (!s_de_flash) {
        calibracion_por_defecto(&cal);
    }

    pines_iniciar();
    serial_iniciar();
    s_pca_ok = servos_iniciar(cal.neutro_deg, cal.osc_hz);

    bool ok = tarea_control_iniciar(&cal);
    if (!ok && s_de_flash) {
        s_geo_defecto = true;
        calibracion_por_defecto(&cal);
        ok = tarea_control_iniciar(&cal);
    }
    if (!ok) {
        /* Geometría imposible: no se arranca el control; se avisa cada segundo. */
        while (true) {
            telemetria_texto("#ERROR: la geometria de config_control.h no tiene solucion\n");
            led_placa_mostrar(2u, to_ms_since_boot(get_absolute_time()));
            busy_wait_ms(1000);
        }
    }

    watchdog_enable(WATCHDOG_MS, true);

    uint32_t ciclos_ant = tarea_control_ciclos();
    uint32_t ciclos_tel = 0u;
    bool conectado_ant = false;
    bool bienvenida_pendiente = false;
    uint32_t bienvenida_ms = 0u;
    char linea[64];
    sisyphus_estado_t est;
    tel_tiempos_t tiempos;

    while (true) {
        __wfi();   /* dormir hasta la siguiente interrupción (al menos 100 por segundo) */

        const uint32_t ciclos = tarea_control_ciclos();
        if (ciclos != ciclos_ant) {
            ciclos_ant = ciclos;
            watchdog_update();

            if (++ciclos_tel >= CICLOS_TELEMETRIA) {
                ciclos_tel = 0u;
                tarea_control_copiar(&est, &tiempos);
                tiempos.t_ms = temporizador_ahora_us() / 1000u;
                tiempos.serial_perdidos = serial_perdidos();
                telemetria_enviar(&est, &tiempos);
                led_placa_mostrar((uint32_t)est.modo, tiempos.t_ms);
                comandos_periodico();
            }
        }

        /* Se acaba de abrir el terminal: saludar 300 ms después, cuando ya está leyendo. */
        const bool conectado = serial_conectado();
        const uint32_t ahora_ms = to_ms_since_boot(get_absolute_time());
        if (conectado && !conectado_ant) {
            bienvenida_ms = ahora_ms + 300u;
            bienvenida_pendiente = true;
        }
        if (!conectado) {
            bienvenida_pendiente = false;
        }
        if (bienvenida_pendiente && (int32_t)(ahora_ms - bienvenida_ms) >= 0) {
            bienvenida_pendiente = false;
            bienvenida();
        }
        conectado_ant = conectado;

        servos_vigilar();            /* reinicia el I2C si las tramas se atascan */

        if (serial_linea(linea, sizeof linea)) {
            comandos_procesar(linea);
        }
    }
}
