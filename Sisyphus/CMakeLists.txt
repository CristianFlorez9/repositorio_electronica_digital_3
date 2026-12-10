# Generated CMake Pico project file
cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================

set(PICO_BOARD pico CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(Sisyphus C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# ------------------------------------------------------------------------------------
# Sensor de posición: ADC (panel directo a la Pico, por defecto) o XPT2046 (por SPI).
#   cmake -B build -DSISYPHUS_PANEL=XPT2046
# ------------------------------------------------------------------------------------
set(SISYPHUS_PANEL "ADC" CACHE STRING "Sensor del panel: ADC o XPT2046")
set_property(CACHE SISYPHUS_PANEL PROPERTY STRINGS ADC XPT2046)
if (SISYPHUS_PANEL STREQUAL "XPT2046")
    set(PANEL_FUENTE drivers/panel_xpt2046.c)
    set(PANEL_LIB hardware_spi)
    set(PANEL_DEF SISYPHUS_PANEL_XPT2046)
else()
    set(PANEL_FUENTE drivers/panel_adc.c)
    set(PANEL_LIB hardware_adc)
    set(PANEL_DEF SISYPHUS_PANEL_ADC)
endif()
message(STATUS "Sisyphus: panel = ${SISYPHUS_PANEL}")

add_executable(Sisyphus
    main.c
    app/sisyphus.c
    app/tarea_control.c
    app/pid.c
    app/filtro.c
    app/cinematica.c
    app/maquina_estados.c
    app/telemetria.c
    app/comandos.c
    app/calibracion.c
    drivers/pines.c
    drivers/temporizador.c
    drivers/servos_pca9685.c
    drivers/serial_usb.c
    drivers/memoria_flash.c
    ${PANEL_FUENTE}
)

target_compile_definitions(Sisyphus PRIVATE
    ${PANEL_DEF}
    # Con el terminal abierto, una línea espera como mucho 2 ms (por defecto 500 ms).
    PICO_STDIO_USB_STDOUT_TIMEOUT_US=2000
    # Enviar aunque el terminal no active DTR (el Monitor Serie de Arduino IDE no lo hace).
    PICO_STDIO_USB_CONNECTION_WITHOUT_DTR=1
    # Sin reinicio a BOOTSEL al abrir el puerto a 1200 baudios (Arduino IDE recuerda la
    # velocidad por puerto y lo dispararía sin querer). Para cargar: comando `bootsel`.
    PICO_STDIO_USB_ENABLE_RESET_VIA_BAUD_RATE=0
)

pico_set_program_name(Sisyphus "Sisyphus")
pico_set_program_version(Sisyphus "1.0")

# Comandos y telemetría por el USB de la Pico (puerto serial CDC). Sin UART.
# Con el USB activo, la extensión de VS Code y picotool pueden cargar el firmware sin
# pulsar BOOTSEL.
pico_enable_stdio_uart(Sisyphus 0)
pico_enable_stdio_usb(Sisyphus 1)

target_link_libraries(Sisyphus
    pico_stdlib
    hardware_adc
    hardware_dma
    hardware_irq
    hardware_i2c
    hardware_timer
    hardware_sync
    hardware_watchdog
    hardware_clocks
    hardware_flash
    ${PANEL_LIB}
)

target_include_directories(Sisyphus PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/app
    ${CMAKE_CURRENT_LIST_DIR}/drivers
)

# Advertencias estrictas solo para el código del proyecto (no para el SDK).
set_source_files_properties(
    main.c app/sisyphus.c app/tarea_control.c app/pid.c app/filtro.c app/cinematica.c
    app/maquina_estados.c app/telemetria.c app/comandos.c app/calibracion.c drivers/pines.c
    drivers/temporizador.c drivers/servos_pca9685.c drivers/serial_usb.c
    drivers/memoria_flash.c
    ${PANEL_FUENTE}
    PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Wconversion;-Wdouble-promotion"
)

# Generar archivos finales (.uf2, .elf, .bin) para flashear el Pico
pico_add_extra_outputs(Sisyphus)
