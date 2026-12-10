# Pruebas en el computador (gcc o clang del PC, sin el SDK de la Pico).
#
#   cmake -S test -B build-test
#   cmake --build build-test
#   ctest --test-dir build-test --output-on-failure
#
cmake_minimum_required(VERSION 3.13)
project(SisyphusPruebas C)

set(CMAKE_C_STANDARD 11)
set(APP ${CMAKE_CURRENT_LIST_DIR}/../app)
set(DRV ${CMAKE_CURRENT_LIST_DIR}/../drivers)
add_compile_options(-Wall -Wextra -Wconversion -Wdouble-promotion -O2)
# El código de la aplicación usa float (como en la Pico); las pruebas, double.
add_compile_definitions(_DEFAULT_SOURCE)

enable_testing()

function(prueba nombre)
    add_executable(${nombre} ${nombre}.c ${ARGN})
    target_include_directories(${nombre} PRIVATE ${APP} ${DRV})
    target_link_libraries(${nombre} m)
    # Las pruebas comparan floats con doubles a propósito.
    target_compile_options(${nombre} PRIVATE $<$<COMPILE_LANGUAGE:C>:-Wno-double-promotion>)
    add_test(NAME ${nombre} COMMAND ${nombre})
endfunction()

prueba(test_pid        ${APP}/pid.c)
prueba(test_filtro     ${APP}/filtro.c)
prueba(test_cinematica ${APP}/cinematica.c)
set(NUCLEO ${APP}/sisyphus.c ${APP}/pid.c ${APP}/filtro.c ${APP}/cinematica.c
           ${APP}/maquina_estados.c ${APP}/calibracion.c
           ${CMAKE_CURRENT_LIST_DIR}/servos_falso.c)
prueba(test_lazo        ${NUCLEO})
prueba(test_calibracion ${NUCLEO})
