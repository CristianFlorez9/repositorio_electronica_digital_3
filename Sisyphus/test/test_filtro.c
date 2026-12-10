/**
 * @file test_filtro.c
 * @brief Pruebas del filtro de posición (app/filtro.c) en el computador.
 */
#include "prueba.h"
#include "filtro.h"
#include <stdlib.h>

int main(void)
{
    filtro_t f;
    filtro_iniciar(&f, 0.5f, 35.0f);

    /* 1. La primera muestra inicializa sin retraso. */
    VERIFICAR(filtro_actualizar(&f, 10.0f) && CERCA(filtro_valor(&f), 10.0f, 1e-6), "primera muestra");

    /* 2. Escalón pequeño: converge geométricamente con α = 0,5. */
    filtro_actualizar(&f, 20.0f);
    VERIFICAR(CERCA(filtro_valor(&f), 15.0f, 1e-6), "un paso: 15 (es %f)", (double)filtro_valor(&f));
    for (int k = 0; k < 20; k++) filtro_actualizar(&f, 20.0f);
    VERIFICAR(CERCA(filtro_valor(&f), 20.0f, 1e-3), "converge a 20");

    /* 3. Salto imposible aislado: se descarta. */
    VERIFICAR(!filtro_actualizar(&f, 90.0f), "salto de 70 mm rechazado");
    VERIFICAR(CERCA(filtro_valor(&f), 20.0f, 1e-3), "el valor no cambia con el salto");
    VERIFICAR(filtro_actualizar(&f, 21.0f), "la siguiente muestra normal se acepta");

    /* 4. Salto persistente (3 muestras): es real y se acepta. */
    filtro_actualizar(&f, -60.0f);
    filtro_actualizar(&f, -60.0f);
    VERIFICAR(filtro_actualizar(&f, -60.0f) && CERCA(filtro_valor(&f), -60.0f, 1e-6),
              "salto persistente aceptado en 3 muestras");

    /* 5. Reinicio. */
    filtro_reiniciar(&f);
    VERIFICAR(filtro_actualizar(&f, 5.0f) && CERCA(filtro_valor(&f), 5.0f, 1e-6), "reinicio");

    /* 6. Reducción de ruido: desviación estándar de ruido blanco uniforme. */
    filtro_iniciar(&f, 0.5f, 35.0f);
    srand(1);
    double s_in = 0, s_out = 0;
    const int n = 20000;
    for (int k = 0; k < n; k++) {
        const float r = ((float)rand() / (float)RAND_MAX - 0.5f) * 2.0f;  /* ±1 mm */
        filtro_actualizar(&f, r);
        if (k > 100) { s_in += (double)(r * r); s_out += (double)(filtro_valor(&f) * filtro_valor(&f)); }
    }
    const double red = sqrt(s_out / s_in);
    /* Teórico para α = 0,5: sqrt(α/(2−α)) = 0,577 */
    VERIFICAR(red > 0.55 && red < 0.61, "ruido reducido a %.3f (teórico 0,577)", red);

    RESUMEN("test_filtro");
}
