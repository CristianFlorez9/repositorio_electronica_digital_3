/**
 * @file prueba.h
 * @brief Macros mínimas para las pruebas en el computador (sin dependencias).
 */
#ifndef PRUEBA_H
#define PRUEBA_H

#include <stdio.h>
#include <math.h>

static int g_fallas = 0;
static int g_pruebas = 0;

#define VERIFICAR(cond, ...) do {                                         \
        g_pruebas++;                                                      \
        if (!(cond)) {                                                    \
            g_fallas++;                                                   \
            printf("  FALLA %s:%d: ", __FILE__, __LINE__);                \
            printf(__VA_ARGS__);                                          \
            printf("\n");                                                 \
        }                                                                 \
    } while (0)

#define CERCA(a, b, tol) (fabs((double)(a) - (double)(b)) <= (double)(tol))

#define RESUMEN(nombre) do {                                              \
        printf("%s: %d verificaciones, %d fallas\n", nombre, g_pruebas, g_fallas); \
        return g_fallas == 0 ? 0 : 1;                                     \
    } while (0)

#endif /* PRUEBA_H */
