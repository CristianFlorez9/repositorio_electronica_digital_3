/**
 * @file test_cinematica.c
 * @brief Pruebas de la cinemática inversa 3-RRS (app/cinematica.c) en el computador.
 *
 * 1. Cierre geométrico: con el ángulo calculado, el codo queda a l2 del eje del servo y a
 *    l1 de la rótula, para cientos de inclinaciones.
 * 2. Orientación: el plano que pasa por las tres rótulas tiene la pendiente pedida.
 * 3. Sentido: θx > 0 levanta el brazo S1 (eje +X).
 * 4. Comparación con el código Python del proyecto de referencia (I-M Robotics Lab),
 *    valores obtenidos ejecutando su robotKinematics.py con la misma geometría.
 */
#include "prueba.h"
#include "cinematica.h"
#include "config_control.h"

static const cinematica_geom_t GEO = {
    GEO_RADIO_PLATAFORMA_MM, GEO_BRAZO_SUPERIOR_MM, GEO_BRAZO_INFERIOR_MM,
    GEO_RADIO_BASE_MM, GEO_ALTURA_MM, GEO_CODO_AFUERA != 0
};

int main(void)
{
    VERIFICAR(cinematica_iniciar(&GEO, 30.0f), "la geometría de referencia tiene solución");
    const float imax = cinematica_inclinacion_max();
    printf("  inclinación máxima alcanzable: %.2f° (referencia Python: 16,26°)\n", (double)imax);
    VERIFICAR(imax > 15.5f && imax < 17.0f, "inclinación máxima ≈ 16°");
    VERIFICAR(CERCA(cinematica_angulo_plano(0), 28.0763, 0.01), "ángulo en plano 28,076° (es %f)",
              (double)cinematica_angulo_plano(0));

    /* 1 y 2: barrido de inclinaciones. */
    double err_cierre = 0.0, err_pend = 0.0;
    int n = 0;
    for (float ix = -15.0f; ix <= 15.0f; ix += 1.5f) {
        for (float iy = -15.0f; iy <= 15.0f; iy += 1.5f) {
            if (ix * ix + iy * iy > imax * imax) continue;
            float A[3][3], th[3];
            int ok = 1;
            for (unsigned i = 0; i < 3; i++) ok &= cinematica_brazo(i, ix, iy, &th[i], A[i]);
            VERIFICAR(ok, "solución en (%g, %g)", (double)ix, (double)iy);
            for (unsigned i = 0; i < 3; i++) {
                const double b = (double)i * 120.0 * M_PI / 180.0;
                const double t = (double)th[i] * M_PI / 180.0;
                const double rho = GEO.lb + GEO.l2 * cos(t);
                const double C[3] = { rho * cos(b), rho * sin(b), GEO.l2 * sin(t) };
                const double d = sqrt(pow(A[i][0] - C[0], 2) + pow(A[i][1] - C[1], 2) + pow(A[i][2] - C[2], 2));
                if (fabs(d - GEO.l1) > err_cierre) err_cierre = fabs(d - GEO.l1);
            }
            /* Normal del plano de las rótulas: (A1−A0) × (A2−A0). */
            double u[3], v[3], nn[3];
            for (int k = 0; k < 3; k++) { u[k] = A[1][k] - A[0][k]; v[k] = A[2][k] - A[0][k]; }
            nn[0] = u[1] * v[2] - u[2] * v[1];
            nn[1] = u[2] * v[0] - u[0] * v[2];
            nn[2] = u[0] * v[1] - u[1] * v[0];
            const double px = -nn[0] / nn[2], py = -nn[1] / nn[2];   /* dz/dx, dz/dy */
            const double ex = fabs(px - tan((double)ix * M_PI / 180.0));
            const double ey = fabs(py - tan((double)iy * M_PI / 180.0));
            if (ex > err_pend) err_pend = ex;
            if (ey > err_pend) err_pend = ey;
            n++;
        }
    }
    printf("  %d inclinaciones: error de cierre máx %.2e mm, error de pendiente máx %.2e\n",
           n, err_cierre, err_pend);
    VERIFICAR(err_cierre < 1e-3, "cierre geométrico");
    VERIFICAR(err_pend < 1e-4, "el plano tiene la pendiente pedida");

    /* 3: sentido. */
    float d[3];
    VERIFICAR(cinematica_resolver(5.0f, 0.0f, d), "resolver (5, 0)");
    VERIFICAR(d[0] > 0.0f && d[1] < 0.0f && d[2] < 0.0f, "θx > 0 sube S1 y baja S2, S3");
    VERIFICAR(cinematica_resolver(0.0f, 5.0f, d), "resolver (0, 5)");
    VERIFICAR(CERCA(d[0], 0.0, 1e-4) && d[1] > 0.0f && d[2] < 0.0f, "θy > 0 sube S2 (120°), baja S3");

    /* 4: comparación con el Python original (su θ=5°, φ=0° equivale a nuestro θx = −5°;
          su brazo 2 está en +X = nuestro S1). Valores: [4.29, -8.03, 4.29] -> S1 = −8,03. */
    cinematica_resolver(-5.0f, 0.0f, d);
    VERIFICAR(CERCA(d[0], -8.03, 0.01) && CERCA(d[1], 4.29, 0.01) && CERCA(d[2], 4.29, 0.01),
              "igual al original (−5, 0): %.2f %.2f %.2f", (double)d[0], (double)d[1], (double)d[2]);
    cinematica_resolver(5.0f, 0.0f, d);
    VERIFICAR(CERCA(d[0], 8.81, 0.01) && CERCA(d[1], -4.10, 0.01) && CERCA(d[2], -4.10, 0.01),
              "igual al original (5, 0): %.2f %.2f %.2f", (double)d[0], (double)d[1], (double)d[2]);

    /* 5: límite circular de la inclinación. */
    float ix = 20.0f, iy = 20.0f;
    cinematica_limitar(&ix, &iy);
    VERIFICAR(CERCA(sqrt((double)(ix * ix + iy * iy)), imax, 1e-3) && CERCA(ix, iy, 1e-5),
              "límite conserva la dirección");

    /* 6: geometría imposible se detecta. */
    cinematica_geom_t mala = GEO;
    mala.h = 200.0f;
    VERIFICAR(!cinematica_iniciar(&mala, 12.0f), "geometría imposible rechazada");

    RESUMEN("test_cinematica");
}
