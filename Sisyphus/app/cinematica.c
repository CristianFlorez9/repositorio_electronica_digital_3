/**
 * @file cinematica.c
 * @brief Implementación de la cinemática inversa 3-RRS (ver cinematica.h).
 *
 * Se usa float de precisión simple: en el RP2040 las funciones sqrtf, atan2f, sinf, cosf
 * y tanf del SDK usan las rutinas optimizadas de la ROM. Un cálculo completo de los tres
 * brazos toma del orden de decenas de microsegundos.
 */
#include "cinematica.h"
#include <math.h>

#define GRAD_A_RAD (3.14159265f / 180.0f)
#define RAD_A_GRAD (180.0f / 3.14159265f)

static cinematica_geom_t s_geo;
static float s_theta_plano[CINEMATICA_BRAZOS];
static float s_cos_b[CINEMATICA_BRAZOS];
static float s_sin_b[CINEMATICA_BRAZOS];
static float s_incl_max = 0.0f;

/**
 * @brief Ángulo absoluto de un brazo para una inclinación dada.
 * @param brazo      0, 1 o 2 (S1, S2, S3)
 * @param incl_x_deg inclinación pedida alrededor de Y (pendiente en X), grados
 * @param incl_y_deg inclinación pedida alrededor de X (pendiente en Y), grados
 * @param theta_deg  salida: ángulo del brazo del servo sobre la horizontal, hacia afuera
 * @param rotula     salida opcional: posición (x, y, z) de la rótula superior
 * @return false si la geometría no alcanza esa inclinación
 */
bool cinematica_brazo(unsigned brazo, float incl_x_deg, float incl_y_deg,
                      float *theta_deg, float rotula[3])
{
    const float cb = s_cos_b[brazo];
    const float sb = s_sin_b[brazo];

    /* Normal de la plataforma n = (a, b, c), unitaria. */
    float a = -tanf(incl_x_deg * GRAD_A_RAD);
    float b = -tanf(incl_y_deg * GRAD_A_RAD);
    float c = 1.0f;
    const float nn = sqrtf(a * a + b * b + c * c);
    a /= nn; b /= nn; c /= nn;

    /* Dirección sobre la plataforma contenida en el plano vertical del brazo:
       d ∝ c·r − (n·r)·ẑ, con r = (cos β, sin β, 0). */
    const float nr = a * cb + b * sb;
    const float nd = sqrtf(c * c + nr * nr);
    const float rho_a = s_geo.lp * c / nd;               /* coordenada radial de la rótula */
    const float z_a   = s_geo.h - s_geo.lp * nr / nd;    /* altura de la rótula */

    if (rotula != 0) {
        rotula[0] = rho_a * cb;
        rotula[1] = rho_a * sb;
        rotula[2] = z_a;
    }

    /* Intersección de circunferencias en el plano (ρ, z):
       centro B = (lb, 0) radio l2;  centro A = (ρa, za) radio l1. */
    const float dx = rho_a - s_geo.lb;
    const float dz = z_a;
    const float d2 = dx * dx + dz * dz;
    const float d  = sqrtf(d2);
    const float l1 = s_geo.l1, l2 = s_geo.l2;
    if (d > (l1 + l2) || d < fabsf(l1 - l2) || d < 1e-6f) {
        return false;
    }
    const float m  = (l2 * l2 - l1 * l1 + d2) / (2.0f * d);  /* distancia de B al punto medio */
    const float h2 = l2 * l2 - m * m;
    if (h2 < 0.0f) {
        return false;
    }
    const float hh = sqrtf(h2);
    const float mx = s_geo.lb + m * dx / d;
    const float mz = m * dz / d;
    /* Las dos soluciones: M ± hh·(−dz, dx)/d. */
    const float c1r = mx - hh * dz / d, c1z = mz + hh * dx / d;
    const float c2r = mx + hh * dz / d, c2z = mz - hh * dx / d;
    float cr, cz;
    if (s_geo.codo_afuera) {
        if (c1r >= c2r) { cr = c1r; cz = c1z; } else { cr = c2r; cz = c2z; }
    } else {
        if (c1r <  c2r) { cr = c1r; cz = c1z; } else { cr = c2r; cz = c2z; }
    }

    *theta_deg = atan2f(cz, cr - s_geo.lb) * RAD_A_GRAD;
    return true;
}

static bool alcanzable(float mag_deg)
{
    float t;
    for (unsigned k = 0; k < 72u; k++) {               /* direcciones cada 5° */
        const float ang = (float)k * 5.0f * GRAD_A_RAD;
        const float ix = mag_deg * cosf(ang);
        const float iy = mag_deg * sinf(ang);
        for (unsigned i = 0; i < CINEMATICA_BRAZOS; i++) {
            if (!cinematica_brazo(i, ix, iy, &t, 0)) {
                return false;
            }
        }
    }
    return true;
}

/**
 * @brief Guarda la geometría, calcula los ángulos en plano y la inclinación máxima.
 * @param g                    geometría de la plataforma
 * @param incl_max_pedida_deg  límite pedido por configuración
 * @return false si la plataforma no puede quedar plana a la altura h (geometría errónea)
 */
bool cinematica_iniciar(const cinematica_geom_t *g, float incl_max_pedida_deg)
{
    s_geo = *g;
    for (unsigned i = 0; i < CINEMATICA_BRAZOS; i++) {
        const float beta = (float)i * 120.0f * GRAD_A_RAD;
        s_cos_b[i] = cosf(beta);
        s_sin_b[i] = sinf(beta);
        if (!cinematica_brazo(i, 0.0f, 0.0f, &s_theta_plano[i], 0)) {
            s_incl_max = 0.0f;
            return false;
        }
    }

    /* Bisección sobre el módulo de la inclinación: el mayor valor alcanzable en todas
       las direcciones, con 0,5° de margen. */
    float lo = 0.0f, hi = 30.0f;
    while (hi - lo > 0.05f) {
        const float mid = 0.5f * (lo + hi);
        if (alcanzable(mid)) lo = mid; else hi = mid;
    }
    lo -= 0.5f;
    if (lo < 0.0f) lo = 0.0f;
    s_incl_max = (incl_max_pedida_deg < lo) ? incl_max_pedida_deg : lo;
    return true;
}

/** @brief Recorta el vector (θx, θy) a la inclinación máxima conservando su dirección. */
void cinematica_limitar(float *incl_x_deg, float *incl_y_deg)
{
    const float mag = sqrtf((*incl_x_deg) * (*incl_x_deg) + (*incl_y_deg) * (*incl_y_deg));
    if (mag > s_incl_max && mag > 0.0f) {
        const float k = s_incl_max / mag;
        *incl_x_deg *= k;
        *incl_y_deg *= k;
    }
}

/**
 * @brief Inclinación deseada -> ángulo de cada brazo respecto a su posición en plano.
 * @return false si alguna inclinación no tiene solución (no se modifica la salida)
 */
bool cinematica_resolver(float incl_x_deg, float incl_y_deg,
                         float delta_brazo_deg[CINEMATICA_BRAZOS])
{
    float t[CINEMATICA_BRAZOS];
    cinematica_limitar(&incl_x_deg, &incl_y_deg);
    for (unsigned i = 0; i < CINEMATICA_BRAZOS; i++) {
        if (!cinematica_brazo(i, incl_x_deg, incl_y_deg, &t[i], 0)) {
            return false;
        }
    }
    for (unsigned i = 0; i < CINEMATICA_BRAZOS; i++) {
        delta_brazo_deg[i] = t[i] - s_theta_plano[i];
    }
    return true;
}

float cinematica_inclinacion_max(void)
{
    return s_incl_max;
}

float cinematica_angulo_plano(unsigned brazo)
{
    return (brazo < CINEMATICA_BRAZOS) ? s_theta_plano[brazo] : 0.0f;
}
