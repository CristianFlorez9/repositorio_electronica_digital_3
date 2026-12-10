/**
 * @file pid.c
 * @brief Implementación del PID discreto (ver pid.h).
 *
 * Ecuaciones, con e[k] = y[k] − r[k] y Ts fijo:
 *
 *     P[k] = kp·e[k]
 *     D[k] = kd·(ẏf[k] − ṙ[k]),  ẏf[k] = ẏf[k−1] + β·((y[k] − y[k−1])/Ts − ẏf[k−1]),
 *            β = Ts/(tau_d + Ts),  ṙ = velocidad conocida de la referencia (0 si es fija)
 *     I[k] = I[k−1] + ki·Ts·e[k]   (solo si |e| < banda_i y no empeora una saturación;
 *                                   |I| ≤ i_max)
 *     u[k] = sat(P + I + D, ±u_max)
 */
#include "pid.h"

static float limitar(float v, float lim)
{
    if (v > lim)  return lim;
    if (v < -lim) return -lim;
    return v;
}

void pid_iniciar(pid_ctrl_t *c, float kp, float ki, float kd, float tau_d,
                 float ts, float u_max, float i_max, float banda_i)
{
    c->banda_i = banda_i;
    c->tau_d = tau_d;
    c->ts    = ts;
    c->u_max = u_max;
    c->i_max = i_max;
    pid_ganancias(c, kp, ki, kd);
    pid_reiniciar(c);
}

void pid_ganancias(pid_ctrl_t *c, float kp, float ki, float kd)
{
    c->kp = kp;
    c->ki = ki;
    c->kd = kd;
}

void pid_reiniciar(pid_ctrl_t *c)
{
    c->integral = 0.0f;
    pid_congelar(c);
}

/** @brief Olvida la derivada y la salida, pero conserva el integral. */
void pid_congelar(pid_ctrl_t *c)
{
    c->derivada   = 0.0f;
    c->medida_ant = 0.0f;
    c->primera    = true;
    c->p = c->d = c->u = 0.0f;
    c->i = c->integral;
}

float pid_actualizar(pid_ctrl_t *c, float referencia, float vel_referencia, float medida)
{
    const float e = medida - referencia;

    /* Derivada de la medida, filtrada. En la primera muestra no hay medida anterior. */
    if (c->primera) {
        c->medida_ant = medida;
        c->derivada   = 0.0f;
        c->primera    = false;
    }
    const float bruta = (medida - c->medida_ant) / c->ts;
    const float beta  = c->ts / (c->tau_d + c->ts);
    c->derivada  += beta * (bruta - c->derivada);
    c->medida_ant = medida;

    c->p = c->kp * e;
    c->d = c->kd * (c->derivada - vel_referencia);

    /* Integración condicional: se prueba el nuevo integral y se descarta si la salida
       quedaría saturada en el mismo sentido en que empuja el error. */
    const float i_nuevo = limitar(c->integral + c->ki * c->ts * e, c->i_max);
    const float u_prueba = c->p + i_nuevo + c->d;
    const bool satura_arriba = (u_prueba >  c->u_max) && (e > 0.0f);
    const bool satura_abajo  = (u_prueba < -c->u_max) && (e < 0.0f);
    const bool en_banda = (e < c->banda_i) && (e > -c->banda_i);
    if (en_banda && !satura_arriba && !satura_abajo) {
        c->integral = i_nuevo;
    }
    c->i = c->integral;

    c->u = limitar(c->p + c->i + c->d, c->u_max);
    return c->u;
}
