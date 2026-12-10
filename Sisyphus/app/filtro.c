/**
 * @file filtro.c
 * @brief Implementación del filtro de posición (ver filtro.h).
 */
#include "filtro.h"

/** Rechazos seguidos tras los cuales se acepta la nueva posición (la bola sí se movió:
    p. ej. alguien la levantó y la puso en otro lugar sin que se perdiera el contacto). */
#define FILTRO_RECHAZOS_MAX 3u

void filtro_iniciar(filtro_t *f, float alfa, float salto_max)
{
    f->alfa      = alfa;
    f->salto_max = salto_max;
    filtro_reiniciar(f);
}

void filtro_reiniciar(filtro_t *f)
{
    f->y        = 0.0f;
    f->iniciado = false;
    f->rechazos = 0u;
    f->reiniciado = false;
}

/**
 * @brief Procesa una muestra.
 * @return true si la muestra se aceptó; false si se descartó por salto.
 */
bool filtro_actualizar(filtro_t *f, float x)
{
    f->reiniciado = false;
    if (!f->iniciado) {
        f->y        = x;
        f->iniciado = true;
        f->rechazos = 0u;
        return true;
    }

    float dif = x - f->y;
    float mag = (dif < 0.0f) ? -dif : dif;
    if (mag > f->salto_max) {
        f->rechazos++;
        if (f->rechazos < FILTRO_RECHAZOS_MAX) {
            return false;
        }
        /* El salto persiste: es real. Se reinicia en la nueva posición. */
        f->y          = x;
        f->rechazos   = 0u;
        f->reiniciado = true;
        return true;
    }

    f->rechazos = 0u;
    f->y += f->alfa * dif;
    return true;
}

float filtro_valor(const filtro_t *f)
{
    return f->y;
}
