/**
 * @file telemetria.c
 * @brief Implementación de la telemetría (ver telemetria.h).
 */
#include "telemetria.h"
#include "serial_usb.h"

#define LINEA_MAX 200u

static tel_formato_t s_formato = TEL_OFF;   /* el mismo puerto lleva los comandos */

/* ----------------------------------------------------------------------------------- */
/** @brief Escribe un entero con signo en decimal. @return caracteres escritos */
size_t tel_fmt_int(char *dst, int32_t v)
{
    char tmp[12];
    size_t n = 0, k = 0;
    uint32_t u;
    if (v < 0) {
        dst[n++] = '-';
        u = (uint32_t)(-(v + 1)) + 1u;   /* sin desbordar con INT32_MIN */
    } else {
        u = (uint32_t)v;
    }
    do {
        tmp[k++] = (char)('0' + (u % 10u));
        u /= 10u;
    } while (u != 0u);
    while (k > 0u) dst[n++] = tmp[--k];
    return n;
}

/** @brief Escribe un número en punto fijo con 1 a 3 decimales, redondeado. */
size_t tel_fmt_fijo(char *dst, float v, unsigned decimales)
{
    static const int32_t escala[4] = { 1, 10, 100, 1000 };
    if (decimales > 3u) decimales = 3u;
    if (v > 2.0e6f)  v = 2.0e6f;          /* evitar desbordes del entero */
    if (v < -2.0e6f) v = -2.0e6f;
    const float f = v * (float)escala[decimales];
    const int32_t q = (int32_t)(f + ((f >= 0.0f) ? 0.5f : -0.5f));
    const int32_t ent = q / escala[decimales];
    int32_t frac = q % escala[decimales];
    size_t n = 0;
    if (q < 0) {
        dst[n++] = '-';
        frac = -frac;
        n += tel_fmt_int(dst + n, -ent);
    } else {
        n += tel_fmt_int(dst + n, ent);
    }
    if (decimales > 0u) {
        dst[n++] = '.';
        for (unsigned d = decimales; d > 0u; d--) {
            dst[n + d - 1u] = (char)('0' + (frac % 10));
            frac /= 10;
        }
        n += decimales;
    }
    return n;
}

/* ----------------------------------------------------------------------------------- */
typedef struct { char *p; size_t n; } linea_t;

static void l_txt(linea_t *l, const char *s)
{
    while (*s != '\0' && l->n < LINEA_MAX - 16u) l->p[l->n++] = *s++;
}
static void l_int(linea_t *l, int32_t v)            { l->n += tel_fmt_int(l->p + l->n, v); }
static void l_fij(linea_t *l, float v, unsigned d)  { l->n += tel_fmt_fijo(l->p + l->n, v, d); }
static void l_sep(linea_t *l)                       { l->p[l->n++] = ','; }
/** Campo etiqueta:valor para el Serial Plotter. */
static void l_par(linea_t *l, const char *etq, float v, bool ultimo)
{
    l_txt(l, etq);
    l->p[l->n++] = ':';
    l_fij(l, v, 1);
    if (!ultimo) l_sep(l);
}

void telemetria_texto(const char *s)
{
    size_t n = 0;
    while (s[n] != '\0') n++;
    (void)serial_escribir((const uint8_t *)s, n);
}

void telemetria_formato(tel_formato_t f)
{
    s_formato = f;
    telemetria_encabezado();
}

tel_formato_t telemetria_formato_actual(void)
{
    return s_formato;
}

void telemetria_encabezado(void)
{
    switch (s_formato) {
    case TEL_CSV:
        telemetria_texto("#t_ms,modo,causa,valida,x_mm,y_mm,ref_x,ref_y,ex,ey,ux_deg,uy_deg,"
                         "s1_deg,s2_deg,s3_deg,t_ctrl_us,t_panel_us,desbordes\n");
        break;
    case TEL_PID:
        telemetria_texto("#t_ms,ex,px,ix,dx,ux,ey,py,iy,dy,uy,kp,ki,kd\n");
        break;
    case TEL_CRUDO:
        telemetria_texto("#t_ms,x_crudo,y_crudo,za,zb,zb_menos_za,disp_x,disp_y,contacto,"
                         "lim:x_min,x_max,y_min,y_max,capturando\n");
        break;
    default:
        break;
    }
}

/**
 * @brief Arma y envía una línea según el formato vigente. Se llama cada 50 ms desde el
 *        lazo principal, con una copia consistente del estado.
 */
void telemetria_enviar(const sisyphus_estado_t *e, const tel_tiempos_t *t)
{
    char buf[LINEA_MAX];
    linea_t l = { buf, 0 };

    switch (s_formato) {
    case TEL_CSV:
        l_int(&l, (int32_t)t->t_ms);        l_sep(&l);
        l_int(&l, (int32_t)e->modo);        l_sep(&l);
        l_int(&l, (int32_t)e->causa);       l_sep(&l);
        l_int(&l, e->valida ? 1 : 0);       l_sep(&l);
        l_fij(&l, e->x, 1);     l_sep(&l);
        l_fij(&l, e->y, 1);     l_sep(&l);
        l_fij(&l, e->ref_x, 1); l_sep(&l);
        l_fij(&l, e->ref_y, 1); l_sep(&l);
        l_fij(&l, e->ex, 1);    l_sep(&l);
        l_fij(&l, e->ey, 1);    l_sep(&l);
        l_fij(&l, e->ux, 2);    l_sep(&l);
        l_fij(&l, e->uy, 2);    l_sep(&l);
        l_fij(&l, t->servo_deg[0], 1); l_sep(&l);
        l_fij(&l, t->servo_deg[1], 1); l_sep(&l);
        l_fij(&l, t->servo_deg[2], 1); l_sep(&l);
        l_int(&l, (int32_t)t->t_ctrl_max_us); l_sep(&l);
        l_int(&l, (int32_t)t->t_panel_us);    l_sep(&l);
        l_int(&l, (int32_t)t->desbordes);
        break;

    case TEL_PLOT:
        l_par(&l, "x", e->x, false);
        l_par(&l, "y", e->y, false);
        l_par(&l, "ref_x", e->ref_x, false);
        l_par(&l, "ref_y", e->ref_y, false);
        l_par(&l, "ux_x10", 10.0f * e->ux, false);   /* ×10 para verlo a escala con los mm */
        l_par(&l, "uy_x10", 10.0f * e->uy, true);
        break;

    case TEL_PID:
        l_int(&l, (int32_t)t->t_ms); l_sep(&l);
        l_fij(&l, e->ex, 1); l_sep(&l);
        l_fij(&l, e->px, 2); l_sep(&l); l_fij(&l, e->ix, 2); l_sep(&l);
        l_fij(&l, e->dx, 2); l_sep(&l); l_fij(&l, e->ux, 2); l_sep(&l);
        l_fij(&l, e->ey, 1); l_sep(&l);
        l_fij(&l, e->py, 2); l_sep(&l); l_fij(&l, e->iy, 2); l_sep(&l);
        l_fij(&l, e->dy, 2); l_sep(&l); l_fij(&l, e->uy, 2); l_sep(&l);
        l_fij(&l, e->cal.kp, 3); l_sep(&l); l_fij(&l, e->cal.ki, 3); l_sep(&l);
        l_fij(&l, e->cal.kd, 3);
        break;

    case TEL_CRUDO:
        l_int(&l, (int32_t)t->t_ms);        l_sep(&l);
        l_int(&l, e->crudo.x);              l_sep(&l);
        l_int(&l, e->crudo.y);              l_sep(&l);
        l_int(&l, e->crudo.za);             l_sep(&l);
        l_int(&l, e->crudo.zb);             l_sep(&l);
        l_int(&l, (int32_t)e->crudo.zb - (int32_t)e->crudo.za); l_sep(&l);
        l_int(&l, e->crudo.disp_x);         l_sep(&l);
        l_int(&l, e->crudo.disp_y);         l_sep(&l);
        l_int(&l, e->crudo.contacto ? 1 : 0); l_sep(&l);
        l_int(&l, e->cal.x_min); l_sep(&l); l_int(&l, e->cal.x_max); l_sep(&l);
        l_int(&l, e->cal.y_min); l_sep(&l); l_int(&l, e->cal.y_max); l_sep(&l);
        l_int(&l, e->capturando_limites ? 1 : 0);
        break;

    default:
        return;
    }
    buf[l.n++] = '\n';
    (void)serial_escribir((const uint8_t *)buf, l.n);
}
