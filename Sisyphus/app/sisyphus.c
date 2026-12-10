/**
 * @file sisyphus.c
 * @brief Implementación del núcleo del ciclo de control (ver sisyphus.h).
 *
 * Marcos de referencia:
 * - Panel: X e Y crudos del digitalizador, origen en el centro del área activa.
 * - Plataforma: X hacia el servo S1, Y a 90° antihorario visto desde arriba. Se pasa del
 *   panel a la plataforma con intercambio, inversión y giro fino (calibración vigente).
 * - Origen (x0, y0): punto de la plataforma donde se quiere la bola, fijado con el comando `cal`.
 */
#include "sisyphus.h"
#include "config_control.h"
#include "pid.h"
#include "filtro.h"
#include "servos_pca9685.h"
#include <math.h>

/* ----------------------------------------------------------------------------------- */
/* Cola de comandos: un productor (lazo principal) y un consumidor (ciclo de control).  */
/* Sin bloqueo: cada índice lo escribe un solo lado y una barrera ordena los accesos.    */
/* ----------------------------------------------------------------------------------- */
#define COLA_TAM 8u
static sisyphus_cmd_t     s_cola[COLA_TAM];
static volatile uint32_t  s_cab;   /**< lo escribe solo el productor */
static volatile uint32_t  s_col;   /**< lo escribe solo el consumidor */

#define BARRERA() __atomic_thread_fence(__ATOMIC_SEQ_CST)

/* ----------------------------------------------------------------------------------- */
static pid_ctrl_t s_pid_x, s_pid_y;
static filtro_t   s_fx, s_fy;
static sisyphus_estado_t s_e;

static float s_rot_c, s_rot_s;          /**< coseno y seno del giro del panel */
static float s_xa, s_ya;                /**< posición filtrada respecto al centro del panel */
static bool  s_hay_bola;                /**< medida válida en el ciclo anterior */
static uint32_t s_invalidas;            /**< ciclos seguidos sin medida válida */
static float s_ux_ret, s_uy_ret;        /**< salida retenida mientras falta la medida */

static float s_ref_fija_x, s_ref_fija_y;/**< referencia fija respecto al origen */
static float s_circ_r, s_circ_w, s_circ_fase;

static float s_man_ix, s_man_iy;        /**< inclinación manual */
static int   s_man_servo = -1;
static float s_man_servo_deg;

/** Barrido de `rango`: servo que se mueve (−1 = ninguno) y sentido. */
static volatile int s_barrido = -1;
static float s_barrido_dir, s_barrido_deg;

/** Límites del panel en captura (comando `lim`). */
static struct { uint16_t x_min, x_max, y_min, y_max; } s_lim;

/** Ciclos sin medida tras los cuales se reinicia el filtro al volver la bola (50 ms). */
#define INVALIDAS_REINICIO 5u
/** Margen fuera del área activa que aún se acepta, en fracción del rango crudo. */
#define MARGEN_RANGO 0.08f

/* ----------------------------------------------------------------------------------- */
static void reiniciar_pid(void)
{
    pid_reiniciar(&s_pid_x);
    pid_reiniciar(&s_pid_y);
    s_ux_ret = s_uy_ret = 0.0f;
}

static void congelar_pid(void)
{
    pid_congelar(&s_pid_x);
    pid_congelar(&s_pid_y);
    s_ux_ret = s_uy_ret = 0.0f;
}

/** Recalcula seno y coseno del giro del panel. */
static void aplicar_rotacion(void)
{
    const float rot = s_e.cal.rotacion_deg * (3.14159265f / 180.0f);
    s_rot_c = cosf(rot);
    s_rot_s = sinf(rot);
}

/** Inicia la cinemática con la geometría de la calibración vigente. */
static bool aplicar_geometria(void)
{
    const cinematica_geom_t geo = {
        s_e.cal.geo_lp, s_e.cal.geo_l1, s_e.cal.geo_l2, s_e.cal.geo_lb, s_e.cal.geo_h,
        GEO_CODO_AFUERA != 0
    };
    return cinematica_iniciar(&geo, INCLINACION_MAX_DEG);
}

/** Lleva a los PID y al filtro los valores de la calibración vigente. */
static void aplicar_control(void)
{
    pid_ganancias(&s_pid_x, s_e.cal.kp, s_e.cal.ki, s_e.cal.kd);
    pid_ganancias(&s_pid_y, s_e.cal.kp, s_e.cal.ki, s_e.cal.kd);
    s_fx.alfa = s_fy.alfa = s_e.cal.alfa;
}

/**
 * @brief Inicia el núcleo con una calibración (la de la flash o la de config_control.h).
 * @return false si su geometría no tiene solución en plano
 */
bool sisyphus_iniciar(const calibracion_t *cal)
{
    s_cab = s_col = 0u;

    pid_iniciar(&s_pid_x, cal->kp, cal->ki, cal->kd, PID_TAU_D_S, CTRL_TS_S,
                INCLINACION_MAX_DEG, PID_INTEGRAL_MAX_DEG, PID_BANDA_INTEGRAL_MM);
    pid_iniciar(&s_pid_y, cal->kp, cal->ki, cal->kd, PID_TAU_D_S, CTRL_TS_S,
                INCLINACION_MAX_DEG, PID_INTEGRAL_MAX_DEG, PID_BANDA_INTEGRAL_MM);
    filtro_iniciar(&s_fx, cal->alfa, FILTRO_SALTO_MAX_MM);
    filtro_iniciar(&s_fy, cal->alfa, FILTRO_SALTO_MAX_MM);
    estados_iniciar();

    s_e = (sisyphus_estado_t){0};
    s_e.cal = *cal;
    aplicar_rotacion();

    s_xa = s_ya = 0.0f;
    s_hay_bola = false;
    s_invalidas = INVALIDAS_REINICIO;
    s_ref_fija_x = s_ref_fija_y = 0.0f;
    s_circ_r = s_circ_w = s_circ_fase = 0.0f;
    s_man_ix = s_man_iy = 0.0f;
    s_man_servo = -1;
    reiniciar_pid();
    for (unsigned i = 0; i < CINEMATICA_BRAZOS; i++) s_e.delta[i] = 0.0f;

    return aplicar_geometria();
}

/**
 * @brief Pone un comando en la cola. Lo llama solo el lazo principal.
 * @return false si la cola estaba llena (el comando se descarta y se cuenta)
 */
bool sisyphus_enviar(const sisyphus_cmd_t *cmd)
{
    const uint32_t cab = s_cab;
    if ((uint32_t)(cab - s_col) >= COLA_TAM) {
        s_e.cmd_perdidos++;
        return false;
    }
    s_cola[cab % COLA_TAM] = *cmd;
    BARRERA();            /* el comando queda escrito antes de publicar el índice */
    s_cab = cab + 1u;
    return true;
}

/** @brief true cuando el ciclo de control ya atendió todos los comandos enviados. */
bool sisyphus_cola_vacia(void)
{
    return s_col == s_cab;
}

const sisyphus_estado_t *sisyphus_estado(void)
{
    return &s_e;
}

/** @brief Servo que se está barriendo con `rango N ±` (0..2), o −1 si no hay barrido. */
int sisyphus_barrido_activo(void)
{
    return s_barrido;
}

/** Termina el barrido: fija el límite del lado barrido y deja el servo quieto en él. */
static void terminar_barrido(barrido_res_t res, float tope_deg)
{
    const int n = s_barrido;
    s_barrido = -1;
    s_e.barrido_res = res;
    s_e.barrido_servo = n;
    s_e.barrido_tope_deg = tope_deg;
    if (res != BARRIDO_OK && res != BARRIDO_RF03) {
        return;
    }
    const float margen = (res == BARRIDO_OK) ? SERVO_RANGO_MARGEN_DEG : 0.0f;
    float min = s_e.cal.rango_min_deg[n], max = s_e.cal.rango_max_deg[n];
    if (s_barrido_dir > 0.0f) max = tope_deg - margen; else min = tope_deg + margen;
    if (max - min < SERVO_RANGO_ANCHO_MIN_DEG) {
        s_e.barrido_res = BARRIDO_ANGOSTO;
        min = s_e.cal.rango_min_deg[n];
        max = s_e.cal.rango_max_deg[n];
    } else {
        s_e.cal.rango_min_deg[n] = min;
        s_e.cal.rango_max_deg[n] = max;
    }
    /* Queda en MANUAL y el servo vuelve despacio a su neutro (recortado a su rango):
       se aleja del tope y la plataforma queda plana para el siguiente barrido. */
    (void)n;
    s_man_servo = -1;
    s_man_ix = s_man_iy = 0.0f;
}

/* ----------------------------------------------------------------------------------- */
static void ejecutar_acciones(uint32_t acc)
{
    if (acc & ACC_RECALIBRAR) {
        s_e.x0 = s_xa;          /* RF-04: el origen pasa a ser la posición de la bola */
        s_e.y0 = s_ya;
        s_ref_fija_x = s_ref_fija_y = 0.0f;
        s_circ_r = 0.0f;
    }
    if (acc & ACC_ORIGEN_CENTRO) {
        s_e.x0 = s_e.y0 = 0.0f;
    }
    if (acc & ACC_CONGELAR_PID) {
        congelar_pid();
    }
    if (acc & ACC_REINICIAR_PID) {
        reiniciar_pid();
    }
}

static bool servo_valido(float i)
{
    return (int)i >= 0 && (int)i < CINEMATICA_BRAZOS;
}

static void atender(const sisyphus_cmd_t *c)
{
    switch (c->tipo) {
    case CMD_EVENTO:
        ejecutar_acciones(estados_evento((evento_t)(int)c->a, s_hay_bola));
        break;
    case CMD_GANANCIAS:
        s_e.cal.kp = c->a; s_e.cal.ki = c->b; s_e.cal.kd = c->c;
        aplicar_control();
        break;
    case CMD_REFERENCIA:
        s_ref_fija_x = c->a;
        s_ref_fija_y = c->b;
        s_circ_r = 0.0f;
        break;
    case CMD_CIRCULO:
        s_circ_r = c->a;
        s_circ_w = (c->b > 0.1f) ? (2.0f * 3.14159265f / c->b) : 0.0f;
        s_circ_fase = 0.0f;
        break;
    case CMD_INCLINACION:
        s_man_ix = c->a;
        s_man_iy = c->b;
        s_man_servo = -1;
        ejecutar_acciones(estados_evento(EV_CMD_MANUAL, s_hay_bola));
        break;
    case CMD_SERVO:
        s_man_ix = s_man_iy = 0.0f;
        s_man_servo = servo_valido(c->a) ? (int)c->a : -1;
        s_man_servo_deg = c->b;
        ejecutar_acciones(estados_evento(EV_CMD_MANUAL, s_hay_bola));
        break;
    case CMD_ORIGEN_CENTRO:
        ejecutar_acciones(ACC_ORIGEN_CENTRO);
        break;
    case CMD_LIMITES:
        if (c->a > 0.5f) {
            s_lim.x_min = s_lim.y_min = 4095u;
            s_lim.x_max = s_lim.y_max = 0u;
            s_e.lim_muestras = s_e.lim_descartes = 0u;
            s_e.lim_dz_max = 0u;
            s_e.lim_rech[0] = s_e.lim_rech[1] = s_e.lim_rech[2] = 0u;
            s_e.capturando_limites = true;
        } else if (s_e.capturando_limites) {
            s_e.capturando_limites = false;
            /* Solo se aplica si se recorrió una parte razonable del panel. */
            s_e.lim_cap[0] = s_lim.x_min; s_e.lim_cap[1] = s_lim.x_max;
            s_e.lim_cap[2] = s_lim.y_min; s_e.lim_cap[3] = s_lim.y_max;
            s_e.lim_aplicado = false;
            if (s_lim.x_max > s_lim.x_min + 1000u && s_lim.y_max > s_lim.y_min + 1000u) {
                s_e.cal.x_min = s_lim.x_min; s_e.cal.x_max = s_lim.x_max;
                s_e.cal.y_min = s_lim.y_min; s_e.cal.y_max = s_lim.y_max;
                s_e.lim_aplicado = true;
            }
        }
        break;
    case CMD_ALFA:
        if (c->a > 0.0f && c->a <= 1.0f) {
            s_e.cal.alfa = c->a;
            aplicar_control();
        }
        break;
    case CMD_NEUTRO:
        if (servo_valido(c->a) && c->b >= 0.0f && c->b <= 180.0f) {
            s_e.cal.neutro_deg[(int)c->a] = c->b;
        }
        break;
    case CMD_SIGNO: {
        const float sg = (c->b < 0.0f) ? -1.0f : 1.0f;
        for (unsigned i = 0; i < CINEMATICA_BRAZOS; i++) {
            if ((int)c->a < 0 || (int)c->a == (int)i) s_e.cal.signo[i] = sg;
        }
        break;
    }
    case CMD_EJES:
        s_e.cal.intercambiar_xy = (c->a > 0.5f) ? 1u : 0u;
        s_e.cal.invertir_x      = (c->b > 0.5f) ? 1u : 0u;
        s_e.cal.invertir_y      = (c->c > 0.5f) ? 1u : 0u;
        break;
    case CMD_ROTACION:
        s_e.cal.rotacion_deg = c->a;
        aplicar_rotacion();
        break;
    case CMD_AREA:
        if (c->a > 10.0f && c->b > 10.0f) {
            s_e.cal.ancho_mm = c->a;
            s_e.cal.alto_mm  = c->b;
        }
        break;
    case CMD_GEOMETRIA: {
        /* Se prueba la geometría nueva; si no tiene solución se vuelve a la anterior. */
        const calibracion_t ant = s_e.cal;
        s_e.cal.geo_lp = c->a; s_e.cal.geo_l1 = c->b; s_e.cal.geo_l2 = c->c;
        s_e.cal.geo_lb = c->d; s_e.cal.geo_h  = c->e;
        if (!aplicar_geometria()) {
            s_e.cal = ant;
            (void)aplicar_geometria();
            s_e.geo_rechazos++;
        }
        break;
    }
    case CMD_UMBRAL:
        if (c->a >= 1.0f && c->a <= 4095.0f) {
            s_e.cal.z_umbral = (uint16_t)c->a;
        }
        break;
    case CMD_OSC:
        if (c->a >= 20.0e6f && c->a <= 30.0e6f) {
            s_e.cal.osc_hz = c->a;
        }
        break;
    case CMD_RANGO:
        if (servo_valido(c->a) && c->b >= SERVO_ANG_RF03_MIN_DEG - 0.01f &&
            c->c <= SERVO_ANG_RF03_MAX_DEG + 0.01f && c->c - c->b >= SERVO_RANGO_ANCHO_MIN_DEG) {
            s_e.cal.rango_min_deg[(int)c->a] = c->b;
            s_e.cal.rango_max_deg[(int)c->a] = c->c;
        }
        break;
    case CMD_BARRIDO:
        if (c->b != 0.0f) {
            if (servo_valido(c->a) && servos_habilitados()) {
                const int n = (int)c->a;
                s_barrido_dir = (c->b > 0.0f) ? 1.0f : -1.0f;
                s_barrido_deg = servos_angulo((unsigned)n);
                if (s_barrido_deg < SERVO_ANG_RF03_MIN_DEG) s_barrido_deg = SERVO_ANG_RF03_MIN_DEG;
                if (s_barrido_deg > SERVO_ANG_RF03_MAX_DEG) s_barrido_deg = SERVO_ANG_RF03_MAX_DEG;
                /* MANUAL: los otros dos servos se quedan en su posición de plataforma plana. */
                s_man_ix = s_man_iy = 0.0f;
                s_man_servo = -1;
                ejecutar_acciones(estados_evento(EV_CMD_MANUAL, s_hay_bola));
                s_e.barrido_res = BARRIDO_NADA;
                s_barrido = n;
            }
        } else if (s_barrido >= 0) {
            /* El usuario avisó que el brazo tocó: el tope es donde está el servo ahora
               (servos_angulo ya incluye la rampa, por si `vel` es menor que el barrido). */
            terminar_barrido(BARRIDO_OK, servos_angulo((unsigned)s_barrido));
        }
        break;
    case CMD_FABRICA: {
        calibracion_t def;
        calibracion_por_defecto(&def);
        s_e.cal = def;
        aplicar_control();
        aplicar_rotacion();
        (void)aplicar_geometria();
        break;
    }
    default:
        break;
    }
}

static void atender_cola(void)
{
    while (s_col != s_cab) {
        BARRERA();        /* leer el comando después de ver el índice publicado */
        const sisyphus_cmd_t c = s_cola[s_col % COLA_TAM];
        BARRERA();
        s_col = s_col + 1u;
        atender(&c);
    }
}

/* ----------------------------------------------------------------------------------- */
/** Crudo -> mm en el marco del panel, con origen en el centro del área activa. */
static float crudo_a_mm(uint16_t crudo, uint16_t mn, uint16_t mx, float largo_mm)
{
    const float centro = 0.5f * ((float)mn + (float)mx);
    const float rango  = (float)mx - (float)mn;
    return ((float)crudo - centro) * largo_mm / rango;
}

static bool en_rango(uint16_t v, uint16_t mn, uint16_t mx)
{
    const float margen = MARGEN_RANGO * ((float)mx - (float)mn);
    return ((float)v >= (float)mn - margen) && ((float)v <= (float)mx + margen);
}

/**
 * @brief Valida la medida y la lleva al marco de la plataforma, sin filtrar.
 * @return true si la medida es utilizable
 */
static bool medir(const panel_muestra_t *m, float *x, float *y)
{
    const calibracion_t *cal = &s_e.cal;
    if (!m->contacto)                                   return false;
    if (m->disp_x > PANEL_DISPERSION_MAX ||
        m->disp_y > PANEL_DISPERSION_MAX)               return false;
    if (!en_rango(m->x, cal->x_min, cal->x_max) ||
        !en_rango(m->y, cal->y_min, cal->y_max))        return false;

    float xp = crudo_a_mm(m->x, cal->x_min, cal->x_max, cal->ancho_mm);
    float yp = crudo_a_mm(m->y, cal->y_min, cal->y_max, cal->alto_mm);
    if (cal->intercambiar_xy) { const float t = xp; xp = yp; yp = t; }
    if (cal->invertir_x) xp = -xp;
    if (cal->invertir_y) yp = -yp;
    *x = s_rot_c * xp - s_rot_s * yp;
    *y = s_rot_s * xp + s_rot_c * yp;
    return true;
}

static void capturar_limites(const panel_muestra_t *m)
{
    /* Para capturar no se usa el umbral de contacto (en los bordes la presión medida es
       más débil y justamente eso se quiere averiguar): basta con que haya algo de presión
       y que X e Y no estén en los rieles (sin contacto: x ≈ 4095, y ≈ 0, zb − za ≈ 4080). */
    const int32_t dz = (int32_t)m->zb - (int32_t)m->za;
    if (!s_e.capturando_limites) {
        return;
    }
    const bool p_mal = dz >= 3950, x_mal = m->x > 4050u, y_mal = m->y < 45u;
    if (p_mal || x_mal || y_mal) {
        if (!(p_mal && x_mal && y_mal)) {     /* algo cambió respecto al reposo */
            if (p_mal) s_e.lim_rech[0]++;
            if (x_mal) s_e.lim_rech[1]++;
            if (y_mal) s_e.lim_rech[2]++;
        }
        return;
    }
    if (m->disp_x > PANEL_DISPERSION_MAX || m->disp_y > PANEL_DISPERSION_MAX) {
        s_e.lim_descartes++;
        return;
    }
    s_e.lim_muestras++;
    if (dz > (int32_t)s_e.lim_dz_max) s_e.lim_dz_max = (uint16_t)dz;
    if (m->x < s_lim.x_min) s_lim.x_min = m->x;
    if (m->x > s_lim.x_max) s_lim.x_max = m->x;
    if (m->y < s_lim.y_min) s_lim.y_min = m->y;
    if (m->y > s_lim.y_max) s_lim.y_max = m->y;
}

/* ----------------------------------------------------------------------------------- */
/**
 * @brief Un período de control. Se llama exactamente una vez cada 10 ms.
 * @param m       medida del panel de este período
 * @param salida  ángulos pedidos a los servos
 */
void sisyphus_procesar(const panel_muestra_t *m, sisyphus_salida_t *salida)
{
    s_e.n++;
    s_e.crudo = *m;
    atender_cola();
    capturar_limites(m);

    /* 1. Medida -> posición filtrada. */
    float x, y;
    bool valida = medir(m, &x, &y);
    if (valida) {
        if (s_invalidas >= INVALIDAS_REINICIO) {
            /* La bola vuelve tras una ausencia: no arrastrar el filtro ni la derivada. */
            filtro_reiniciar(&s_fx);
            filtro_reiniciar(&s_fy);
            s_pid_x.primera = true;
            s_pid_y.primera = true;
        }
        const bool okx = filtro_actualizar(&s_fx, x);
        const bool oky = filtro_actualizar(&s_fy, y);
        valida = okx && oky;
        if (s_fx.reiniciado || s_fy.reiniciado) {
            /* Salto real de posición (empujón o bola recolocada sin perder contacto):
               derivar ese salto daría un golpe de inclinación. */
            s_pid_x.primera = true;
            s_pid_y.primera = true;
        }
    }
    if (valida) {
        s_xa = filtro_valor(&s_fx);
        s_ya = filtro_valor(&s_fy);
        s_invalidas = 0u;
    } else if (s_invalidas < 0xFFFFu) {
        s_invalidas++;
    }

    /* 2. Máquina de estados (RF-05). */
    ejecutar_acciones(estados_tick(valida));
    s_hay_bola = valida;

    /* 3. Referencia (fija o en círculo), respecto al origen. Para el círculo se conocen
          también su velocidad (va a la derivada del PID) y su aceleración, que se compensa
          por adelantado: para acelerar la bola en a hace falta inclinar −a/K grados. */
    float rx = s_ref_fija_x, ry = s_ref_fija_y;
    float vrx = 0.0f, vry = 0.0f, ffx = 0.0f, ffy = 0.0f;
    if (s_circ_r > 0.0f && s_circ_w > 0.0f) {
        s_circ_fase += s_circ_w * CTRL_TS_S;
        if (s_circ_fase > 2.0f * 3.14159265f) s_circ_fase -= 2.0f * 3.14159265f;
        const float c = cosf(s_circ_fase), sn = sinf(s_circ_fase);
        const float w = s_circ_w;
        rx  += s_circ_r * c;
        ry  += s_circ_r * sn;
        vrx  = -s_circ_r * w * sn;
        vry  =  s_circ_r * w * c;
        ffx  =  s_circ_r * w * w * c  / PLANTA_MM_S2_POR_GRADO;   /* −(−r·w²·cos)/K */
        ffy  =  s_circ_r * w * w * sn / PLANTA_MM_S2_POR_GRADO;
    }

    /* 4. Control. */
    float ux = 0.0f, uy = 0.0f;
    const modo_t modo = estados_modo();
    if (modo == MODO_RUN) {
        if (valida) {
            ux = pid_actualizar(&s_pid_x, s_e.x0 + rx, vrx, s_xa) + ffx;
            uy = pid_actualizar(&s_pid_y, s_e.y0 + ry, vry, s_ya) + ffy;
            s_ux_ret = ux;
            s_uy_ret = uy;
        } else {
            /* Sin medida: no se actualiza el PID; se retiene la última inclinación. */
            ux = s_ux_ret;
            uy = s_uy_ret;
        }
    } else if (modo == MODO_MANUAL) {
        ux = s_man_ix;
        uy = s_man_iy;
    }   /* INIT y PAUSE: plataforma plana (0, 0). */

    /* 5. Cinemática inversa (con límite de inclinación). */
    cinematica_limitar(&ux, &uy);
    float delta[CINEMATICA_BRAZOS];
    if (cinematica_resolver(ux, uy, delta)) {
        for (unsigned i = 0; i < CINEMATICA_BRAZOS; i++) s_e.delta[i] = delta[i];
    } else {
        s_e.sin_solucion++;   /* se mantienen los ángulos anteriores */
    }

    /* 6. Ángulo de cada servo: neutro + signo · (ángulo de brazo − ángulo en plano). */
    for (unsigned i = 0; i < CINEMATICA_BRAZOS; i++) {
        salida->servo_deg[i] = s_e.cal.neutro_deg[i] + s_e.cal.signo[i] * s_e.delta[i];
    }
    if (modo == MODO_MANUAL && s_man_servo >= 0) {
        salida->servo_deg[s_man_servo] = s_man_servo_deg;
    }

    /* 6b. Barrido de `rango`: el servo barrido avanza despacio, solo acotado por RF-03. */
    if (s_barrido >= 0 && (modo != MODO_MANUAL || !servos_habilitados())) {
        terminar_barrido(BARRIDO_CANCELADO, servos_angulo((unsigned)s_barrido));
    }
    if (s_barrido >= 0) {
        s_barrido_deg += s_barrido_dir * SERVO_BARRIDO_DEG_S * CTRL_TS_S;
        if (s_barrido_deg >= SERVO_ANG_RF03_MAX_DEG || s_barrido_deg <= SERVO_ANG_RF03_MIN_DEG) {
            s_barrido_deg = (s_barrido_dir > 0.0f) ? SERVO_ANG_RF03_MAX_DEG : SERVO_ANG_RF03_MIN_DEG;
            const int n = s_barrido;
            terminar_barrido(BARRIDO_RF03, s_barrido_deg);
            salida->servo_deg[n] = s_barrido_deg;   /* este ciclo se queda; luego vuelve al neutro */
        }
    }

    /* 6c. Rango seguro de cada servo (el barrido en curso solo se acota por RF-03). */
    bool recorte = false;
    for (unsigned i = 0; i < CINEMATICA_BRAZOS; i++) {
        if ((int)i == s_barrido) {
            salida->servo_deg[i] = s_barrido_deg;
            continue;
        }
        const float lo = s_e.cal.rango_min_deg[i], hi = s_e.cal.rango_max_deg[i];
        if (salida->servo_deg[i] < lo) { salida->servo_deg[i] = lo; recorte = true; }
        if (salida->servo_deg[i] > hi) { salida->servo_deg[i] = hi; recorte = true; }
    }
    if (recorte) {
        s_e.recortes_rango++;
    }

    /* 7. Estado para la telemetría. */
    s_e.modo   = modo;
    s_e.causa  = estados_causa();
    s_e.valida = valida;
    s_e.x  = s_xa - s_e.x0;
    s_e.y  = s_ya - s_e.y0;
    s_e.ref_x = rx;
    s_e.ref_y = ry;
    s_e.ex = s_e.x - rx;
    s_e.ey = s_e.y - ry;
    s_e.ux = ux;
    s_e.uy = uy;
    s_e.px = s_pid_x.p; s_e.ix = s_pid_x.i; s_e.dx = s_pid_x.d;
    s_e.py = s_pid_y.p; s_e.iy = s_pid_y.i; s_e.dy = s_pid_y.d;
}
