/**
 * @file config_control.h
 * @brief Parámetros de control, seguridad, geometría y calibración, reunidos en un solo archivo.
 *
 * Todo lo que se ajusta en el laboratorio está aquí: frecuencia de muestreo, ganancias PID,
 * límites de inclinación, tiempos de seguridad, geometría de la plataforma 3-RRS y
 * calibración del panel resistivo y de los servos.
 *
 * Unidades: posiciones en mm, ángulos en grados, tiempos en ms o µs según el sufijo.
 *
 * Este archivo no incluye nada del SDK: lo usan también las pruebas en el computador.
 */
#ifndef CONFIG_CONTROL_H
#define CONFIG_CONTROL_H

/* ===================================================================================== */
/** @name Muestreo (RF-01, RF-02) */
/** @{ */
#define CTRL_FRECUENCIA_HZ        100u                              /**< Frecuencia del lazo */
#define CTRL_PERIODO_US           (1000000u / CTRL_FRECUENCIA_HZ)   /**< 10 000 µs */
#define CTRL_TS_S                 (1.0f / (float)CTRL_FRECUENCIA_HZ)/**< Ts = 0,01 s */
/** @} */

/* ===================================================================================== */
/** @name Ganancias iniciales del PID (iguales en X e Y)
 *
 * Salida del PID = inclinación de la plataforma en grados; entrada = error en mm.
 * Obtenidas con la simulación de test/test_lazo.c (modelo de bola maciza rodando,
 * a = 5/7·g·sen θ ≈ 122 mm/s² por grado). Se reajustan en vivo por el puerto serial (kp, ki, kd).
 */
/** @{ */
#define PID_KP                    0.130f   /**< grados por mm */
#define PID_KI                    0.080f   /**< grados por (mm·s); con 0,04 el desnivel real de la plataforma tardaba en compensarse */
#define PID_KD                    0.060f   /**< grados por (mm/s) */
#define PID_TAU_D_S               0.030f   /**< constante del filtro de la derivada (s) */
#define PID_INTEGRAL_MAX_DEG      6.0f     /**< límite del aporte integral (anti-windup); cubre el desnivel de la plataforma */
#define PID_BANDA_INTEGRAL_MM     25.0f    /**< solo se integra con |error| < 25 mm (con 15 mm, un desnivel de 2° dejaba la bola fija a ≈ 15 mm y el integral nunca actuaba) */
/** @} */

/** Ganancia de la planta: aceleración de la bola por grado de inclinación,
    (5/7)·g·π/180 para una esfera maciza que rueda sin deslizar. La usa el prealimentado
    del seguimiento de trayectorias. */
#define PLANTA_MM_S2_POR_GRADO    122.3f

/* ===================================================================================== */
/** @name Límites de la plataforma */
/** @{ */
#define INCLINACION_MAX_DEG       12.0f    /**< inclinación máxima pedida (módulo del vector) */
#define SERVO_VEL_MAX_DEG_S       300.0f   /**< rampa por debajo de la velocidad del MG996R */
/** @} */

/* ===================================================================================== */
/** @name Seguridad y modos (RF-04, RF-05) */
/** @{ */
#define TIEMPO_SIN_BOLA_MS        500u     /**< sin contacto más de esto -> plataforma plana */
#define TIEMPO_BOLA_ESTABLE_MS    300u     /**< contacto continuo para reanudar solo */
/** @} */

/* ===================================================================================== */
/** @name Puerto serial (USB de la Pico) y telemetría (RF-06) */
/** @{ */
#define TELEMETRIA_PERIODO_MS     50u      /**< una línea cada 50 ms (si está activa) */
#define WATCHDOG_MS               100u     /**< se reinicia si el control se detiene */
/** @} */

/* ===================================================================================== */
/** @name Filtro de posición */
/** @{ */
#define FILTRO_ALFA               0.5f     /**< pasa-bajas de primer orden: y += α·(x − y) */
#define FILTRO_SALTO_MAX_MM       35.0f    /**< salto mayor en 10 ms = lectura falsa (3,5 m/s) */
/** @} */

/* ===================================================================================== */
/** @name Panel resistivo de 4 hilos (183 × 141 mm, 8")
 *
 * Valores crudos del ADC (0..4095) en los bordes del área activa. Se miden con el
 * comando `lim` (ver README) y se copian aquí.
 */
/** @{ */
#define PANEL_X_CRUDO_MIN         350      /**< lectura cruda en el borde X− del área activa */
#define PANEL_X_CRUDO_MAX         3750     /**< lectura cruda en el borde X+ */
#define PANEL_Y_CRUDO_MIN         450      /**< lectura cruda en el borde Y− */
#define PANEL_Y_CRUDO_MAX         3650     /**< lectura cruda en el borde Y+ */
#define PANEL_ANCHO_MM            162.0f   /**< ancho del área activa (eje X del panel) */
#define PANEL_ALTO_MM             122.0f   /**< alto del área activa (eje Y del panel) */

/** 1 si los ejes X e Y del panel están intercambiados respecto a los de la plataforma. */
#define PANEL_INTERCAMBIAR_XY     0
/** 1 para invertir el eje X (después del intercambio). */
#define PANEL_INVERTIR_X          0
/** 1 para invertir el eje Y (después del intercambio). */
#define PANEL_INVERTIR_Y          0
/** Giro fino del panel respecto a la plataforma, en grados (antihorario visto desde arriba). */
#define PANEL_ROTACION_DEG        0.0f

/**
 * Umbral de contacto. Panel directo al ADC: hay contacto si Zb − Za < umbral (sin contacto
 * vale ≈ 4095). Con XPT2046: hay contacto si Z1 > umbral (sin contacto Z1 ≈ 0).
 */
#ifdef SISYPHUS_PANEL_XPT2046
#define PANEL_Z_UMBRAL            100
#else
#define PANEL_Z_UMBRAL            3300
#endif
/** Dispersión máxima (máx − mín) de una ráfaga de muestras para aceptarla. */
#define PANEL_DISPERSION_MAX      120
/** @} */

/* ===================================================================================== */
/** @name Geometría 3-RRS (mm), tomada del proyecto de referencia (I-M Robotics Lab)
 *
 * Medir en el montaje propio y corregir. Brazo i a ángulo 120°·i alrededor de Z:
 * S1 sobre el eje +X, S2 a 120°, S3 a 240° (antihorario visto desde arriba).
 */
/** @{ */
#define GEO_RADIO_PLATAFORMA_MM   71.25f   /**< lp: centro de la plataforma a cada rótula */
#define GEO_BRAZO_SUPERIOR_MM     62.0f    /**< l1: varilla rótula–codo */
#define GEO_BRAZO_INFERIOR_MM     45.0f    /**< l2: brazo del servo (eje–codo) */
#define GEO_RADIO_BASE_MM         40.0f    /**< lb: centro de la base a cada eje de servo */
#define GEO_ALTURA_MM             82.6f    /**< h: altura del centro de la plataforma */
#define GEO_CODO_AFUERA           1        /**< 1: codo hacia afuera (como el original) */
/** @} */

/* ===================================================================================== */
/** @name Servos MG996R
 *
 * MG996R: 0,17 s/60° a 4,8 V y 0,14 s/60° a 6 V sin carga (≈ 350–430 °/s); banda muerta
 * de 5 µs (≈ 0,45° de servo); hasta 2,5 A por servo bloqueado a 6 V.
 */
/** @{ */
#define SERVO_FRECUENCIA_HZ       50u      /**< RF-03: 50 Hz nominal, período de 20 ms */
#define SERVO_PULSO_0_US          500.0f   /**< ancho de pulso para 0° */
#define SERVO_PULSO_180_US        2500.0f  /**< ancho de pulso para 180° */
#define SERVO_PULSO_MIN_US        1000u    /**< RF-03: nunca menos de 1,0 ms */
#define SERVO_PULSO_MAX_US        2000u    /**< RF-03: nunca más de 2,0 ms */

/** Ángulos de servo equivalentes a los límites de RF-03 (45° y 135° con 500–2500 µs). */
#define SERVO_ANG_RF03_MIN_DEG    (((float)SERVO_PULSO_MIN_US - SERVO_PULSO_0_US) * 180.0f / \
                                   (SERVO_PULSO_180_US - SERVO_PULSO_0_US))
#define SERVO_ANG_RF03_MAX_DEG    (((float)SERVO_PULSO_MAX_US - SERVO_PULSO_0_US) * 180.0f / \
                                   (SERVO_PULSO_180_US - SERVO_PULSO_0_US))

/**
 * Rango seguro de cada servo (comando `rango`): ángulos entre los que el brazo no choca.
 * Por defecto es el de RF-03; `rango N +` / `rango N -` lo mide barriendo el servo despacio
 * hasta que el usuario avisa que el brazo tocó. Todo ángulo enviado a un servo (control,
 * `inc`, `servo`) se recorta a este rango.
 */
#define SERVO_BARRIDO_DEG_S       5.0f     /**< velocidad del barrido de `rango` */
#define SERVO_RANGO_MARGEN_DEG    4.0f     /**< el límite queda este margen antes del tope */
#define SERVO_RANGO_ANCHO_MIN_DEG 10.0f    /**< rango mínimo aceptado (max − min) */

/** Ángulo del servo (0..180°) con el que la plataforma queda plana. Se calibra con `neutro`. */
#define SERVO_NEUTRO_DEG          { 90.0f, 90.0f, 90.0f }   /**< comando `neutro` */
/**
 * Sentido de giro: ángulo_servo = neutro + signo·(ángulo_brazo − ángulo_brazo_plano).
 * −1 corresponde al montaje del proyecto original (servo y brazo hacia afuera).
 */
#define SERVO_SIGNO               { -1.0f, -1.0f, -1.0f }
/** @} */

/* ===================================================================================== */
/** @name Driver de servos PCA9685 (I2C)
 *
 * Los servos S1, S2 y S3 van en canales consecutivos del PCA9685, a partir de
 * PCA9685_CANAL_S1 (por defecto 0, 1 y 2): así una sola escritura I2C con
 * autoincremento actualiza los tres.
 */
/** @{ */
#define PCA9685_DIRECCION         0x40u    /**< dirección I2C (A0..A5 sin puentear) */
#define PCA9685_CANAL_S1          0u       /**< canal de S1; S2 y S3 van en los 2 siguientes */
/** I2C en modo estándar: con cables de protoboard y las pull-ups de 10 kΩ del módulo, los
    flancos son demasiado lentos para 400 kHz (comprobado en el montaje). La trama de 13
    bytes tarda ≈ 1,2 ms, muy por debajo de los 10 ms del período. */
#define PCA9685_I2C_HZ            100000u
/**
 * Frecuencia real del oscilador interno del PCA9685. La nominal es 25 MHz, pero varía de
 * un módulo a otro (en muchos clones está entre 25 y 27 MHz). Ajusta la duración de los
 * pulsos; se calibra con el comando `osc` midiendo un pulso con el osciloscopio.
 */
#define PCA9685_OSC_HZ            25000000.0f
/** @} */

#endif /* CONFIG_CONTROL_H */
