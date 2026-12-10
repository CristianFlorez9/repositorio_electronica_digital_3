/**
 * @file test_pid.c
 * @brief Pruebas del PID discreto (app/pid.c) en el computador.
 */
#include "prueba.h"
#include "pid.h"

int main(void)
{
    pid_ctrl_t c;

    /* 1. Solo P: salida = kp·e, con e = medida − referencia. */
    pid_iniciar(&c, 0.1f, 0.0f, 0.0f, 0.03f, 0.01f, 12.0f, 4.0f, 1000.0f);
    VERIFICAR(CERCA(pid_actualizar(&c, 0.0f, 0.0f, 20.0f), 2.0f, 1e-6), "P positivo");
    VERIFICAR(CERCA(pid_actualizar(&c, 0.0f, 0.0f, -30.0f), -3.0f, 1e-6), "P negativo");

    /* 2. Saturación simétrica. */
    VERIFICAR(CERCA(pid_actualizar(&c, 0.0f, 0.0f, 500.0f), 12.0f, 1e-6), "saturación +");
    VERIFICAR(CERCA(pid_actualizar(&c, 0.0f, 0.0f, -500.0f), -12.0f, 1e-6), "saturación −");

    /* 3. Integral: con error constante crece ki·Ts·e por paso. */
    pid_iniciar(&c, 0.0f, 0.5f, 0.0f, 0.03f, 0.01f, 12.0f, 4.0f, 1000.0f);
    for (int k = 0; k < 100; k++) pid_actualizar(&c, 0.0f, 0.0f, 2.0f);   /* 1 s con e = 2 */
    VERIFICAR(CERCA(c.integral, 1.0f, 1e-4), "integral = ki·e·t = 1.0 (es %f)", (double)c.integral);

    /* 4. Límite del integral (anti-windup absoluto). */
    for (int k = 0; k < 10000; k++) pid_actualizar(&c, 0.0f, 0.0f, 2.0f);
    VERIFICAR(CERCA(c.integral, 4.0f, 1e-4), "integral limitado a 4 (es %f)", (double)c.integral);

    /* 5. Integración condicional: saturado por P, el integral no crece. */
    pid_iniciar(&c, 1.0f, 0.5f, 0.0f, 0.03f, 0.01f, 12.0f, 4.0f, 1000.0f);
    for (int k = 0; k < 300; k++) pid_actualizar(&c, 0.0f, 0.0f, 50.0f);
    VERIFICAR(CERCA(c.integral, 0.0f, 1e-6), "sin windup con salida saturada (es %f)", (double)c.integral);
    /* ... y al volver el error se recupera de inmediato (sin arrastre). */
    float u = pid_actualizar(&c, 0.0f, 0.0f, -1.0f);
    VERIFICAR(u < 0.0f, "respuesta inmediata al cambiar el signo del error (u = %f)", (double)u);

    /* 6. Derivada sobre la medida: un salto de la referencia no produce golpe. */
    pid_iniciar(&c, 0.0f, 0.0f, 1.0f, 0.03f, 0.01f, 12.0f, 4.0f, 1000.0f);
    for (int k = 0; k < 10; k++) pid_actualizar(&c, 0.0f, 0.0f, 5.0f);
    u = pid_actualizar(&c, 30.0f, 0.0f, 5.0f);   /* cambia la referencia, la medida no */
    VERIFICAR(CERCA(u, 0.0f, 1e-6), "sin golpe derivativo al cambiar la referencia (u = %f)", (double)u);

    /* 7. Derivada filtrada: rampa de 100 mm/s -> D tiende a kd·100. */
    pid_iniciar(&c, 0.0f, 0.0f, 0.02f, 0.03f, 0.01f, 12.0f, 4.0f, 1000.0f);
    for (int k = 0; k < 100; k++) u = pid_actualizar(&c, 0.0f, 0.0f, (float)k * 1.0f);
    VERIFICAR(CERCA(u, 2.0f, 1e-3), "derivada en régimen = kd·v = 2.0 (es %f)", (double)u);
    /* y el filtro amortigua un escalón de medida (ruido de un solo punto). */
    pid_iniciar(&c, 0.0f, 0.0f, 0.02f, 0.03f, 0.01f, 12.0f, 4.0f, 1000.0f);
    pid_actualizar(&c, 0.0f, 0.0f, 0.0f);
    u = pid_actualizar(&c, 0.0f, 0.0f, 1.0f);        /* salto de 1 mm: derivada bruta 100 mm/s */
    VERIFICAR(u < 0.6f && u > 0.4f, "filtro: β = Ts/(τ+Ts) = 0,25 -> 0,5 (es %f)", (double)u);

    /* 8. Congelar conserva el integral; reiniciar lo borra. */
    pid_iniciar(&c, 0.0f, 1.0f, 0.0f, 0.03f, 0.01f, 12.0f, 4.0f, 1000.0f);
    for (int k = 0; k < 50; k++) pid_actualizar(&c, 0.0f, 0.0f, 2.0f);
    pid_congelar(&c);
    VERIFICAR(CERCA(c.integral, 1.0f, 1e-4) && c.primera, "congelar conserva el integral");

    /* 9. Velocidad de referencia: siguiendo exactamente una rampa, D = 0. */
    pid_iniciar(&c, 0.0f, 0.0f, 0.05f, 0.03f, 0.01f, 12.0f, 4.0f, 1000.0f);
    for (int k = 0; k < 100; k++) u = pid_actualizar(&c, (float)k, 100.0f, (float)k);
    VERIFICAR(CERCA(u, 0.0f, 1e-3), "rampa seguida: sin acción derivativa (u = %f)", (double)u);

    /* 10. Banda de integración: con |e| > banda no se integra. */
    pid_iniciar(&c, 0.0f, 1.0f, 0.0f, 0.03f, 0.01f, 12.0f, 4.0f, 15.0f);
    for (int k = 0; k < 50; k++) pid_actualizar(&c, 0.0f, 0.0f, 40.0f);
    VERIFICAR(CERCA(c.integral, 0.0f, 1e-6), "fuera de la banda no integra");
    for (int k = 0; k < 50; k++) pid_actualizar(&c, 0.0f, 0.0f, 10.0f);
    /* 50 pasos · Ts · ki · e = 50·0,01·1·10 = 5 -> limitado a i_max = 4 */
    VERIFICAR(CERCA(c.integral, 4.0f, 1e-4), "dentro de la banda integra (%f)", (double)c.integral);

    /* 11. Reinicio. */
    pid_reiniciar(&c);
    VERIFICAR(c.integral == 0.0f && c.derivada == 0.0f && c.primera, "reinicio");

    RESUMEN("test_pid");
}
