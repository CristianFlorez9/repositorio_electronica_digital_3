# Pruebas de aceptación sobre la plataforma real — 9 de diciembre de 2026

Equipo Lobos (Victor Ledezma, Holman Londoño, Cristian Florez) — Electrónica Digital 3.

## Condiciones

| Elemento | Valor |
|---|---|
| Firmware | `Sisyphus_funciona_2026-12-09.uf2` (Pico SDK 2.3.1, panel por ADC) |
| Calibración | la de `calibracion_funciona_2026-12-09.txt` (versión final, guardada en la flash) |
| Ganancias | kp 0,13 °/mm · ki 0,08 °/(mm·s) · kd 0,04 °/(mm/s) · alfa 0,5 |
| Control | 100 Hz por alarma del timer; servos MG996R por PCA9685 (I2C a 100 kHz, trama por DMA) |
| Alimentación | Pico por USB; servos a 6 V desde el DC/DC SZBK07 |
| Instrumento | telemetría `tel csv` por el USB de la Pico (una fila cada 50 ms), copiada del Monitor Serie |
| Esfera | la bola del equipo sobre el panel resistivo de 4 hilos (área activa 160 × 120 mm) |

No se usó osciloscopio: PA-01 (frecuencia en GP16) y la medición directa del ancho de pulso de
RF-03 quedan **sin medir**. El tiempo del ciclo se mide por software (`t_ctrl_us`).

## Resultados

| Prueba | Requisito | Criterio | Resultado | Veredicto |
|---|---|---|---|---|
| Bola a 40 mm vuelve al origen, eje Y | RNF-02 | asentamiento a ±5 mm < 3 s | **0,55 s** (sobrepaso 3,8 mm) | Cumple |
| Bola a 40 mm vuelve al origen, eje X | RNF-02 | asentamiento a ±5 mm < 3 s | **1,65 s** (sobrepaso 5,3 mm) | Cumple |
| Error en reposo (últimos 2 s de cada tramo) | RNF-01 | < 10 mm | medio **0,5–2,4 mm**, máximo **7,6 mm** | Cumple |
| Duración del ciclo de control | RNF-03 | < 2 ms | máximo **0,42 ms** en 2 142 ventanas, 0 desbordes | Cumple |
| Retiro de la bola | RF-05 | PAUSE a los 500 ms y plataforma plana | **500 ms** (±50 ms); servos en sus neutros (91,1 / 97,8 / 96,0°) | Cumple |
| Regreso de la bola | RF-05 | reanuda a los 300 ms | **300 ms** (±50 ms) | Cumple |
| `cal` con la bola a ~4 cm | RF-04 | el origen pasa a la posición de la bola | origen de (0,2; −14,4) a **(0,8; −53,7) mm**; la bola se mantiene ahí | Cumple |
| Pulsos de los servos | RF-03 | 1,0–2,0 ms a 50 Hz | limitado por firmware y por el rango de cada servo; sin osciloscopio | Sin medir |
| Frecuencia del lazo en GP16 | PA-01 | 100 Hz | sin osciloscopio (por software: una fila cada 50 ms = 5 ciclos) | Sin medir |

Gráficas: `fig_escalon.png`, `fig_retiro.png`, `fig_ciclo.png`. Datos: `prueba1_escalon.csv`,
`prueba3_retiro.csv`. Se generan con `python3 test/graficar_pruebas.py`.

## Observaciones (sin ocultar lo que no salió bien)

1. **Escalones hacia afuera.** Cuando la referencia se aleja 40 mm del centro (seguimiento,
   no perturbación), la bola tarda **5,6 s (X) y 4,7 s (Y)** en entrar a ±5 mm y se pasa
   **12,6 y 31,7 mm**. No es el caso de RNF-02 (bola desplazada que vuelve al origen), pero se
   registra.
2. **Pérdidas de contacto.** Con la bola rodando, entre el 30 y el 45 % de las muestras son
   inválidas: el registro crudo muestra que la bola **pierde contacto eléctrico con el panel
   por instantes** (Zb − Za ≈ 4077, igual que sin bola) y que algunas lecturas de transición
   caen cerca del centro del panel con presión intermedia. El control retiene la última
   posición válida; el filtro de saltos (35 mm en 10 ms) descarta la mayoría de las falsas.
   Con la bola quieta todas las muestras son válidas.
3. **Mejora propuesta (no aplicada para no alterar la versión entregada):** bajar
   `FILTRO_SALTO_MAX_MM` a unos 12 mm (la bola no supera ~0,5 m/s) para rechazar todas las
   lecturas de transición, y validar que lo mejora con esta misma prueba.

## Incidencias resueltas durante la puesta en marcha

| Id | Síntoma | Causa | Solución |
|---|---|---|---|
| I-01 | `err_servos` crece; el PCA9685 nunca responde | El periférico I2C se habilitaba con SDA/SCL aún en 0 (subida de ≈ 2,5 µs con este cableado) y quedaba creyendo el bus ocupado: los datos se quedaban en su FIFO sin START | `reiniciar_i2c()`: subir las líneas como GPIO, liberar el bus y luego habilitar el I2C; vigilancia que lo reinicia si las tramas se atascan; bus a 100 kHz |
| I-02 | Corto en la primera Pico (pines sobre una placa metálica) | Montaje | Cambio de Pico; ningún otro componente dañado (comprobado con `i2c` y el panel) |
| I-03 | La bola siempre se iba hacia los servos 2 y 3 | Brazo del servo 1 encajado un diente (≈ 14°) más arriba que los otros | Reacomodado; confirmado con `rango` (tope a 53,6° frente a 51,7° y 47,2°) |
| I-04 | La bola se quedaba a ≈ 15 mm del centro | Banda del integral de 15 mm: el desnivel dejaba la bola en el borde de la banda | Banda 25 mm, ki 0,08, límite del integral 6° |
| I-05 | Tras sostener la bola, se caía al soltarla | El integral acumulado (6°) no se borra con `cal` en marcha | Procedimiento: `init` + `cal` para empezar limpio |
| I-06 | Vibración con la bola en el centro | El derivativo amplificaba el ruido del panel (±1° frente a 0,1° de P e I) | kd 0,06 → 0,04 |
| I-07 | Desnivel residual de 2,3° compensado por el integral | Neutros de 95° | Neutros nivelados con la bola: el integral queda en ≈ 0,1° |
