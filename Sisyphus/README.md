# Sisyphus — firmware

Balanceador de bola sobre plataforma 3-RRS con **panel táctil resistivo de 4 hilos**
(8", 183 × 141 mm), **servos MG996R en un driver PCA9685** y **Raspberry Pi Pico (RP2040)**,
en C sobre el Pico SDK 2.3.1.
Equipo Lobos — Electrónica Digital 3, 2026-2.

La mecánica y la cinemática se basan en el *Ball-Balancing-Robot* de I-M Robotics Lab
(cámara + Raspberry Pi + PCA9685). Aquí la cámara se reemplaza por el panel resistivo y el
control corre en la Pico: el panel se lee con el ADC por DMA, el PID y la cinemática inversa
se ejecutan en una interrupción a 100 Hz y los ángulos de los servos se envían al PCA9685
por I2C con DMA. Los comandos y la telemetría van por el USB de la Pico (puerto serial).

![Simulación en lazo cerrado](test/simulacion_lazo.png)

*Simulación en el PC con el mismo código de control que corre en la Pico
(`test/test_lazo.c`): escalón de 5 cm, empujón diagonal, retiro y regreso de la bola,
círculo de 30 mm y recalibración del origen.*

---

## 1. Estructura

```
Sisyphus/
├── main.c                 arranque y lazo principal (WFI, watchdog, telemetría, comandos)
├── CMakeLists.txt         opción SISYPHUS_PANEL = ADC (por defecto) | XPT2046
├── Doxyfile               documentación:  doxygen Doxyfile
├── app/                   lógica (los módulos marcados con * no tocan el hardware)
│   ├── config_control.h * parámetros fijos y valores de calibración por defecto
│   ├── calibracion.c/.h * calibración en RAM: valores por defecto, CRC, validación
│   ├── sisyphus.c/.h    * núcleo de un período: medida -> filtro -> PID -> cinemática
│   ├── pid.c/.h         * PID discreto con derivada filtrada y anti-windup
│   ├── filtro.c/.h      * pasa-bajas y rechazo de saltos imposibles
│   ├── cinematica.c/.h  * cinemática inversa 3-RRS
│   ├── maquina_estados  * INIT / RUN / PAUSE / MANUAL
│   ├── telemetria.c/.h    líneas CSV o Serial Plotter, sin printf
│   ├── comandos.c/.h      intérprete de comandos del puerto serial
│   └── tarea_control.c/.h encadenamiento timer -> panel -> control -> servos
├── drivers/
│   ├── pines.c/.h         asignación de GPIO, pines de prueba y LED de la placa
│   ├── panel_adc.c        panel directo a la Pico: SIO + ADC + FIFO + DMA
│   ├── panel_xpt2046.c    alternativa: digitalizador XPT2046 por SPI + DMA
│   ├── servos_pca9685.c/.h servos por el PCA9685: I2C con DMA, rampa, saturación
│   ├── serial_usb.c/.h    puerto serial por el USB de la Pico (CDC)
│   ├── temporizador.c/.h  alarmas 0 y 1 del timer por registros
│   └── memoria_flash.c/.h guarda la calibración en el último sector de la flash
└── test/                  pruebas en el PC (gcc), sin la Pico
    ├── test_pid.c  test_filtro.c  test_cinematica.c  test_calibracion.c
    ├── test_lazo.c        simulación en lazo cerrado con el núcleo real
    └── graficar_lazo.py   gráfica de la simulación o de la telemetría real
```

---

## 2. Conexiones

![Esquema de conexiones](test/esquema_conexiones.png)

| Pico | Pin | Conectar a | Notas |
|---|---|---|---|
| GP26 (ADC0) | 31 | **X+** del panel | |
| GP27 (ADC1) | 32 | **Y+** del panel | |
| GP21 | 27 | **X−** del panel | |
| GP22 | 29 | **Y−** del panel | |
| GP4 (I2C0 SDA) | 6 | **SDA** del PCA9685 | |
| GP5 (I2C0 SCL) | 7 | **SCL** del PCA9685 | |
| 3V3 OUT | 36 | **VCC** del PCA9685 | lógica del módulo: **3,3 V, nunca 5 V** |
| GND | 38 | **GND** del PCA9685 y GND del DC/DC | **tierra común** |
| micro-USB | — | PC | alimenta la Pico; comandos y telemetría |
| GP16 | 21 | osciloscopio: **ciclo de control** | opcional (PA-01, RNF-03) |
| GP17 | 22 | osciloscopio: **adquisición del panel** | opcional |

| PCA9685 | Conectar a |
|---|---|
| Bornera **V+** y **GND** | salida del DC/DC (6 V) |
| Canal **0** | servo **S1** (sobre el eje +X) |
| Canal **1** | servo **S2** (a 120°, antihorario visto desde arriba) |
| Canal **2** | servo **S3** (a 240°) |
| OE | sin conectar (el módulo lo deja en bajo: salidas activas) |

En cada canal, el cable café o negro del servo va a la fila GND, el rojo a V+ y el naranja a
la fila PWM. Los puentes de dirección A0–A5 se dejan sin soldar (dirección 0x40).

**VCC del PCA9685 a 3,3 V.** El módulo trae resistencias pull-up en SDA y SCL conectadas a
su VCC. Con VCC a 5 V, esas líneas llevarían 5 V a GP4 y GP5, y las entradas de la Pico no
toleran 5 V. Con VCC a 3,3 V el bus queda a 3,3 V y los pulsos de los servos salen a 3,3 V,
que el MG996R acepta.

**Identificar los hilos del panel.** El conector plano tiene 4 pistas. Con el multímetro en
ohmios, sin tocar el panel: los dos extremos de una misma capa marcan unos cientos de ohmios
(ese par es X+/X− o Y+/Y−); entre capas distintas, circuito abierto. La capa con los
electrodos en los lados **izquierdo y derecho** es la X. Qué extremo es "+" no importa: si
un eje queda al revés se corrige con el comando `ejes` (sección 4).

**Alimentación de los MG996R.** Los servos se alimentan por la bornera V+ del PCA9685
desde el convertidor DC/DC (6 V, límite de corriente de 5 A, fusible de 5 A en la entrada),
**nunca** desde la Pico. Cada MG996R consume 0,5–0,9 A en movimiento y hasta 2,5 A
bloqueado (hoja de datos, a 6 V). Poner 470–1000 µF entre V+ y GND en la bornera del
PCA9685 (muchos módulos traen el espacio para ese condensador) (RNORM-01). Antes de conectar
los servos, medir la salida del convertidor con el multímetro. La Pico se alimenta por su
USB: su entrada VSYS admite como máximo 5,5 V.

**La bola.** Un panel resistivo necesita presión para cerrar el contacto: use una **bola de
acero** (25–40 mm). Una de ping-pong o de vidrio liviana no se detecta. El valor de
contacto se ve en `tel crudo` (columna `zb_menos_za`) y el umbral se ajusta con el
comando `umbral`.

**Variante XPT2046.** Si usan un digitalizador XPT2046 en lugar de la conexión directa:
SCK GP10, DIN GP11, DOUT GP12, CS GP13, VCC 3,3 V; el panel va al XPT2046. Compilar con
`-DSISYPHUS_PANEL=XPT2046`.

---

## 3. Compilar y cargar

**VS Code** con la extensión *Raspberry Pi Pico*: `Import Pico Project` sobre esta carpeta,
luego `Compile Project`. Se genera `build/Sisyphus.uf2`.

**Línea de órdenes:**

```bash
export PICO_SDK_PATH=~/.pico-sdk/sdk/2.3.1
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release        # añadir -DSISYPHUS_PANEL=XPT2046 si aplica
cmake --build build
```

La primera vez: mantener **BOOTSEL** al conectar el USB y arrastrar `Sisyphus.uf2` a la
unidad `RPI-RP2`. Después, con el firmware corriendo, el comando `bootsel` reinicia la Pico
en modo de carga (aparece la unidad `RPI-RP2`) sin tocar el botón; también sirve la
extensión de VS Code o `picotool load -f`. El reinicio por "1200 baudios" de Arduino está
desactivado a propósito: Arduino IDE recuerda esa velocidad por puerto y dejaba la Pico
entrando a BOOTSEL cada vez que se abría el monitor.

**Puerto serial.** Con el firmware corriendo, la Pico aparece en el PC como un puerto serial
(en Windows, "Dispositivo serie USB" en un puerto COM; en Linux, `/dev/ttyACM0`). Se abre con
PuTTY o con el Monitor Serie de Arduino IDE, con fin de línea "Nueva línea" o "Ambos NL y
CR". La velocidad no importa (es USB), y no hace falta activar DTR: el Monitor Serie de
Arduino funciona tal cual. Al abrir el terminal, la Pico saluda, dice qué
calibración cargó e informa si el PCA9685 no responde.

---

## 4. Puesta en marcha (en este orden)

### 4.0 Pruebas de hardware (antes de calibrar)

Los servos arrancan **apagados** (`#Motores OFF`): el PCA9685 no envía pulsos y los brazos
quedan sueltos. Así se puede revisar todo sin que nada se mueva.

1. **Bus I2C.** `i2c`. Primero informa el nivel de SDA y SCL en reposo (ambos deben ser 1;
   un 0 indica la línea a GND: cable corrido de pin, fila de protoboard compartida o chip
   dañado) y luego las direcciones que responden. Debe aparecer `0x40` y
   `#PCA9685 configurado y respondiendo`. Con `estado` dos veces, `err_servos` no debe
   aumentar.
2. **Servos, despacio.** `vel 10` (10°/s), sostener la plataforma y `motores on`: los tres
   van a su neutro (90°). **El primer pulso es un salto**: el servo no informa su posición,
   así que la rampa solo aplica a partir de ahí. Luego `servo 1 95`, `servo 1 85`, y lo mismo
   con 2 y 3, en pasos pequeños. `motores off` los suelta en cualquier momento.
3. **Rango seguro de cada servo** (límite de seguridad, no define el neutro). Con
   `motores on` y la plataforma sostenida: `rango 1 +` mueve el servo 1 a 5°/s hacia
   ángulos mayores. Cuando el brazo (o la varilla) **toque** algo, escribir cualquier cosa
   (p. ej. `t`) y Enter: el servo se detiene, el límite queda 4° antes de ese punto y el
   servo se retira a él. Luego `rango 1 -` para el otro lado, y lo mismo con los servos 2
   y 3. Si no toca nada, el barrido se detiene solo en el límite de RF-03 (45° o 135°,
   1,0–2,0 ms). `rango` muestra los tres rangos; `rango N MIN MAX` los fija a mano.
   Al terminar, `pausa` y `guardar`. Desde entonces todo ángulo que se envíe a un servo
   (control, `inc`, `servo`, `neutro`) se recorta a su rango; `estado` cuenta los recortes.
4. **Panel.** `tel crudo`: sin tocar, `contacto 0`; al presionar con el dedo o la bola,
   `contacto 1` y `x`, `y` cambian al moverse. `tel off` para terminar.

Toda la calibración se hace **por comandos del puerto serial, sin recompilar**. Cada comando cambia el
valor en RAM con efecto inmediato; al terminar, `guardar` lo escribe en la flash de la Pico
y desde entonces se carga solo al encender. `estado` muestra todos los valores vigentes y
`fabrica` vuelve a los de `config_control.h`. `guardar` no funciona en modo RUN (detiene el
control unos 100 ms mientras se escribe la flash): primero `pausa`.

Abrir el terminal serial en el puerto de la Pico (sección 3) y escribir `estado` para ver
la calibración vigente.

1. **Servos sin brazos.** Cargar el firmware sin los brazos puestos y enviar `motores on`:
   los tres servos van a 90°. Montar los brazos de modo que en esa posición la plataforma quede lo
   más horizontal posible (el estriado avanza a saltos; el resto se ajusta en el paso 2).
2. **Nivelación fina.** Enviar `inc 0 0` (modo MANUAL, plataforma "plana"). Luego
   `neutro 1 92`, `neutro 2 88`, `neutro 3 90`… hasta que un nivel de burbuja (o el
   inclinómetro del celular) sobre el panel marque 0° en ambas direcciones. Cada `neutro`
   mueve el servo al instante.
3. **Sentido de los servos.** `inc 5 0`: el lado del servo S1 (eje +X) debe **subir**. Si
   baja, `signo +1` (los tres) y repetir. Si solo un servo va al revés: `signo 2 -1`.
   Luego `inc 0 5` debe subir el lado entre S1 y S2 (+Y).
4. **Escala.** Con `inc 5 0` el inclinómetro debe marcar unos 5°; repetir con `inc 0 5`.
   Si marca bastante menos o más, revisar el oscilador (paso 5) y la geometría (paso 6).
5. **Oscilador del PCA9685 (opcional, con osciloscopio).** Su oscilador interno no es
   exacto, así que los pulsos pueden salir un poco más largos o más cortos. `servo 1 90`
   pide 1,500 ms en el canal 0: medir el ancho real en la fila PWM del canal 0. Si mide
   `t` ms, el valor nuevo es osc_actual × 1,5 / t, donde osc_actual es el que muestra
   `estado` (`osc_khz`, en kHz). Por ejemplo, con 25000 kHz y 1,440 ms medidos:
   `osc 26041667`. Sin osciloscopio se puede omitir: el neutro del paso 2 compensa casi
   todo el error.
6. **Geometría.** Medir con regla, en mm, y enviar `geo LP L1 L2 LB H`: radio de la
   plataforma a las rótulas, largo de la varilla, largo del brazo del servo (eje a rótula
   del codo), radio de la base a los ejes de los servos y altura del centro de la
   plataforma. Responde la inclinación máxima alcanzable; si la geometría es imposible, la
   rechaza y conserva la anterior.
7. **Panel: contacto.** `pausa`, `tel crudo` y apoyar la bola. Sin bola `zb_menos_za ≈ 4095`
   y `contacto = 0`; con la bola debe bajar claramente y dar `contacto = 1`. Si no se
   detecta, `umbral` con un valor entre ambas lecturas (p. ej. `umbral 3600`).
8. **Panel: límites.** `lim`, recorrer con la bola (o un lápiz) **todo el borde** del área
   activa y `lim fin`. Medir con regla el área activa y enviar `area ANCHO ALTO`.
9. **Panel: ejes.** `tel csv` y poner la bola hacia el servo S1: `x_mm` debe ser
   **positivo** y `y_mm` ≈ 0. Hacia +Y (entre S1 y S2): `y_mm` positivo. Corregir con
   `ejes INTERCAMBIAR INVERTIR_X INVERTIR_Y` (p. ej. `ejes 0 1 0` invierte X) y, si el
   panel quedó girado, `rot GRADOS`.
10. **Guardar.** `tel off`, `pausa`, `guardar`. Desconectar y volver a conectar: al abrir el
    terminal debe decir `#Calibracion cargada de la flash`, y `estado` debe mostrar los
    valores.
11. **Primer balanceo.** Bola en el centro y `cal`. Sintonizar en vivo (sección 7) con
    `tel plot` y, con la plataforma en pausa, `guardar` de nuevo.

> Si en el paso 11 la bola **se acelera hacia el borde** en vez de volver, hay un signo
> invertido: revisar los pasos 3 y 9 antes de tocar las ganancias.

Cuando la calibración esté lista, conviene copiar los valores de `estado` también en
`config_control.h`: así quedan en el repositorio y se recuperan con `fabrica` aunque se
cambie de Pico.

---

## 5. Operación

Todo se maneja con comandos del puerto serial.

| Modo | Plataforma | LED de la Pico | Se entra con | Se sale con |
|---|---|---|---|---|
| INIT | plana | 1 destello por segundo | arranque, `init` | `cal` o `run` |
| RUN | PID activo | encendido | `cal`, `run`, o la bola vuelve 300 ms | `pausa`, o sin bola 500 ms |
| PAUSE | plana, integral congelado | parpadeo rápido | `pausa`, o sin bola 500 ms | `run`, o la bola vuelve (si fue por falta de bola) |
| MANUAL | inclinación o servo fijados por comando | 2 destellos por segundo | `inc`, `servo` | `pausa`, `run` |

- **`cal`**: el origen pasa a ser la posición actual de la bola (RF-04). En INIT además
  arranca el control. Sin bola en INIT, el origen es el centro del panel y el sistema
  espera la bola.
- **Retiro de la bola**: a los 500 ms la plataforma vuelve a plano (RF-05); al devolverla y
  dejarla 300 ms, el control se reanuda solo. Una pausa pedida con `pausa` no se reanuda
  sola: hace falta `run`.
- **Watchdog de 100 ms**: si la cadena de interrupciones se detiene, la Pico se reinicia y lo
  informa al abrir el terminal (`#AVISO: reinicio causado por el watchdog`). Mientras tanto
  el PCA9685 mantiene los últimos pulsos, y al arrancar los servos vuelven al neutro.

---

## 6. Comandos del puerto serial

| Comando | Efecto |
|---|---|
| `ayuda` / `?` | lista de comandos |
| `estado` | toda la calibración vigente, modo, origen, inclinación máxima y contadores |
| `run` / `pausa` / `init` | cambiar de modo |
| `cal` | origen = posición de la bola; en INIT, además arranca |
| `centro` | origen = centro del panel |
| `kp V` · `ki V` · `kd V` · `pid KP KI KD` | ganancias (ambos ejes), en caliente |
| `alfa V` | filtro de posición (1 = sin filtro) |
| `ref X Y` | referencia en mm respecto al origen |
| `circulo R T` | seguir un círculo de R mm en T s (`circulo 0` para) |
| `inc TX TY` | MANUAL: inclinación fija en grados |
| `servo N G` | MANUAL: servo N (1–3) al ángulo absoluto G |
| `tel csv` · `plot` · `pid` · `crudo` · `off` | telemetría cada 50 ms; arranca en `off` |
| `neutro N G` | ángulo del servo N (1–3) con la plataforma plana |
| `signo ±1` · `signo N ±1` | sentido de montaje de los tres servos o de uno |
| `osc HZ` | oscilador real del PCA9685 (nominal 25000000) |
| `lim` / `lim fin` | capturar los límites crudos del panel |
| `umbral N` | umbral de contacto del panel |
| `ejes I X Y` | intercambiar ejes, invertir X, invertir Y (0 o 1) |
| `rot G` | giro fino del panel (−45 a 45°) |
| `area ANCHO ALTO` | área activa del panel (mm) |
| `geo LP L1 L2 LB H` | geometría de la plataforma (mm) |
| `motores on` · `motores off` | activar los servos (van al neutro) o soltarlos; arranca en `off` |
| `vel V` | velocidad máxima de los servos en °/s (1–600; vuelve a 300 al reiniciar) |
| `rango` · `rango N +` · `rango N -` · `rango N MIN MAX` | ver, medir por barrido (5°/s hasta que se avisa el tope) o fijar el rango seguro de cada servo |
| `i2c` | nivel de SDA/SCL en reposo y direcciones que responden en el bus |
| `bootsel` | reiniciar en modo de carga (unidad `RPI-RP2`) sin pulsar el botón |
| `guardar` | escribir la calibración en la flash (no en RUN) |
| `fabrica` | volver a los valores de `config_control.h` (luego `guardar` para fijarlos) |

Las respuestas empiezan con `#` para poder filtrarlas del CSV. Los comandos de calibración
responden `(sin guardar)` para recordar que falta `guardar`.

La telemetría arranca apagada porque el mismo puerto lleva los comandos y una línea cada
50 ms taparía lo que se escribe. Para registrar una prueba: `tel csv`, guardar la salida del
terminal en un archivo (en PuTTY: Session > Logging) y al terminar `tel off`.

**Telemetría `csv`** (RF-06): `t_ms, modo, causa, valida, x_mm, y_mm, ref_x, ref_y, ex, ey,
ux_deg, uy_deg, s1_deg, s2_deg, s3_deg, t_ctrl_us, t_panel_us, desbordes`.
`t_ctrl_us` es el máximo del ciclo de control en la ventana de 50 ms (RNF-03).
Con `tel plot` la salida sirve directo en el *Serial Plotter* de Arduino IDE 2.
Un registro guardado se grafica con `python3 test/graficar_lazo.py registro.csv fig.png --real`.

---

## 7. Sintonía

Las ganancias iniciales salen de la simulación (`test/test_lazo.c`) con un modelo de bola
maciza (a = 5/7·g·sen θ ≈ 122 mm/s² por grado), servos con 40 ms de retardo y 0,5° de
desnivel. Con ellas el escalón de 5 cm se asienta a ±5 mm en 0,9 s y el error estacionario
es de 0,6 mm **en simulación**. En la plataforma real:

1. `ki 0` y `kd 0`; subir `kp` hasta que la bola oscile alrededor del centro.
2. Subir `kd` hasta que la oscilación se amortigüe. Si los servos "zumban", bajar `kd` o
   subir `PID_TAU_D_S`.
3. Subir `ki` poco a poco hasta que el error estacionario desaparezca.
4. `tel pid` muestra los aportes P, I y D por separado.

Unidades: Kp en °/mm, Ki en °/(mm·s), Kd en °/(mm/s).

---

## 8. Arquitectura en tiempo real

```
t = 0 ms     TIMER_IRQ_0 ─┬─ reprograma la alarma (objetivo += 10 000 µs, sin deriva)
                          └─ panel: fase X (SIO), ALARM1 en +100 µs        GP17 ↑
+0,10 ms     TIMER_IRQ_1 ─── ADC continuo; DMA lleva 16 muestras de la FIFO
+0,13 ms     DMA_IRQ_0   ─── promedio X; fase Y (SIO), ALARM1 en +100 µs
+0,26 ms     DMA_IRQ_0   ─── promedio Y; fase Z (SIO), ALARM1 en +100 µs
+0,40 ms     DMA_IRQ_0   ─── Za, Zb (round-robin); pines en alta Z;        GP17 ↓
                             irq_set_pending(IRQ de usuario)
             IRQ usuario ─── filtro, máquina de estados, PID, cinemática,  GP16 ↑↓
                             trama I2C de 13 bytes al PCA9685 por DMA
+≈1,7 ms     bus I2C     ─── la trama termina de salir (100 kHz); el PCA9685 aplica los
                             tres pulsos a la vez al recibir el STOP
main         WFI ─── watchdog, comandos del USB, telemetría cada 5 ciclos, LED
```

| Tema del curso | Dónde se usa |
|---|---|
| Interrupciones, NVIC y prioridades | niveles asignados para que el USB nunca retrase el control (`tarea_control.h`); ISR de hardware en RAM con `__not_in_flash_func` |
| IRQ por software (26–31) | el ciclo de control corre en una IRQ de usuario disparada desde la DMA |
| Polling + interrupciones | el lazo principal duerme con WFI y consulta el puerto serial; el control corre en interrupciones |
| Timer y alarmas | ALARM0 periódica en tiempo absoluto, ALARM1 de asentamiento; conteo de desbordes |
| ADC | 500 kS/s, FIFO con DREQ, round-robin para la presión, descarte de muestras iniciales |
| DMA | ADC→memoria, memoria→I2C (trama al PCA9685) y, en la variante XPT2046, SPI TX/RX arrancados con `MULTI_CHAN_TRIGGER` |
| I2C | PCA9685 a 100 kHz (a 400 kHz no respondía con el cableado de protoboard): configuración al arrancar y en operación una trama por DMA en `IC_DATA_CMD` con STOP en el último byte; detección de NACK con `TX_ABRT` |
| PWM | lo genera el PCA9685 (12 bits, ≈ 4,9 µs por paso a 50 Hz), con corrección de su oscilador (`osc`) |
| SIO | conmutación del panel con `GPIO_OE_SET/CLR` y `GPIO_OUT_SET/CLR` (un ciclo, atómico) |
| USB | clase CDC (puerto serial) con la pila del SDK; su tarea de fondo tiene menos prioridad que el control |
| Watchdog | 100 ms, alimentado solo si el ciclo de control avanza |
| Concurrencia | cola sin bloqueo productor/consumidor con barreras; copia del estado con IRQ deshabilitadas |

---

## 9. Verificación

**Pruebas en el PC** (sin la Pico):

```bash
cmake -S test -B build-test && cmake --build build-test
ctest --test-dir build-test --output-on-failure
./build-test/test_lazo csv && python3 test/graficar_lazo.py lazo.csv simulacion_lazo.png
```

| Prueba | Qué comprueba | Resultado |
|---|---|---|
| `test_pid` | P, saturación, integral, banda, anti-windup, derivada sin golpe, filtro de D, congelar | 16/16 |
| `test_filtro` | convergencia, rechazo de saltos, salto persistente, reducción de ruido (0,577 teórico) | 9/9 |
| `test_cinematica` | cierre geométrico en 373 inclinaciones (< 1e-5 mm), pendiente del plano, sentido, igualdad con el Python original | 386/386 |
| `test_lazo` | RNF-01, RNF-02, RF-04 (`cal`), RF-05, reanudación, círculo, `pausa` y `run` | 18/18 |
| `test_calibracion` | registro de la flash (borrada, CRC alterado, otra versión, valores absurdos) y efecto real de `neutro`, `signo`, `osc`, `ejes`, `rot`, `umbral`, `area`, `geo`, `lim`, `fabrica` | 30/30 |

Resultados de `test_lazo`: escalón de 50 mm asentado a ±5 mm en **0,86 s**; error en
régimen **0,55 mm**; PAUSE a los **500 ms** de retirar la bola y plataforma plana a los
550 ms; reanudación a los **300 ms**; círculo de 30 mm con error RMS de **1,6 mm**.
Con servos el doble de lentos y el doble de ruido sigue cumpliendo (asentamiento ≈ 0,7 s).

**Firmware:** compila sin advertencias con `-Wall -Wextra -Wconversion -Wdouble-promotion`
en ambas variantes; todas las ISR de hardware quedan en RAM (dirección `0x2000…`). La única
escritura I2C con espera está en `servos_iniciar` (al arrancar); en cada ciclo el control
solo entrega la trama a la DMA.

**En la plataforma (pruebas de aceptación del informe):**

| PA | Medición |
|---|---|
| PA-01 | GP16 en el osciloscopio: 100,0 Hz y ancho en alto < 2 ms. GP17 muestra la adquisición del panel justo antes |
| RF-03 | filas PWM de los canales 0–2 del PCA9685: período de 20 ms, ancho entre 1,0 y 2,0 ms (saturado por `SERVO_PULSO_MIN/MAX_US`) |
| RNF-01/02 | `tel csv` guardado en archivo y graficado con `graficar_lazo.py --real` |
| RF-05 | retirar la bola con `tel csv`: el modo pasa a 2 a los 500 ms |
| RF-04 | `cal` con la bola fuera del centro: el origen cambia (`estado`) |

---

## 10. Estado en el montaje real (9 de diciembre de 2026)

El sistema **balancea la bola en la plataforma real**. Las pruebas de aceptación, con datos,
gráficas, veredictos e incidencias, están en [`pruebas/RESULTADOS.md`](pruebas/RESULTADOS.md):
cumplen RNF-01, RNF-02, RNF-03, RF-04 y RF-05; PA-01 y la medición directa de RF-03 quedan
sin medir por falta de osciloscopio.

Calibración final (guardada en la flash; respaldo en `calibracion_funciona_2026-12-09.txt`):
neutros 91,1 / 97,8 / 96,0°, rango 57,6 / 55,7 / 51,2° a 135°, panel x 339–3734 e
y 577–3625, umbral 3850, `ejes 1 1 1`, área 160 × 120 mm, kp 0,13, ki 0,08, kd 0,04.

Lecciones del montaje que cambian el procedimiento de la sección 4:

- **Brazos:** con los tres servos en el mismo ángulo, los tres brazos deben quedar al mismo
  ángulo. Si un `rango` toca mucho antes que los otros (≈ 14° = un diente), ese brazo está
  corrido un diente.
- **Neutros con la bola, no con nivel:** balancear con `cal`, leer el integral (`tel pid`),
  poner la plataforma en esa inclinación con `inc IX IY`, leer los ángulos con `estado` y
  usarlos como `neutro`. Así el integral queda cerca de 0.
- **Empezar limpio:** `init` y luego `cal`. Un `cal` con el control en marcha mueve el origen
  pero conserva el integral acumulado.
- **Bordes del panel:** capturarlos con la bola (`lim`, recorrer el borde, `lim fin`); con el
  dedo la presión casi nunca alcanza.
- **I2C:** si `i2c` informa SCL o SDA en 0, algo retiene la línea; si las dos están en 1 con
  pull-up externa y aun así no responde, ver la incidencia I-01.

Pendiente: actualizar el informe (RF-01 cámara → panel por ADC; RF-04 pulsador → comando
`cal`; RF-06 USB-UART → USB de la Pico) y, como mejora, el filtro de saltos de la observación 3
de `pruebas/RESULTADOS.md`.
