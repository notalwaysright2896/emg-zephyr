# Bitácora técnica — port del firmware EMG + IMU a Zephyr

Registro de cambios, mediciones y decisiones del port del firmware de la tesis
(Arduino Nano 33 BLE Sense / Mbed OS) a **Zephyr sobre nRF52840 DK**
(NCS 3.4.0, Zephyr 4.4.0).

Cada entrada dice qué se cambió, por qué y qué se midió. Las entradas nuevas van
al final, y cada commit que cambia el comportamiento del firmware agrega una.

---

## Estado actual

| Área | Estado |
|---|---|
| Pipeline DSP (72 features, Random Forest) | Validado contra Python: peor diferencia relativa 0.98 % / 1.08 % / 3.44 % en 3 vectores |
| Muestreo | 2000 muestras en 1000 ms, HFXO + TIMER2 a 1 MHz |
| Arquitectura de threads | T1 (P5), IMU (P6), T2 (P7), telemetría (P8), captura (P9) |
| Pérdidas / ventanas descartadas | 0 / 0, también con BLE conectado |
| ADC | SAADC en vivo, ratiométrico; **escala sin verificar** |
| IMU | LSM9DS1 por SPI a 4 MHz, ±4 g y ±2000 dps, thread propio a ~105 Hz |
| BLE | Servicio GATT propio, telemetría a 1 Hz |

---

## Pasos 1 a 4 — Entorno y validación del pipeline

Entorno, RTT, compilación y validación del DSP contra Python con vectores de
prueba (`src/test_vectors.h`, generados por `src/validacion_modelos_fw_sw.py`).
Al arrancar, el firmware procesa los tres vectores y registra la diferencia
con las features de Python.

## Pasos 5.1 y 5.2 — El tick del kernel no divide 500 µs

`k_timer` a 500 µs entregó **2000 muestras en 1037 ms**. En nRF52 el tick lo
genera el RTC1 a 32768 Hz (30.5176 µs). 500 µs son 16.384 ticks; Zephyr redondea
hacia arriba, a 17 ticks (518.8 µs, 1927.5 Hz). Con 32768 = 2¹⁵ y
2000 = 2⁴ × 5³ la división nunca es exacta: solo las frecuencias de la forma
32768/N lo son.

Aprendizajes:
- `K_THREAD_DEFINE` crea el thread en compilación, con stack estático.
- En Zephyr un número de prioridad menor es más urgente (al revés que en Mbed).
- Un semáforo con límite 1 es binario: un `give` extra se descarta, no se acumula.

## Paso 5.3 — TIMER de hardware y seis cambios de API

Se pasó a TIMER2 con reloj de 1 MHz (500 µs = 500 cuentas), usando `nrfx` directo,
porque la counter API no expone el evento COMPARE que hará falta para PPI.

NCS 3.4 con nrfx 3.x no coincide con los ejemplos publicados:

| Lo que dicen los ejemplos | Lo que hay en NCS 3.4 |
|---|---|
| `CONFIG_NRFX_TIMER2=y` | Solo `CONFIG_NRFX_TIMER`; la instancia se habilita en devicetree |
| `NRFX_SUCCESS` | `int` con convención errno |
| `nrfx_timer_2_irq_handler` | Un handler genérico, `nrfx_timer_irq_handler(instancia)` |
| Instancia `const` | Escribible: el bloque de control vive en la struct |
| `IRQ_CONNECT(..., handler, NULL, 0)` | La instancia va como parámetro del ISR |
| `NRFX_TIMER_INSTANCE(2)` | `NRFX_TIMER_INSTANCE(NRF_TIMER_INST_GET(2))` |

El último causó un MPU fault: el macro hace un cast directo, y `2` acabó como
puntero a registros en la dirección 0x00000002. Se localizó por bisección, con un
`LOG_INF` y una letra distinta después de cada llamada.

## El oscilador — 986 ms no era un error de código

Con TIMER2 se midieron **986 ms**: el HFCLK arranca en el oscilador RC interno
(±1.5 %). Se pide el cristal con `clock_control_on()` al principio de `main`.
El error salió a la luz porque `k_uptime_get()` viene del RTC, que cuelga de otro
cristal: dos dominios de reloj independientes.

| Configuración | Resultado | Causa |
|---|---|---|
| `k_timer` sobre RTC | 1037 ms | Cuantización del tick |
| TIMER sobre HFINT | 986 ms | Exactitud del RC interno |
| TIMER sobre HFXO | 1000 ms | — |

Los datos de entrenamiento no pueden decir la frecuencia absoluta del Arduino,
porque `micros()` y el `Ticker` comparten oscilador. Decisión: apuntar a
2000 Hz exactos.

## Paso 5.4 — Un solo thread perdía el 7.1 % de las muestras

Con todo el pipeline en un thread se perdían 22 muestras seguidas cada 144 ms
(clasificar cuesta ~11.3 ms). Se separó en dos:

- **T1** (P5) filtra y empuja al ring buffer.
- **T2** (P7) extrae features y clasifica.

El traspaso usa dos semáforos (`win_free`, `win_ready`) y un único token. T1
nunca se bloquea: si T2 sigue ocupado, la ventana se cuenta como descartada.

| | Antes | Después |
|---|---|---|
| Pérdidas | 22 por ventana | 0 |
| Intervalo de despacho | 155 ms | 144.01 ms |
| 2000 muestras | 1077 ms | 1000 ms |

`CONFIG_FPU_SHARING=y` es obligatorio con dos threads usando la FPU.

## Paso 6 — ADC

SAADC con nrfx en modo bloqueante, 3 canales (AIN0/1/2), ganancia 1/4 y
referencia VDD/4: ratiométrico, con fondo de escala igual a VDD. El default del
macro da 0.6 V de fondo de escala, así que hay que sobrescribirlo. La escala
**no está verificada**: un divisor de dos resistencias iguales debe dar ~2048.

## BLE

Periférico con servicio GATT propio (`EAEB58A7-...`); la característica de
diagnóstico (`EAEB58A8-...`) notifica 16 bytes cada segundo: `<IIIHBB`
(`seq`, `perdidas`, `descartadas`, `proc_us`, `cls`, `flags`). Medido con
`perdidas = 0` con BLE activo.

---

## 2026-12-17 — Escala del IMU, desbordamiento del giro e IMU real en T1

**Escala.** Se tomó de la librería que compiló la tesis (`Arduino_LSM9DS1`
1.1.1): `CTRL_REG1_G = 0x78` (119 Hz, ±2000 dps) y `CTRL_REG6_XL = 0x70`
(119 Hz, ±4 g). Conversión: `cuentas × 4/32768` g y `cuentas × 2000/32768` dps.
Para el giro **no** se usan los 70 mdps del datasheet: el modelo se entrenó con
61.04 mdps.

**Desbordamiento del giro en los datos de entrenamiento.** El sketch de captura
envía `int16_t gyr = gx * 1000`, que se desborda por encima de ±32.767 dps.
- En los 50 archivos, el giro máximo es 32.762 dps.
- Solo el 67.6 % de los valores es múltiplo válido del LSB (con números al azar
  sería el 1.8 %). Al deshacer el desbordamiento sube al 98.7 %.
- Cerca de un tercio de los valores del giro está desbordado. El acelerómetro
  no, porque 4 g × 1000 cabe en 16 bits.
- Ni el Arduino final ni el port desbordan, así que el modelo ve en la placa una
  señal distinta de la que aprendió. **Decisión pendiente.**

**IMU en T1.** Se reemplazó la inyección de `TV_RAW` por lecturas reales,
1 de cada 19 ciclos (~105 Hz, como la captura a 104 Hz), repitiendo el último
valor entre lecturas.

| Medida (1 MHz) | Resultado |
|---|---|
| Acelerómetro en reposo | 1.03 g (confirma ±4 g) |
| Errores SPI / pérdidas | 0 / 0 |
| Lectura más lenta del IMU | 336–428 µs: margen muy justo |

## 2026-12-17 — SPI a 4 MHz

Prueba de integridad: 8000 lecturas de registros conocidos a 1, 2, 4 y 8 MHz,
con 0 errores en todas. `0x10` devolvió `0x78`, lo que confirma ±2000 dps. El
tiempo casi no baja con el reloj porque domina el overhead del driver.

| SPI | Lectura más lenta |
|---|---|
| 1 MHz | 336–428 µs |
| 4 MHz | 214–275 µs |
| 8 MHz | 214–275 µs |

Se dejó en **4 MHz** (`app.overlay`): mismo tiempo que a 8 MHz y más margen
eléctrico para los level shifters.

## 2026-12-18 — Medición con BLE conectado (IMU todavía en T1)

60 s conectado a `telemetry.py` (intervalo de 15 ms): 0 pérdidas, pero la
lectura del IMU tuvo un pico de **519 µs**. Con los ~94 µs del resto de T1, ese
ciclo duró ~610 µs, más que el periodo de 500 µs. No se perdió la muestra porque
el semáforo guarda un disparo, pero la siguiente lectura del ADC salió unos
110 µs tarde.

## 2026-12-18 — GitHub

Repositorio privado `notalwaysright2896/emg-zephyr`. Los nombres de los
participantes se anonimizaron en `validacion_modelos_fw_sw.py`. El proyecto
Arduino original está en `notalwaysright2896/emg-imu-arduino`.

## 2026-12-21 — El SPI pasa a un módulo propio (`imu.c` / `imu.h`)

`main` ya no sabe nada del bus: llama a `imu_init()` e `imu_read()` y recibe g y
dps. Registros, factores de conversión, ráfagas y `le16` son privados de
`imu.c`. `imu_init()` comprueba `WHO_AM_I` y lee de vuelta cada registro que
escribe.

Arreglos en el mismo commit:
- `last_proc_us` enviaba ciclos del kernel (~377); ahora envía µs (~11 700).
- La telemetría ya no registra `-ENOTCONN`, que es el caso normal sin suscriptor.
- `dsp_reset_filters()` y `acq_reset_buffer()` se movieron de T1 a `main`,
  justo antes de arrancar el timer. Antes se ejecutaban antes de la validación,
  y esta dejaba sucio el estado.
- Comentario de `emg_proto.h` corregido a `<IIIHBB`.

**El "log que se cortaba" al arrancar no era el firmware.** En la captura nueva
aparece primero un arranque cortado y luego uno completo, sin huecos. Lo más
probable es que el búfer RTT en RAM sobreviva al reinicio y el logger lea primero
restos de la ejecución anterior.

## 2026-12-21 — El IMU se lee en su propio thread

**Problema:** con BLE conectado, una lectura lenta del SPI dentro de T1 alargaba
el ciclo más allá de 500 µs y retrasaba el ADC.

**Cambio:**
- Un `k_timer` de 9.5 ms despierta a un thread del IMU (P6), que lee por SPI y
  guarda la última muestra. El timer solo despierta al thread, porque
  `spi_transceive_dt()` se bloquea y no puede ir en una ISR.
- T1 copia la última muestra con `imu_get_latest()`, sin tocar el bus.
- Un spinlock protege la copia de los 6 `float`. T1 es más prioritario y puede
  interrumpir al thread del IMU a mitad de la copia; sin el lock podría leer un
  `ax` nuevo junto a un `ay` viejo. La sección protegida dura menos de 1 µs.
- Se eliminó `IMU_DECIMATION`.

**Por qué funciona:** T1 ya no espera al SPI, así que su duración no depende de
cuánto tarde el bus. Una lectura lenta solo retrasa al thread del IMU, que tiene
9.5 ms de margen. El retraso del IMU no se nota en la ventana: la muestra se
repite unas 19 veces de todos modos.

**Medición (60 s con BLE conectado):**

| | IMU dentro de T1 | IMU en thread propio |
|---|---|---|
| Ciclo más lento de T1 | ~610 µs (94 + 519) | **306 µs** (1 de 60 s); resto ≤153 µs |
| Lectura más lenta del IMU | 519 µs, dentro de T1 | 611 µs, fuera de T1 |
| Lecturas IMU por segundo | ~105 | 105–106 |
| Errores SPI / pérdidas / descartadas | 0 / 0 / 0 | 0 / 0 / 0 |

La lectura del IMU ahora tarda más (hasta 611 µs) porque T1 la interrumpe, y eso
es justamente lo buscado: T1 tiene prioridad sobre el SPI. El pico de 306 µs de
T1 aparece solo con BLE conectado. Probablemente lo causa la interrupción de la
radio, que tiene la prioridad más alta del chip, y queda dentro de los 500 µs.

---

## 2026-12-21 — Perfil con DWT: ¿por qué tarda tanto una lectura SPI?

Pregunta: a 4 MHz, 7 bytes deberían tardar unos 14 µs en el cable. ¿Por qué `imu_read` tarda más de 200 µs?

Método:
- Contador de ciclos DWT CYCCNT (64 MHz, 15.6 ns por cuenta).
- Marcas temporales dentro del driver de Zephyr (`spi_nrfx_spim.c`, `spi_nrfx_spim_common.c`) y en una prueba aislada antes de `ble_start()`.
- 200 ráfagas de 7 bytes en 0x28.
- Al terminar se revirtieron los parches del driver y se borró el perfilador. Se volvió a verificar el firmware limpio: perdidas=0, 105 lecturas/s, errs=0.

Una ráfaga de 7 bytes (1 byte de comando + 6 de datos) en el estilo actual, con dos `spi_buf`, tarda **~118–137 µs**:

| Tramo | µs |
|---|---|
| Entrada → CS bajo (lock, buffers, configure (cacheado), cs_set) | ~15 |
| Preparar y lanzar el chunk DMA 1 (comando) | ~7 |
| Chunk 1 en el cable + IRQ | ~9 |
| Avanzar el contexto y lanzar el chunk DMA 2 (datos) | ~12 |
| Chunk 2 en el cable + IRQ | 21–53 (varía, ver abajo) |
| Fin de transferencia + cs_clear | ~8 |
| `spi_context_complete` (k_sem_give desde la ISR) | 6–14 |
| ISR → el thread vuelve a correr (cambio de contexto) | ~13 |
| Salida | ~2 |

Hallazgos:
- **El cable no es el cuello de botella.** En la mejor corrida, 7 bytes a 4 MHz tardaron 21 µs (2.06 µs/byte, igual a la teoría). Todo lo demás es software fijo por transacción: ~80–100 µs.
- **Cada `spi_buf` extra es un chunk DMA extra.** Con un solo buffer de 7 bytes la ráfaga baja a ~100 µs (−18 µs).
- **`imu_read` hace dos ráfagas** (giro 0x18 y acelerómetro 0x28). Eso da 2 × ~120 µs ≈ 240 µs, que coincide con los 214–275 µs medidos. Los 611 µs eran por expropiación de T1, no del SPI.
- El tramo "chunk 2 + IRQ" no es estable entre corridas: 21, 36 y 53 µs según el estado de la CPU (dormida en WFI o no) y lo que corra en paralelo (thread de log). No se aisló del todo; es latencia de interrupción y despertar, no tiempo de bus.

Optimizaciones posibles (no aplicadas):
1. Un solo buffer por ráfaga: −18 µs por ráfaga.
2. Una sola transacción 0x18..0x2D (22 bytes): ~1 × 120 µs en vez de 2. Antes hay que revisar en la hoja de datos el efecto de leer 0x1E–0x27.

## 2026-12-21 — Investigación de la opción B: una sola transacción para giro + acelerómetro

Idea: leer 0x18..0x2D (22 bytes) en una transacción, en vez de dos ráfagas.

Registros intermedios (según `lsm9ds1_reg.h` de ST en `modules/hal/st`):

| Rango | Contenido |
|---|---|
| 0x1E–0x24 | CTRL_REG4, CTRL_REG5_XL, CTRL_REG6_XL, CTRL_REG7_XL, CTRL_REG8, CTRL_REG9, CTRL_REG10 |
| 0x25 | sin definir |
| 0x26 | INT_GEN_SRC_XL (se limpia al leerlo si hay interrupciones latcheadas; no las usamos) |
| 0x27 | STATUS_REG |

Lo que mostró el hardware (prueba temporal; el código se revirtió después):
- **El chip no recorre la memoria en orden.** Con auto-incremento, después de 0x1D (último byte del giro) salta a **0x28** (acelerómetro), y después de 0x2D vuelve a 0x18. Los registros de configuración nunca aparecen en la ráfaga. Volcado de bytes: `giro(6) acc(6) giro(6) acc(4)`.
- Por eso, **12 bytes desde 0x18 = giro + acelerómetro** en una sola transacción, sin efectos secundarios. La configuración 0x1E..0x24 quedó igual antes y después de la prueba.

Medición: 1000 pares de lecturas, en reposo, antes de arrancar el thread del IMU.

| Método | Media | Máx |
|---|---|---|
| A: actual (2 ráfagas × 2 `spi_buf`) | 187 µs | 192 µs |
| B: 1 ráfaga de 12 bytes, 1 `spi_buf` | **96 µs** | **98 µs** |

- errs=0.
- 962 de 1000 lecturas B fueron idénticas byte a byte a la lectura A justo anterior. Las 38 distintas difieren como mucho 33 LSB: entre A y B llegó una muestra nueva (ODR 119 Hz). Es ruido entre muestras consecutivas, no corrupción.
- Aplicada en la entrada siguiente.
- El salto 0x1D → 0x28 se confirmó después en la hoja de datos, sección 3.3 (ver la entrada siguiente).

## 2026-12-21 — `imu_read` en una sola transacción de 12 bytes

### Qué cambió
- `read_burst()` (dos `spi_buf`) se reemplazó por `read_out_block()`: un buffer de 13 bytes (1 de comando + 12 de datos) y una sola transacción desde 0x18.
- `imu_read()` toma `g = blk[0..5]` y `a = blk[6..11]`.
- Se quitó `REG_OUT_X_L_XL`: ya no se direcciona el acelerómetro por separado.

### Por qué funciona: el recorrido del puntero
Hoja de datos ST LSM9DS1 (DocID025715 Rev 3), sección 3.3 "Accelerometer and gyroscope multiple reads (burst)", p. 21:

> "When both accelerometer and gyroscope sensors are activated at the same ODR, starting from OUT_X_G (18h - 19h) multiple reads can be performed. Once OUT_Z_XL (2Ch - 2Dh) is read, the system automatically restarts from OUT_X_G (18h - 19h)."

Es un auto-incremento con un recorrido fijo en el hardware, no un "+1" ciego por la memoria:

```
0x18 → 0x19 → 0x1A → 0x1B → 0x1C → 0x1D   giro X, Y, Z
  → 0x28 → 0x29 → 0x2A → 0x2B → 0x2C → 0x2D   acelerómetro X, Y, Z
  → 0x18 → ...                               (vuelve a empezar)
```

| Configuración | Recorrido |
|---|---|
| Giro y acelerómetro al mismo ODR (nuestro caso: ambos 119 Hz) | 0x18…0x1D → 0x28…0x2D → 0x18 |
| Solo el acelerómetro (giro apagado) | 0x28…0x2D → 0x28 |
| IF_ADD_INC = 0 | El puntero no se mueve |

**Dependencia:** la lectura es válida solo si `imu_init` deja CTRL_REG8 = 0x44 (IF_ADD_INC = 1) y giro y acelerómetro al mismo ODR. Está comentado en el código.

### El sensor no "sabe" cuántos bytes pedimos
En SPI el maestro (el nRF) genera el reloj y el sensor solo responde mientras haya reloj y CS esté bajo:
- 8 pulsos de reloj = 8 bits = **1 byte = 1 registro**. El puntero avanza un registro por byte.
- Giro = 3 ejes × 2 bytes (`int16_t` partido en bajo y alto) = 6 bytes = 48 pulsos. El salto a 0x28 cae justo al terminar el sexto byte, sin bits sueltos.
- La transacción completa son 104 pulsos = 13 bytes:

| Pulsos | Byte | Contenido |
|---|---|---|
| 1–8 | comando | `0x98` = lectura (`0x80`) + dirección `0x18`. Lo que llega por MISO aquí se descarta (`rx[0]`) |
| 9–56 | datos 1–6 | 0x18..0x1D (giro). Después salta a 0x28 |
| 57–104 | datos 7–12 | 0x28..0x2D (acelerómetro). El nRF sube CS: fin |

- Pedir 12 bytes da exactamente una vuelta del ciclo. Si se pidieran más, el sensor volvería a 0x18 (con 22 se vio `giro, acel, giro, 4 bytes de acel`).

### ¿Leíamos registros de más antes?
No. Antes eran 2 transacciones × 6 bytes = 12 bytes útiles y 0 inútiles. El costo extra era pagar dos veces el overhead fijo del driver (~95 µs por transacción, ver el perfil DWT). La idea de 22 bytes (0x18..0x2D lineal) suponía una memoria recorrida en orden. Esa suposición era falsa, y además habría leído 0x25, que no está definido en el mapa de registros.

### Verificación en placa
- Prueba aislada con DWT (entrada anterior): 187 → **96 µs** por lectura, datos idénticos.
- En el firmware, `lectura max` se mide con `k_cycle_get_32` (30.5 µs de resolución) dentro del thread del IMU. Incluye las veces que T1 lo interrumpe, por eso es mayor que los 96 µs de DWT.

Antes (dos ráfagas, BLE conectado, `thrble.txt`):
```
[00:00:55.097,259] <inf> main: imu a=0.635 0.689 -0.201 g  w=3.17 0.73 0.85 dps  lecturas/s=105 errs=0 lectura max=367 us | T1 max=92 us
[00:00:56.097,229] <inf> main: imu a=0.635 0.690 -0.201 g  w=2.99 0.67 0.85 dps  lecturas/s=105 errs=0 lectura max=275 us | T1 max=123 us
[00:00:57.097,229] <inf> main: imu a=0.635 0.689 -0.201 g  w=2.87 0.79 0.92 dps  lecturas/s=105 errs=0 lectura max=306 us | T1 max=123 us
[00:00:58.097,229] <inf> main: imu a=0.636 0.690 -0.199 g  w=3.05 0.43 0.61 dps  lecturas/s=105 errs=0 lectura max=458 us | T1 max=123 us
```
Después (12 bytes, BLE conectado):
```
[00:01:42.096,801] <inf> main: imu a=0.595 0.719 -0.231 g  w=2.62 0.67 1.04 dps  lecturas/s=105 errs=0 lectura max=184 us | T1 max=92 us
[00:01:43.096,801] <inf> main: imu a=0.595 0.718 -0.232 g  w=2.87 0.49 0.85 dps  lecturas/s=105 errs=0 lectura max=184 us | T1 max=92 us
[00:01:44.096,771] <inf> main: imu a=0.594 0.718 -0.232 g  w=2.75 0.73 0.67 dps  lecturas/s=105 errs=0 lectura max=306 us | T1 max=123 us
[00:01:45.096,771] <inf> main: imu a=0.595 0.717 -0.231 g  w=2.75 0.55 0.85 dps  lecturas/s=105 errs=0 lectura max=184 us | T1 max=153 us
```

Distribución de `lectura max` por segundo (número de segundos con ese valor):

| Captura | 184 | 214 | 245 | 275 | 306 | 336–367 | ≥397 | Peor |
|---|---|---|---|---|---|---|---|---|
| Antes, BLE 60 s | – | – | – | 10 | 16 | 15 | 19 | 611 µs |
| Después, BLE 60 s (corrida 1) | 33 | 14 | 5 | 2 | – | – | 6 | 824 µs |
| Después, BLE 60 s (corrida 2) | 30 | 15 | 7 | 1 | 2 | – | 5 | 458 µs |
| Después, sin BLE 64 s | 38 | 22 | 1 | – | – | – | 3 | 428 µs |

- El valor típico bajó de 275–306 µs a **184 µs**.
- Todas las capturas: perdidas=0, descartadas=0, errs=0, 105–106 lecturas/s, telemetría BLE sin errores (proc ≈ 11.6 ms).

### Observación abierta: picos de T1 con BLE
`T1 max` por segundo:

| Captura | Resultado |
|---|---|
| Antes, con BLE | 92 µs ×52, 123 ×21, 153 ×10, **306 ×1** |
| Después, BLE corrida 1 | 92 ×73, 123 ×6, **336 ×1, 367 ×3, 489 ×1, 611 ×1** |
| Después, BLE corrida 2 | 92 ×48, 123 ×26, 153 ×8, **367 ×2** |
| Después, sin BLE | 92 ×33, 123 ×30, 153 ×1. Sin picos |

- Los picos solo aparecen con BLE activo, y su tamaño y cantidad varían entre corridas.
- **Corrección (misma fecha):** primero se escribió que "a T1 solo lo interrumpen ISRs" y que "la muestra la toma el TIMER2". Las dos cosas son falsas:
  - T1 es un thread *preemptible* (prioridad 5). En Zephyr, cualquier thread *cooperativo* (prioridad negativa) está por encima de todos los preemptibles. Si una ISR lo despierta, desaloja a T1, y T1 no vuelve hasta que ese thread cede la CPU. Los de BLE en este build:
    - MPSL work queue `K_PRIO_COOP(6)` (−10)
    - HCI driver RX `K_PRIO_COOP(6)` (−10)
    - BT RX `K_PRIO_COOP(8)` (−8)
    - system workqueue −1
  - El SAADC se dispara por software dentro de T1 (`nrfx_saadc_mode_trigger`), no por hardware. Un retraso de T1 desplaza el instante de muestreo (jitter). Solo habría pérdida si el retraso pasara de 500 µs.
- El thread del IMU (prioridad 6) no puede desalojar a T1. Estos picos no vienen del IMU.
- Hipótesis: los threads cooperativos de BLE. Falta confirmar qué thread desaloja a T1.

## 2026-12-21 — Confirmado: los threads cooperativos de BLE desalojan a T1

Método (temporal, ya revertido):
- `CONFIG_TRACING=y` + `CONFIG_TRACING_USER=y`.
- El hook `sys_trace_thread_switched_in_user()` corre en PendSV, después de que `_current` ya apunta al thread nuevo. Mientras T1 está en su camino rápido, registra qué thread entra y su marca DWT.
- `sys_trace_isr_enter/exit_user()` acumulan el tiempo en ISRs envueltas. Las ISR de latencia cero de MPSL no pasan por esos hooks.
- Si T1 pasa de 200 µs, imprime la secuencia.

Resultado (BLE conectado 60 s): 13 eventos.
- 10 de ellos, uno cada ~30 ms, entre la conexión (12.19 s) y "notificaciones activadas" (12.74 s). Es el arranque de la conexión: MTU, descubrimiento GATT, CCCD.
- Los demás fueron 3 eventos sueltos de 400–650 µs.

Evento típico:

```
T1 769 us | 14 cambios de thread | 5 ISR envueltas = 188 us
  + 126 us entra MPSL Work       prio -10  tuvo la CPU   65 us
  + 192 us entra MPSL Work       prio -10  tuvo la CPU  121 us
  + 313 us entra MPSL Work       prio -10  tuvo la CPU   26 us
  + 340 us entra BT RX WQ        prio  -8  tuvo la CPU   28 us
  + 368 us entra sysworkq        prio  -1  tuvo la CPU   28 us
  + 396 us entra bt_tx_processor prio  -1  tuvo la CPU   23 us
  + 420 us entra sysworkq        prio  -1  tuvo la CPU   24 us
  + 445 us entra BT RX WQ        prio  -8  tuvo la CPU   97 us
  + 543 us entra sysworkq        prio  -1  tuvo la CPU   25 us
  + 568 us entra bt_tx_processor prio  -1  tuvo la CPU   73 us
  + 641 us entra sysworkq        prio  -1  tuvo la CPU   30 us
  ...
```

(El último renglón de cada lista sale inflado: el buffer guarda 12 cambios y ese tramo se cierra al momento de imprimir.)

Conclusión:
- T1 se queda sin CPU ~500 µs por la cadena MPSL Work (−10) → BT RX WQ (−8) → sysworkq / bt_tx_processor (−1). Todos son cooperativos y todos están por encima de T1 (5).
- El thread del IMU nunca aparece.

En esta corrida hubo **perdidas=11**, justo en esa ráfaga. Probablemente las causó la propia instrumentación:
- `emg_sem` tiene límite 1, así que solo se pierde una muestra si T1 está ocupado más de ~1000 µs.
- El evento sin instrumentar llega a ~780 µs, y los ~13 `LOG_WRN` desde T1 por evento lo empujan por encima.
- Las 4 capturas sin instrumentar (con la misma conexión) dieron perdidas=0.
- Aun así, el margen durante el arranque de la conexión es poco.

## 2026-12-21 — Opción A: T1 cooperativo por encima de BLE

### Cambios
1. **T1 pasa de prioridad 5 (preemptible) a `K_PRIO_COOP(5)` = −11** (cooperativo).
   - `K_PRIO_COOP(x) = -(CONFIG_NUM_COOP_PRIORITIES - x)` y NUM_COOP = 16.
   - Primero se propuso `K_PRIO_COOP(11)`, pero eso es −5, **debajo** de MPSL (−10) y BT RX (−8). Lo correcto es `K_PRIO_COOP(5)`.
   - Un thread cooperativo no lo desaloja ningún otro thread, ni siquiera uno de mayor prioridad. Solo las ISRs lo interrumpen. T1 cede la CPU al bloquearse en `k_sem_take(&emg_sem)` después de cada muestra.
2. **Diagnóstico nuevo: "muestreo tarde max"**.
   - TIMER2 cuenta a 1 MHz y se pone en 0 en cada tick (`SHORT COMPARE0_CLEAR`).
   - Justo antes de `adc_sample()`, T1 lee el contador con `nrfx_timer_capture(&sample_timer, NRF_TIMER_CC_CHANNEL1)`. Ese valor son los µs de retraso del muestreo respecto al tick, con resolución de 1 µs.
   - Hace falta porque "T1 max" empieza a contar después de que T1 despierta, así que no ve la espera antes de despertar.

### Límite de la opción A
Si un thread cooperativo de BLE ya está corriendo cuando llega el tick, T1 (aunque sea −11) espera a que ese thread ceda la CPU, porque un cooperativo no se desaloja. A elimina la cadena de desalojos *dentro* del camino rápido, pero el retraso al despertar sigue existiendo: queda acotado por un solo tramo de un thread de BLE. Solo la Etapa B (SAADC por PPI) lo elimina por completo.

### Medición (BLE conectado 60 s con `telemetry.py`)

| | T1 max (por segundo) | Muestreo tarde max | Pérdidas |
|---|---|---|---|
| Antes: T1 = 5 | 92 ×32, 123 ×9, 153 ×1, **306–397 ×18** | 59–314 µs, peor **496 µs** | 0 |
| A, corrida 1 | 92 ×41, 123 ×13, 153 ×6 | 50–137 µs | 0 |
| A, corrida 2 | 92 ×33, 123 ×21, 153 ×6 | 50–127 µs | 0 |

En todas: notificaciones BLE 59–60/60, conexión estable, IMU 105–106 lecturas/s con errs=0, vectores de validación iguales (0.00985 / 0.01075 / 0.03436, clases 3 / 4 / 2).

Antes (T1 = 5, BLE conectado):
```
imu a=0.593 0.718 -0.235 g  w=2.75 0.79 1.10 dps  lecturas/s=105 errs=0 lectura max=214 us | T1 max=367 us | muestreo tarde max=70 us
imu a=0.594 0.718 -0.236 g  w=2.81 0.49 0.73 dps  lecturas/s=105 errs=0 lectura max=184 us | T1 max=336 us | muestreo tarde max=62 us
```
Después (T1 = −11, BLE conectado):
```
imu a=0.592 0.718 -0.236 g  w=2.87 0.55 0.85 dps  lecturas/s=105 errs=0 lectura max=184 us | T1 max=92 us | muestreo tarde max=87 us
imu a=0.593 0.719 -0.236 g  w=2.93 0.49 0.73 dps  lecturas/s=105 errs=0 lectura max=214 us | T1 max=92 us | muestreo tarde max=86 us
```

### Notas
- Aun sin BLE, el muestreo llega ~50 µs tarde: es el tiempo de la ISR de TIMER2 + `k_sem_give` + cambio de contexto + despertar de WFI. Solo PPI lo quita.
- Hallazgo aparte: **el advertising no se reinicia después de una desconexión.** `ble_start()` lo arranca una sola vez, y en esta versión de Zephyr un advertising conectable no se reanuda solo. Hoy hay que resetear la placa para reconectar.
- En todas las capturas aparece `bt_l2cap: Ignoring data for unknown channel ID 0x003a`, también antes de este cambio. Es algo que manda el cliente de macOS; no se investigó.

## 2026-12-21 — Criterio de diseño: ¿es normal un thread cooperativo para que no lo interrumpan?

Pregunta: "en un buen diseño la telemetría va abajo, ¿no choca con que la radio tenga de las prioridades más altas?"

### Telemetría y stack de radio son cosas distintas
- `telemetry_task` sigue en prioridad 8, de las más bajas.
- La parte de la radio con tiempo crítico no corre en threads. Corre en ISRs de MPSL de latencia cero, a la prioridad de interrupción más alta. Ningún thread puede bloquearlas.
- MPSL Work, BT RX WQ, sysworkq y bt_tx_processor son trabajo del **host** (procesar lo recibido, preparar lo que sale, GATT). Sus plazos son relajados:
  - intervalo de conexión de 15 ms;
  - el enlace solo se cae con 360 ms sin comunicación (supervision timeout);
  - el controlador guarda paquetes en buffers mientras tanto.
- Zephyr los hace cooperativos por diseño interno del stack (necesita menos locks si no se desalojan entre sí), no por urgencia. Efecto secundario: quedan por encima de todo thread preemptible de la aplicación.

### La regla: rate monotonic
A menor periodo (plazo más corto), mayor prioridad:

| Tarea | Periodo / plazo | Prioridad que le toca |
|---|---|---|
| T1 (muestreo EMG) | 500 µs | La más alta |
| Thread del IMU | 9.5 ms | Media |
| Host BLE | ~15 ms, tolera cientos de ms | Media-baja |
| T2 (clasificador) | ventanas, decenas de ms | Baja |
| Telemetría | 1 s | La más baja |

Lo anómalo era el diseño anterior: la tarea de 500 µs estaba por debajo de tareas con plazos 30 veces más largos.

### ¿Thread cooperativo?
- Es la única forma de quedar por encima de los cooperativos del stack sin modificar Zephyr.
- El riesgo es que un cooperativo que no suelta la CPU mata de hambre a todo lo de abajo, BLE incluido. Aquí es seguro porque:
  - T1 trabaja ~100 µs y se bloquea en cada muestra (~20 % de CPU);
  - T1 nunca espera algo que le dé un thread de menor prioridad.
- **Regla para el futuro:** nada largo ni bloqueante dentro de T1 mientras sea cooperativo.
- El diseño "de libro" para el muestreo es no depender de ningún thread para el instante de muestreo:
  - hardware: TIMER → PPI → SAADC → DMA (Etapa B);
  - con buffers de N muestras, procesar unos ms tarde no importa y T1 podría volver a ser un thread normal.
- Es el mismo principio que usa Nordic con la radio: lo crítico en hardware e ISRs, el resto en threads.

## 2026-12-21 — Etapa B: el SAADC lo dispara TIMER2 por PPI

### Antes
1. La ISR de TIMER2 (cada 500 µs) daba `emg_sem`.
2. T1 despertaba y llamaba `nrfx_saadc_mode_trigger()` en modo simple bloqueante. Esa llamada arrancaba la conversión y esperaba ahí.

El instante de muestreo dependía de cuándo corría T1. Con BLE eso significaba 50–137 µs de retraso (con A) o hasta 496 µs (sin A).

### Ahora
```
TIMER2 COMPARE0 ──PPI──> SAADC SAMPLE ──EasyDMA──> adc_slots[k] ──END──> ISR SAADC ──k_sem_give──> T1
```
- **PPI** (`nrfx_gppi_conn_alloc` + `nrfx_gppi_conn_enable`) conecta el evento COMPARE0 de TIMER2 con la tarea SAMPLE del SAADC. Es hardware puro, sin CPU, así que el instante de muestreo queda fijo al tick.
- **TIMER2** ya no tiene handler ni interrupción (`nrfx_timer_init(..., NULL)`, `extended_compare(..., false)`).
- **SAADC en modo avanzado, no bloqueante** (`nrfx_saadc_advanced_mode_set` con `start_on_end = true`), 3 canales en modo scan, 12 bits. En cada END, el driver dispara START desde su ISR. Cuando llega STARTED, pide el siguiente buffer (`EVT_BUF_REQ`).
- **Ring de 16 slots** (`adc_slots[16][3]`), uno por muestra:
  - En cada `EVT_BUF_REQ` se entrega el slot `adc_set % 16`.
  - En cada `EVT_DONE` se da `emg_sem`, cuyo límite ahora es 16, no 1.
  - T1 lee el slot `adc_consumed % 16` y suma `adc_consumed` al terminar.
  - T1 puede ir hasta 16 muestras (8 ms) atrasado sin perder nada.
- **Se conectó la IRQ del SAADC** (`IRQ_CONNECT(..., nrfx_isr, nrfx_saadc_irq_handler, 0)`). El modo bloqueante no la usaba.
- **T1 vuelve a ser preemptible (5).** Ya no hace falta que sea cooperativo: un retraso de T1 solo hace que las muestras esperen en el ring.

### Detección de pérdidas (nueva)
| Contador | Qué detecta | Cómo |
|---|---|---|
| `adc_missed` | Un SAMPLE llegó antes de que el driver re-armara START, así que esa muestra no existe | Hueco > 750 µs entre dos `EVT_DONE` (`k_cycle_get_32`, 30.5 µs de resolución) |
| `adc_overrun` (reemplazado por `adc_skipped`, ver la entrada siguiente) | T1 se atrasó más de 16 muestras y el SAADC pisa un slot no leído | En `EVT_BUF_REQ`: `adc_set - adc_consumed >= 16` |
| `adc_disorder` | El driver devolvió un buffer distinto del esperado | En `EVT_DONE`: `p_buffer != adc_slots[adc_done % 16]` |

- `perdidas` (log y BLE) = `adc_missed + adc_overrun`.
- "muestreo tarde" se reemplazó por "atraso T1 max", en muestras pendientes.
- Los caminos de `adc_missed` y `adc_overrun` **no se han forzado todavía** en una prueba. Hoy solo se sabe que dan 0.

### Errata revisadas (nRF52840 Rev3, sección SAADC)
- 6 anomalías de SAADC: 212, 237, 241, 252, 266, 276. Ninguna afecta este uso:
  - 212 y 74 ya las maneja nrfx.
  - 237 y 252 solo aplican si se calibra mientras se muestrea.
  - 241 solo aplica con burst.
  - 276 es consumo de corriente al apagar el SAADC, y no se apaga.
  - 266 aplica con VDD como referencia a ≤ 2.1 V y ganancia 1 o 1/2. Usamos GAIN1_4.

### Medición
| | T1 max | Atraso de T1 | Pérdidas / desorden |
|---|---|---|---|
| Sin BLE (20 s) | 62–92 µs | 1 muestra | 0 / 0 |
| BLE 60 s, corrida 1 | 62 ×55, 92 ×5 | 1, una vez 2 (1 ms) | 0 / 0 |
| BLE 60 s, corrida 2 | 62 ×48, 92 ×11, 123 ×1 | 1 | 0 / 0 |

- 2000 muestras/s exactas.
- Notificaciones BLE 60/60.
- IMU 105–106 lecturas/s con errs=0.
- Vectores de validación sin cambio.
- Captura cruda del ADC igual a la del firmware anterior: medias 98 / 154 / 3–4 y desviación ~5.5 / 5.3 / 2.8.
- T1 max bajó de 92–153 µs a 62–92 µs: ya no espera la conversión dentro del camino rápido.

Log (BLE conectado):
```
main: 2000 muestras en 1000 ms | perdidas=0 (adc 0, t1 0) desorden=0 descartadas=0
main: imu a=0.592 0.719 -0.237 g  w=2.87 0.55 0.79 dps  lecturas/s=105 errs=0 lectura max=153 us | T1 max=62 us | atraso T1 max=1 muestras
```

## 2026-12-21 — Prueba forzada de la detección de pérdidas (y el bug que encontró)

### Método (temporal, ya quitado)
- **Overrun:** en el segundo 6, T1 hace `k_busy_wait(10000)`: 10 ms = 20 ticks sin leer, más que los 16 slots.
- **Missed:** en el segundo 9, T1 bloquea las IRQs 2 ms (`irq_lock` + `k_busy_wait(2000)`). La ISR del SAADC no puede re-armar START.
- **Verificación independiente:** "2000 muestras en X ms" cuenta muestras *procesadas*. Cada muestra perdida suma 0.5 ms.

### Primera corrida (diseño de la Etapa B tal cual)
```
PRUEBA overrun: T1 ocupado 10 ms (20 ticks)
2000 muestras en 1002 ms | perdidas=7 (adc 0, t1 7) ...
... | atraso T1 max=5 muestras        <- y se queda en 5 para siempre
PRUEBA missed: IRQs bloqueadas 2 ms (4 ticks)
2000 muestras en 1002 ms | perdidas=10 (adc 3, t1 7) ...
```
- **Missed: correcto.** El primer tick dentro del lock todavía muestrea, porque START ya estaba armado. Su END no se atiende, así que los 3 SAMPLE siguientes encuentran el SAADC detenido. 3 perdidas, y la verificación (~1.5 ms) cuadra.
- **Overrun: tres fallas.**
  1. `emg_sem` (contador con límite 16) se saturó: se perdieron 4 "gives" y **T1 quedó 4 muestras atrasado para siempre** (atraso 1 → 5).
  2. El contador de la ISR (slots entregados sin leer) no es igual a las muestras perdidas.
  3. T1 leyó slots ya pisados por muestras más nuevas, o sea datos fuera de orden dentro de la ventana.

### Corrección
- `emg_sem` vuelve a ser **binario** ("hay trabajo"). El conteo real es `adc_done - adc_consumed`.
- T1 duerme solo si `adc_consumed == adc_done`. Si no, procesa sin esperar, así que nunca queda atrasado de forma permanente. Si la ISR da el semáforo entre la comparación y el `k_sem_take`, el take regresa enseguida: no se pierde ningún despertar.
- Si el atraso pasa de `ADC_SAFE_BACKLOG = ADC_SLOTS - 2 = 14`, T1 **salta** las muestras más viejas y las cuenta en `adc_skipped`. Es 14 porque el SAADC tiene siempre 2 slots en su poder (el que escribe y el siguiente).
- La ISR ya no cuenta overruns. `perdidas = adc_missed + adc_skipped`.

### Segunda corrida (con la corrección)
```
PRUEBA overrun: T1 ocupado 10 ms (20 ticks)
2000 muestras en 1003 ms | perdidas=7 (adc 0, t1 7) ...
... | atraso T1 max=1 muestras        <- se recupera
PRUEBA missed: IRQs bloqueadas 2 ms (4 ticks)
2000 muestras en 1002 ms | perdidas=10 (adc 3, t1 7) ...
```
| Prueba | Contador | Esperado | Verificación |
|---|---|---|---|
| Overrun | t1 = 7 | atraso 21 − 14 = 7 (5 ya pisadas + 2 en manos del SAADC) | 1003 ms ≈ 7 × 0.5 ✅ |
| Missed | adc = 3 | 4 ticks − 1 que sí alcanzó a muestrear | 1002 ms ≈ 3 × 0.5 ✅ |

Después de cada prueba, el atraso vuelve a 1.

### Firmware limpio (sin la prueba), BLE conectado 60 s
- perdidas=0 (adc 0, t1 0), desorden=0, atraso ≤ 2.
- 59/60 notificaciones BLE.
- IMU errs=0.
- Vectores de validación sin cambio.
- T1 max: 62 ×48, 92 ×9, 123 ×2, 336 ×1. El pico de 336 µs es BLE desalojando a T1 (que ahora es preemptible). Ya no importa: el muestreo lo fija el hardware y el atraso fue de 2 muestras como máximo.

## 2026-12-21 — Reiniciar el advertising al desconectar

### Problema
Después de desconectarse, la placa ya no aparecía en el escaneo, y había que resetearla para volver a conectar.

### Causa
`BT_LE_ADV_CONN_FAST_2` usa `BT_LE_ADV_OPT_CONN`. Según `bluetooth.h` (Zephyr 4.4), el controlador **detiene el advertising automáticamente al crearse la conexión**, y el stack no lo vuelve a arrancar. La aplicación tiene que hacerlo.

### Por qué en `recycled` y no en `disconnected`
- Cuando se llama `disconnected`, el stack todavía tiene una referencia al objeto `bt_conn`.
- Con `CONFIG_BT_MAX_CONN=1`, no queda ningún objeto libre, y `bt_le_adv_start` conectable fallaría con `-ENOMEM`, porque reserva un objeto de conexión al arrancar.
- `recycled` llega cuando el objeto ya volvió al pool. Es el punto que recomienda `conn.h`, y el que usan los samples oficiales (`peripheral_ans`, `peripheral_sc_only`).

### Cambio (`src/ble.c`)
- `start_adv()`: el `bt_le_adv_start` que antes estaba dentro de `ble_start()`. Ahora `ble_start()` lo llama al arrancar.
- `on_recycled()` llama a `start_adv()`, y se registra en `BT_CONN_CB_DEFINE` como `.recycled`.
- `ad`/`sd` se movieron arriba para que `start_adv` los vea.

### Prueba en placa
Dos sesiones de `telemetry.py` seguidas, separadas 5 s, sin resetear la placa (RTT continuo de 150 s):
```
ble: connectado intervalo = 15.00 ms latency=0 timeout=360 ms
ble: notificaciones activadas
ble: notificaciones desactivadas
ble: desconectado, razon 0x13
ble: Advertising successfully started as Zephyr-2896
ble: connectado intervalo = 15.00 ms latency=0 timeout=360 ms
ble: notificaciones activadas
ble: notificaciones desactivadas
ble: desconectado, razon 0x13
ble: Advertising successfully started as Zephyr-2896
```
- Notificaciones: 59/60 en la primera sesión, 60/60 en la segunda.
- 148 reportes de 1 s, todos con `perdidas=0 (adc 0, t1 0) desorden=0 descartadas=0`. Atraso T1 ≤ 3.
- Razón 0x13 = "remote user terminated connection": desconexión normal iniciada por el PC.
- Al desconectar, el CCC se limpia solo (sale "notificaciones desactivadas"), así que `diag_notify_on` queda en falso sin tocar nada más.

## Pendientes

| Qué | Nota |
|---|---|
| Decidir qué hacer con el desbordamiento del giro | Primero medir qué porcentaje de ventanas activas lo tiene, por gesto |
| Verificar la escala del ADC con un divisor | **Pospuesto (2026-12-22)**, decisión de Antonio: AIN0–AIN2 siguen siendo EMG. Hacerlo cuando se conecten otros sensores. Debe dar ~2048 a VDD/2. Revisar entonces: hoy gain 1/4 + ref VDD/4 = escala completa en VDD (ratiométrico, sirve si el sensor se alimenta del mismo VDD), y no se llama a `nrfx_saadc_offset_calibrate` |
| Paso 8: prueba completa con electrodos contra el Arduino | Los datos se grabaron con red de 60 Hz; el notch está en 50 Hz |
| Control del motor (TB6612FNG, rampa, watchdog) | Pendiente |
| Peor caso de tiempos con resolución de 1 µs | Hoy la resolución es de 30.5 µs |
| Primer reporte de 1097 ms | Cosmético: `t0` se toma antes de que arranque el timer |
