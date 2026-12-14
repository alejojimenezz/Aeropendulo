# Aeropéndulo — firmware v9

v9 = v8 + **MRAC con compensación de gravedad**, el diseño de MATLAB Drive
(`Aeropendulum/MRAC`: `mrac_params.m`, `mrac_sim.m`, `mrac_barrido_gamma.m`). Reemplaza al MRAC directo que
traía v8. Además agrega un **H∞ alternativo `rapido` como `C4`** (`Hinf_SKST_rapido.m`: más ancho de banda +
prefiltro de 2º orden). Con eso **el LQR pasa a `C5` y el MRAC a `C6`**; `C7` es el mismo MRAC con
**modificación σ** (frena la deriva de los parámetros). La telemetría agrega los parámetros del MRAC
(`graficar_mrac.py` los grafica). El resto (PID, otros H∞) queda igual que en v8. Ver [H∞ rápido (C4)](#h-rápido-c4),
[MRAC con compensación de gravedad (C6)](#mrac-con-compensación-de-gravedad-c6),
[Modificación σ (C7)](#modificación-σ-c7) y [Cambios respecto a v8](#cambios-respecto-a-v8).

```
v9/
├── mainSystem/              Sketch de Arduino (ESP32). Abrir mainSystem.ino
│   ├── mainSystem.ino       Pines, Ts del lazo, ganancias iniciales del PID, LQR y MRAC, controlador inicial
│   ├── loopTimer.h          Planificador de periodo fijo (Ts) con estadísticas
│   ├── systemConfig.*       Serial, MCPWM (puente H TB6612), I2C, SD
│   ├── plantStatus.*        Sensores (AS5600 + MPU6050), motor y perfiles (rampas)
│   ├── plantController.*    PID, H∞, LQR o MRAC en torque + compensación de gravedad, secuencias F
│   │                        (+ coeficientes H∞ entre marcadores HINF GENERADO, los escribe hinf_coeficientes.py)
│   └── syncMenu.*           Comandos por serial y paquete binario de telemetría
├── python/
│   ├── communicate.py       Captura + consola de comandos (detecta el puerto)
│   ├── visualizador.py      Tiempo real: ángulo, torque (comandado/aplicado/gravedad), PWM, gyro
│   ├── visualizar_experimento.py   Gráfica de un CSV de experimento (rampa, secuencia)
│   └── analisis/
│       ├── actualizar_torque2voltage.py   Ajusta K_TORQUE/V_DZ del último ensayo !T2V y los escribe en el firmware
│       ├── curva_torque_rampa.py   Curva V→τ del motor desde una rampa R (+ TORQUE_SAT)
│       ├── simular_pid.py          Simulador del lazo con PID (probar ganancias antes de flashear)
│       ├── graficar_mrac.py        Parámetros del MRAC (C6/C7) en el tiempo y deriva de kx2, desde la telemetría
│       ├── analizar_pruebas.py     Compara los controladores de una batería !PRUEBAS (métricas + gráficas)
│       ├── contrastar_modelo_rampa.py   Modelo no lineal vs ensayo T (escalones de PWM que suben y bajan)
│       ├── simular_hinf.py         Simulador del lazo con H∞ (lee plantController.h) vs PID
│       ├── hinf_skst_exportar.m    Diseño de Hinf_SKST.m en MATLAB → hinf_skst_K.json (K del juego skst)
│       ├── hinf_skst_K.json        K(s) de Hinf_SKST.m (GENERADO por hinf_skst_exportar.m)
│       ├── hinf_skst_rapido_exportar.m   Diseño de Hinf_SKST_rapido.m → hinf_skst_rapido_K.json (juego rapido)
│       ├── hinf_skst_rapido_K.json K(s) de Hinf_SKST_rapido.m (GENERADO; el actual, con python-control)
│       ├── hinf_coeficientes.py    skst (del JSON) + síntesis d_i/d_o → bloque H∞ de plantController.h (requiere control + slycot)
│       ├── friccion_viscosa.py     Decremento logarítmico de la respuesta libre
│       └── Pendientes_V2T.py       Ajuste V→τ antiguo (LUT de v4)
└── telemetria/
    ├── registros/           registro_datos_<fecha>.csv  (todo lo recibido)
    ├── experimentos/        <rampa|secuencia|...>_<nn>_<fecha>.csv  (uno por ensayo)
    ├── ensayos/             Datos de referencia para los scripts de análisis
    └── graficas/            Figuras generadas por los scripts de análisis
```

Los datos de v4 se quedan en `v4/mainSystem/` y los de v5 en `v5/telemetria/` (no se duplicaron). En v6 solo
se copió `ensayos/respuesta_libre_amortiguada.csv` (lo usa `friccion_viscosa.py`). Para `curva_torque_rampa.py`
pasa la ruta de la rampa de v5: `python curva_torque_rampa.py ../../../v5/telemetria/experimentos/rampa_02_2026-11-29_22-28-25.csv`.

## Compilar el firmware

Requiere **esp32 by Espressif 3.3.12** (Arduino IDE → Boards Manager). Usar la misma versión en todas
las máquinas desde las que se flashea.

> **No usar 3.3.8:** el firmware compila y arranca, pero la telemetría se congela ~0.4 s después de que
> el motor arranca (primer `P` o `A`/`H`), en Windows y en Linux. Reflasheado con 3.3.12 funciona bien.

Librerías usadas: Adafruit MPU6050 2.2.9, Adafruit BusIO 1.17.4, Adafruit Unified Sensor 1.1.15.

### Con PlatformIO

`platformio.ini` (en `v9/`) usa el mismo sketch de `mainSystem/` y fija el core **3.3.12** con la plataforma
[pioarduino](https://github.com/pioarduino/platform-espressif32) `55.03.312-1` (la plataforma oficial de
PlatformIO trae otra versión del core) y las mismas versiones de las librerías. Requiere PlatformIO Core ≥ 6.2.0
(`pio upgrade`). Correrlo desde **PowerShell/cmd o la terminal de VS Code**, no desde Git Bash: ESP-IDF no
instala sus herramientas desde MSYS/MinGW. La primera compilación descarga todo (~5 min).

```powershell
cd firmware/v9
pio run                                   # compilar
pio run -t upload --upload-port COM10     # flashear (sin --upload-port lo detecta)
```

Cerrar `communicate.py` antes de flashear (usa el mismo puerto).

## Uso

```bash
uv sync                          # desde la raíz del repo (instala pyserial, numpy, pandas, matplotlib, scipy)
cd firmware/v9/python
uv run communicate.py            # o: python communicate.py
python communicate.py            # detecta los puertos; si hay un único ESP32 lo usa directo
python communicate.py COM11      # forzar un puerto
python communicate.py --listar   # solo listar puertos
python visualizador.py           # en otra terminal  (opciones: --ventana 10 --fps 30)
```

Para detectar el ESP32, `communicate.py` busca el VID USB de los conversores típicos (CP210x, CH340/CH9102,
FTDI, Espressif nativo). Si hay varios puertos, aparece un menú numerado (Enter = el primero, `r` = refrescar).
Los mensajes de texto del ESP32 (arranque, ganancias, errores) se muestran como `[ESP32] ...`.

Requiere **pyserial**. El paquete `serial` de PyPI es otro y rompe el script (ya corregido en `pyproject.toml`).

## Lazo de control a periodo fijo

`TS_CONTROL_US = 4000` en `mainSystem.ino` (250 Hz). En cada tick, en este orden:

1. se leen los sensores (AS5600 + MPU6050)
2. corre el PID con `dt = Ts` constante
3. se envía un paquete de telemetría con el `micros()` del tick

Así cada fila del CSV es exactamente la muestra que usó el controlador y el PWM que aplicó, y la
telemetría queda a la misma tasa que el control (`TELEMETRIA_CADA_N_TICKS` para diezmar). Los ticks no
acumulan deriva (siguiente = anterior + Ts); si una iteración tarda más de un periodo se cuenta un overrun.

Se eligió 4 ms porque el PID de v4 corría en la práctica a ~3.3 ms (con eso se sintonizó) y deja margen para
el I2C. **Antes de bajarlo, manda `I`**: muestra el tiempo de ejecución máximo, el jitter y los overruns
desde el último `I`. Si `exec max` queda bien por debajo de 2 ms, se puede probar `TS_CONTROL_US = 2000`
(500 Hz).

El filtro del gyro del término derivativo ahora se define por su constante de tiempo (`TAU_GYRO_S = 1.35 ms`,
equivalente al `alpha = 0.71` de v4 a ~3.3 ms), así que no cambia si se cambia Ts.

## Telemetría

Paquete binario de 69 bytes por tick (`SensorDataPacket` en `syncMenu.h` ↔ `FORMATO_PAQUETE` en
`communicate.py`; un `static_assert` avisa si el tamaño cambia). Columnas del CSV:

`Timestamp_us, PWM_Porcentaje, Angulo_Grados, Acc_X..Z, Gyr_X..Z, Referencia, Tau_cmd, Tau_aplicado,
MRAC_kx1, MRAC_kx2, MRAC_kr, MRAC_mgl, Controlador, Estado`

- `Tau_cmd` [N·m]: torque que pide la ley de control (PID o H∞, + gravedad) **antes** de saturar. NaN sin control activo.
- `Tau_aplicado` [N·m]: torque que da el modelo del motor con el PWM **realmente aplicado** (ya saturado y
  con zona muerta). También se llena en rampas y en modo manual.
- `MRAC_kx1`, `MRAC_kx2`, `MRAC_kr`, `MRAC_mgl` (= mgl + J·th [N·m]): parámetros del MRAC; NaN si el controlador
  no es `C6`/`C7`. `Controlador`: el `n` de `C<n>` activo. `communicate.py` sigue leyendo el paquete de 52 bytes
  (v5–v8) y deja estas columnas en NaN.

`visualizador.py` dibuja ambos junto a mgl·sinθ y las líneas ±TORQUE_SAT, así se ve cuándo satura el
actuador. Usa eje de tiempo relativo y *blitting*: ~16 ms por cuadro frente a ~85 ms redibujando la figura
completa. Lee también los CSV antiguos (sin columnas de torque).

## Comandos

| Comando | Acción |
|---|---|
| `P<ang>[,<pwm>]` | Control (PID o H∞ según `C`) a `ang` grados (−55 a 180) con PWM máximo `pwm`% (Ej: `P90,50`) |
| `C[n]` | Controlador: `C` lista, `C0` PID, `C1` H∞ `skst`, `C2` H∞ `skst2`, `C3` H∞ `retardo`, `C4` H∞ `rapido`, `C5` LQR, `C6` MRAC, `C7` MRAC con σ. Se puede cambiar con el lazo activo (`C6` ↔ `C7` conserva lo aprendido) |
| `M<wm>,<zm>` | MRAC: modelo de referencia (Ej: `M2.5,0.9`). Vuelve a los parámetros nominales |
| `N<gx>,<gr>,<gth>` | MRAC: hiperparámetros Γ (Ej: `N10,10,50`). No borra lo aprendido |
| `Y<sigma>` | MRAC: modificación σ que usa `C7` (Ej: `Y0.001`; por defecto 1e-3). No borra lo aprendido |
| `X` | MRAC: olvidar lo aprendido (parámetros a los valores nominales) |
| `L<k1>,<k2>` | Ganancias del LQR en N·m/rad y N·m·s/rad (Ej: `L0.02865,0.005017`) |
| `K<kp>,<ki>,<kd>` | Cambiar las ganancias del PID (Ej: `K60,45,40`) |
| `G` | Ver el controlador activo, las ganancias y el prefiltro |
| `W[tau]` | Prefiltro de referencia: `W` auto (PID: Kp/Ki, `skst`: sin prefiltro, `rapido`: 0.5 s de 2º orden, otros H∞ y LQR: 0.5 s), `W0` apagado, `W1.5` manual en segundos (el orden lo fija el controlador) |
| `I` | Tiempos del lazo: Ts, ejecución último/máx, jitter, overruns (y los reinicia) |
| `F<a1>,...,<an>,<t_ms>` | Secuencia de referencias, `t_ms` por cada una (máx. 20) |
| `R` / `D` / `T` `<paso>,<t_ms>[,<max>]` | Rampa ascendente / descendente / sube y baja |
| `H<pwm>` / `A<pwm>` | Manual horario / antihorario |
| `S` / `E` | Stop suave (coast) / Paro de emergencia (freno) |
| `Z` | Recalibrar ceros con el sistema en reposo |

### Ensayo + simulación de la misma corrida (`ensayo_simulado.py`)

`communicate.py` abre un puerto de comandos local (`127.0.0.1:8765`, `--puerto-cmd 0` lo apaga) para que otros
scripts manden comandos mientras él tiene el puerto serie. Con `communicate.py` abierto, en otra terminal:

```bash
cd firmware/v9/python
python ensayo_simulado.py --ctrl 2 --ref 70 --t 15                     # S, Z, C2, W, F70,15000, S
python ensayo_simulado.py --ctrl 2 --perfil 50,30,70,40,80 --t-ref 10  # ... F50,30,70,40,80,10000
python ensayo_simulado.py --csv ../telemetria/experimentos/<csv>       # solo simular y graficar un CSV ya grabado
```

Calibra el cero (pide dejar el péndulo colgando quieto; `--sin-z` lo salta), corre el ensayo, toma el CSV de
experimento y simula la misma corrida (mismo ángulo inicial, misma referencia, mismo controlador, prefiltro y
anti-windup del firmware) con el modelo no lineal: motor de `--lag` s, fricción `--fric`, `--mgl-real`, sin
reversa. Grafica θ, τ pedido y la diferencia medido − simulado (PNG `<csv>_vs_sim.png`) y compara sobrepico y
asentamiento de cada escalón. Simula `C0`–`C4`; con LQR/MRAC solo grafica los datos.

Comandos locales de `communicate.py` (empiezan por `!`, los resuelve el PC):

| Comando | Acción |
|---|---|
| `!PRUEBAS [a1,..,an,t_ms]` | Batería de pruebas de controladores (ver abajo). Por defecto `50,30,70,40,80,120,90,50` con 10 s cada una |
| `!T2V [p,t,max]` | Ensayo Torque2Voltage (escalones de PWM), luego `analisis/actualizar_torque2voltage.py` |

### Batería de pruebas (`!PRUEBAS`)

Corre la misma secuencia con cada controlador, de a uno, y guarda un CSV por prueba:

1. Pregunta el controlador (`0`–`7` o `C6`; Enter = el siguiente al de la prueba anterior, `q` = terminar).
2. Manda `S` y pide **calibrar el cero**: dejar el péndulo colgando quieto y Enter (manda `Z`; `s` = saltar).
3. Manda `C<n>` y la secuencia `F`. El CSV se cierra solo cuando termina la secuencia (el estado de la
   telemetría vuelve a 0). Después manda `S` y vuelve al paso 1.

Durante una prueba, `S`, `E` o `q` la abortan: su CSV queda como `*_abortada.csv` y el análisis lo ignora.
Los CSV van a `telemetria/experimentos/pruebas_<fecha>/prueba_C<n>_<nombre>_<nn>_<fecha>.csv`. Cada prueba
arranca desde reposo, así que el MRAC empieza siempre con los parámetros nominales.

```
python analisis/analizar_pruebas.py                  # la carpeta pruebas_* más reciente
python analisis/analizar_pruebas.py <carpeta> --banda 1
```

En cada escalón mide el sobrepico, el tiempo de subida (10–90 %), el tiempo de establecimiento (banda ±2°)
y el error estacionario (últimos 2 s). Por prueba calcula RMS, IAE, el % del tiempo con el torque saturado
(`Tau_cmd` fuera de [0, TORQUE_SAT]) y el chatter del PWM. Imprime la tabla y guarda en `<carpeta>/analisis/`:
`resumen.csv`, `pasos.csv`, `respuesta.png` (ángulo, error y PWM superpuestos), `metricas.png` (barras por
controlador), `pasos.png` (sobrepico y establecimiento por escalón) y `mrac.png` (si hubo `C6`/`C7`). Cada
controlador tiene siempre el mismo color, y si se repite uno, la repetición se dibuja con otro trazo.

## Contraste del modelo no lineal con un ensayo `T`

`T<paso>,<t_ms>[,<max>]` (Ej: `T5,10000,60`) sube el PWM en escalones hasta `max` y vuelve a bajar, en lazo
abierto. `communicate.py` lo guarda como `rampa_ascdesc_<nn>_<fecha>.csv`. Después:

```
python analisis/contrastar_modelo_rampa.py                 # el rampa_ascdesc completo más reciente
python analisis/contrastar_modelo_rampa.py <csv> --guardar # PNG completo + PDF medido vs modelo (_dinamico, _sin_tau_m)
```

- **Modelo actual:** el del firmware (lee `_J`, `_mgl`, `PLANTA_B_OVER_J`, `_kTorque`, `_vDeadZone` y
  `_plantVoltage` de `plantController.cpp`) más el motor del H∞ (τm = 50 ms, retardo de 8 ms; `--tau-m`,
  `--retardo`). No tiene Coulomb. Se simula con el PWM registrado y se compara con el ángulo medido.
- **Histéresis:** en cada nivel de PWM compara el ángulo estacionario de subida y de bajada. El punto medio
  estima el torque del motor y la mitad de la diferencia, la fricción seca Tc.
- **Modelo ajustado:** recta K, V_DZ por esos puntos medios más Tc, simulado igual. Sirve para ver qué parte
  del error es el mapa del motor y qué parte es la fricción; no es una identificación independiente,
  porque usa el mismo ensayo.
- **Figura:** ángulo y error en el tiempo, equilibrio por escalón (▲ subida, ▽ bajada) contra las curvas
  de los modelos, y el mapa τ(V). Si el modelo pide más torque que mgl, se pasa de 90° y "da la vuelta":
  el script lo marca y deja de comparar desde ahí. Abajo, una **tabla** con mgl, b, Tc, τm, K, V_DZ, K/mgl,
  TORQUE_SAT y errores de ángulo de cada modelo, junto a los valores del diseño H∞ (`hinf_skst_rapido_exportar.m`).
- **Modelos:** actual (firmware); estático (K, V_DZ y Tc de la histéresis); dinámico (además b y τm ajustados a
  toda la señal); sin τm (solo b, con τm = 0).
- **mgl:** el ensayo `T` solo fija K/mgl (en equilibrio sin θ = K/mgl·(V − V_DZ) ± Tc/mgl), así que no separa
  mgl de K. Los modelos dinámicos usan el mgl del firmware; `--mgl <valor>` usa otro y escala K y Tc para mantener
  el equilibrio medido. `--libre [CSV]` lo saca de un ensayo de oscilación libre (motor apagado; la frecuencia da
  mgl/J con J geométrico). El de `telemetria/ensayos/` es antiguo: no usarlo sin repetirlo.
  `--sin-dinamico` salta el ajuste de b y τm (unos 30 s).
- **`--actualizar`:** escribe K_TORQUE y V_DZ del modelo ajustado en `plantController.cpp` y en las copias de
  `visualizador.py`, `visualizar_experimento.py`, `simular_pid.py` y `analizar_pruebas.py`. Usa las mismas
  funciones que `actualizar_torque2voltage.py`, muestra el diff y pide confirmación (`--si` no pregunta).
  No escribe si hay menos de 4 niveles con subida y bajada o si el RMSE de la recta pasa de 0.6 mN·m
  (`--forzar` lo salta). Tc no se escribe porque el firmware no compensa fricción. Después hay que recompilar y flashear.
- A diferencia de `!T2V` + `actualizar_torque2voltage.py`, que ajusta solo con la subida y deja la fricción
  dentro de K y V_DZ, este ajuste usa el punto medio entre subida y bajada y separa la fricción en Tc.

Con el ensayo de noviembre (`modelCharacterization/rampa_ascdesc_01_2026-11-06_11-54-06.csv`, otro mapa del
motor) da Tc ≈ 0.74 mN·m, un 7 % de mgl y unas 7 veces el Coulomb que se usaba en las simulaciones (0.1 mN·m).
Hace falta repetir el ensayo con el hardware actual para sacar conclusiones del modelo vigente.

## H∞ SKST (C1)

Diseño: `Hinf_SKST.m` (MATLAB Drive, `Aeropendulum/Hinf/theOldWay`), `designMode = 'inputDist'`.

```
tau = mgl·sin θ + tau_c        ->  la planta que ve K es G = 1/(J s² + b s)  (sin resorte virtual, k0 = 0)
min ||T_[r; di] -> [W1 e; W2 u; W3 y]||∞      di = perturbación de torque a la entrada, Wd = 0.15·mgl
W1 = (s/3 + 1.2)/(s + 0.012)    W2 = 20° / margen de torque a 50°    W3 = wI = (0.045 s + 0.16)/(0.018 s + 1)
```

- Versión actual: `Hinf_SKST.m` del 2026-12-12 03:45 (`r_step = 20°`, **sin prefiltro**: 1 grado de libertad,
  la referencia entra directo al lazo, igual que con `W0`).
- γ = 0.696. Con la planta real: MG 43.6 dB, MF 52.2° @ 3.2 rad/s, Ms = 1.31 (MATLAB). MF con 50 ms de retardo
  del motor: 44°.
- K(s) de orden 4, polos en −547, −55.5, −9.8 y −0.012 rad/s. El de −547 (> 500 rad/s, cerca de Nyquist) se
  residualiza (sumado a D). Queda modo lento −0.012 rad/s (con anti-windup) + parte rápida de orden 2:
  `K(s) = 0.0146 + 0.00274/(s + 0.012) + K_f(s)`.
- **Sin prefiltro**, `tauPrefiltro = 0`: con `W` auto tampoco se filtra la referencia para este juego.
- **Sobrepico propio del diseño:** la acción integral deja ceros lentos en T (−1.3 ± 0.47j). Con la planta
  perfecta el escalón lineal da **26.6 % de sobrepico** y ts = 2.37 s (MATLAB). `simular_hinf.py --juego skst --w 0
  --fric 0 --lag 0` da lo mismo (25 %, 2.36 s). Con 50 ms de motor y fricción de 0.3 mN·m: 9–30 % según el escalón.
- Regenerar (si se cambian los pesos en `Hinf_SKST.m`, copiarlos también en `hinf_skst_exportar.m`):

```bash
cd firmware/v9/python/analisis
"C:/Program Files/MATLAB/R2025b/bin/matlab" -batch "hinf_skst_exportar"   # requiere Robust Control Toolbox
uv run --python 3.12 --with control --with slycot python hinf_coeficientes.py   # reescribe el bloque H∞ de plantController.h
```

Primera prueba sugerida: `C1`, `W0`, `P50,70`, luego `F50,30,70,40,80,10000` (perfil de `Hinf_SKST.m`).

## H∞ rápido (C4)

Alternativa al `skst` para corregir perturbaciones más rápido y sin el sobrepico largo de 1 GDL. Diseño:
`Hinf_SKST_rapido.m` (MATLAB Drive, `Aeropendulum/Hinf/theOldWay`), que parte de
`Hinf_SKST_conflict_copy_Anon_2026_12_12.m` (mgl = 0.0099, k = 0.8–1.2, motor de 50 ms, retardo de 8 ms,
`Wd` = error de feedforward + 0.5 mN·m de fricción). Cambios de pesos:

```
wb1 = 2.5 rad/s (antes 1.4)   W2 x0.6   ->  K más grande cerca del cruce: corrige perturbaciones de torque antes
A1  = 1e-4      (antes 0.01)              ->  modo lento de K en 2e-4 rad/s: casi integrador, sin offset
prefiltro F = 1/(tr s + 1)^2, tr = 0.5 s  ->  2 GDL: quita el sobrepico (ceros lentos de K) sin tocar el rechazo
```

- γ = 1.30 (`Hinf_SKST_conflict_copy_Anon_2026_12_12.m` da 1.27; el `skst` de `C1` es otro diseño, γ = 0.696). MF 52.7° @ 4.6 rad/s con la planta de diseño, 40° con
  50 ms de motor. `K(s) = 0.00405 + 0.00477/(s + 0.0002) + K_f(s)`, polos de K_f en −375 y −20.2 ± 8.9j. El modo
  de −9e8 rad/s que deja `hinfsyn` se residualiza.
- `tr` sale del barrido de `Hinf_SKST_rapido.m`: es el menor `tr` con el que ningún escalón del perfil satura
  (modelo lineal) y la familia no lineal queda con sobrepico < 5°. Más allá de W2 x0.6, el escalón de 20° sin
  prefiltro ya pide más torque del disponible.
- Resultado esperado de `Hinf_SKST_rapido.m` (prototipo en Python del mismo script, Ts = 1 ms, perfil `50 30 70 40 80 120 90 50`): sobrepico máx. ~4° y ts ~3.6 s en
  las tres plantas (antes 21° y 5.4 s), sin saturar.
- **`hinf_skst_rapido_K.json` se generó con python-control** (mismo diseño; no había MATLAB a mano). Para usar el
  K de MATLAB: `matlab -batch "hinf_skst_rapido_exportar"` y regenerar los coeficientes (ver abajo). Si
  `Hinf_SKST_rapido.m` elige otro `tr`, ponerlo en `tr_ref` del exportador.
- Al regenerar con `hinf_coeficientes.py` también se vuelven a sintetizar `dido` y `retardo` (cambian en el 7º
  dígito). Por eso el juego `rapido` se agregó al bloque generado sin reescribir los otros tres.

Simulación con `simular_hinf.py` (Ts = 4 ms, motor de 50 ms, fricción de 0.3 mN·m, sin reversa, prefiltro auto),
escalones del perfil `50 30 70 40 80 120 90 50`. Sobrepico máximo entre los 7 escalones:

| mgl de la planta | `skst` (C1) | `rapido` (C4) | PID 27/27/7.5 (C0) |
|---|---|---|---|
| 0.0107 (nominal del simulador) | 45 % | 2.4 % | 0.3 % |
| 0.0086 (−20 %) | 94 % | 21 % | 4 % |
| 0.0128 (+20 %) | 124 % | 4.3 % | 0.1 % |

- `rapido` es mucho mejor que `skst`, pero **en este simulador no le gana al PID**. Cuando el feedforward se queda
  corto (mgl real −20 %), su acción integral equivale a Ki ≈ 0.005 N·m/(rad·s), contra 0.012 del PID, y la
  corrige más lento. En subidas también queda hasta ~1° de error a los 10 s por la fricción de Coulomb.
- Próximo paso si se quiere mejorar: subir `Wd` (más peso a la perturbación de entrada) para reforzar el modo
  lento, o reducir el error del mapa PWM → torque.

```bash
cd firmware/v9/python/analisis
"C:/Program Files/MATLAB/R2025b/bin/matlab" -batch "hinf_skst_rapido_exportar"
uv run --python 3.12 --with control --with slycot python hinf_coeficientes.py
python simular_hinf.py --juego skst --juego rapido --pasos 50:30 30:70 70:40 40:80 80:120 120:90 90:50 --reversa 0
```

Primera prueba sugerida: `C4`, `W` (auto: 0.5 s de 2º orden), `P50,70`, luego `F50,30,70,40,80,120,90,50,10000`
y comparar con `C1` y `C0` en la misma secuencia.

## H∞ skst2 (C2)

Misma estructura que `skst` (`Hinf_SKST.m`, `designMode = 'inputDist'`, 1 planta generalizada con `r` y `d_i`, sin
resorte virtual), **solo cambian los números de los pesos**. Sale de `python/analisis/barrido_hinf_skst.py`, que
reconstruye la planta generalizada de `hinf_skst_exportar.m` en python-control, barre los pesos y evalúa cada K
ya reducido y discretizado como en el firmware. Reemplaza a `dido` en `C2`.

```
                 skst (C1)        skst2 (C2)
wb1              1.2 rad/s        3.5 rad/s     W1 = (s/3 + wb1)/(s + 0.01 wb1): S chica hasta más arriba
Wd               0.15 mgl         0.30 mgl      perturbación de torque a la entrada (= error de feedforward)
W3: tauU         0.045 s          0.3 s         W3 = (tauU s + 0.16)/((tauU/r_inf) s + 1)
W3: r_inf        2.5              1.2
prefiltro        no               1/(0.5 s + 1) (W auto)
```

Por qué: `C1` tiene poca acción integral (Ki ≈ 0.0027 N·m/(rad·s), contra 0.0121 del PID) y poca rigidez
estática (K(0) sin el modo lento = 0.0035 N·m/rad, contra 0.0121). Un error de mgl del 10 % lo hace caer ~9° y
tarda ~20 s en corregirlo. Subir `Wd` y `wb1` refuerza el integrador pero se come la MF. En el barrido, `r0` y
`r_inf` casi no cambian nada (W3 no estaba activa); **subir `tauU`** (incertidumbre de 100 % desde ~3 rad/s, para
cubrir motor, fricción y zona muerta) hace que el H∞ ponga adelanto de fase en el cruce y **recupera la MF**, que
se puede gastar en más `Wd`.

- γ = 1.47 (no cumple los pesos con holgura; los márgenes reales están bien). MF 55.1° @ 5.2 rad/s con la planta de
  diseño, 41° con 50 ms de motor (39° con 6 ms extra de ZOH + cómputo), MG 12.5 dB.
- `K(s) = 0.0337 + 0.00745/(s + 0.035) + K_f(s)`, polos de K_f en −12.6 y −4.97. El polo de −6e8 de `hinfsyn` se
  residualiza. Ki ≈ 0.0075 (2.7 × `C1`).
- Barrido (`simular_hinf` con motor de 50 ms y fricción): error de mgl de −10 % en reposo a 50° → caída 4.7° y
  corrección en 3.5 s (`C1`: 8.7° y ~20 s; PID: 2.7° y 3.5 s).
- Perfil `50 30 70 40 80 120 90 50`, sin reversa, prefiltro auto, sobrepico máximo / asentamiento 2 % máximo:

| mgl de la planta | `skst` (C1) | `skst2` (C2) | `rapido` (C4) | PID 27/27/7.5 (C0) |
|---|---|---|---|---|
| 0.0107 (nominal) | 45 % / 5.4 s | 7.2 % / 4.5 s | 2.4 % / >10 s | 0.3 % / 2.8 s |
| 0.0086 (−20 %) | 90 % / >10 s | 31 % / >10 s | 21 % / >10 s | 3.9 % / 7.3 s |
| 0.0128 (+20 %) | 122 % / >10 s | 28 % / 9.2 s | 3.9 % / >10 s | 0 % / 3.0 s |

  Mucho mejor que `C1` en todo. Contra `rapido` es más rápido en nominal, pero con mgl ±20 % y sin reversa
  `rapido` (prefiltro de 2º orden) sobrepasa menos. Ningún H∞ le gana al PID en este simulador.

```bash
cd firmware/v9/python/analisis
uv run --no-project --python 3.12 --with control --with slycot --with matplotlib --with scipy python barrido_hinf_skst.py --wb 2.5 3.5 --wd 1 2 --tauu 0.045 0.3
uv run --no-project --python 3.12 --with control --with slycot --with matplotlib --with scipy python barrido_hinf_skst.py --wb 3.5 --wd 2 --tauu 0.3 --rinf 1.2 --exportar hinf_skst2_K.json --tr 0.5
uv run --no-project --python 3.12 --with control --with slycot --with scipy python hinf_coeficientes.py
```

Primera prueba sugerida: `C2`, `W` (auto: 0.5 s), `P50,70`, luego `F50,30,70,40,80,120,90,50,10000` y comparar
con `C1`, `C4` y `C0`.

## Recalibración de mgl

`_mgl` del firmware = **0.0099 N·m** (el geométrico `(m1 l1 − m2 l2) g` es 0.0107). Se recalibró una vez, en
lazo cerrado con `C1`, después del `!T2V` de las 03:11 (`_kTorque` = 0.004789): en reposo, entre 24° y 130°,
el controlador pedía `tau_cmd ≈ 0.93 · 0.0107·sinθ` (`registro_datos_2026-12-12_03-18-14.csv`, residuo < 0.25 mN·m).

Por qué quedaba error justo después de un `!T2V`:

- **El `!T2V` no puede detectar un error de mgl.** Usa `mgl·sin θ_ss` como referencia de torque, así que
  cualquier error de mgl se mete en `_kTorque`. La compensación solo depende de `mgl / k`, y eso queda bien
  justo después del ensayo. Lo que sobra después tiene que ser algo que cambió entre el ensayo y la prueba.
  `actualizar_torque2voltage.py` lee `_mgl` del firmware: un `!T2V` nuevo ajusta k contra 0.0099 y sigue siendo
  consistente.
- **El mapa viejo sí estaba mal** (k = 3.75 de nov-29 contra 4.7–4.8 medido hoy, ~25 %). Eso es lo que el `!T2V`
  corrigió: el registro de las 02:57 (todavía con el mapa viejo) cae exactamente sobre la curva del `!T2V`.
- **Fricción estática en el pivote: banda de al menos ±0.5 mN·m.** A 75.8° el brazo se queda quieto 5 s
  mientras el torque pedido baja 1.06 mN·m. Con 4–10 mN·m de gravedad son ±5–12 %. El `!T2V` (escalones que
  solo suben) cae en un lado de la banda, y los reposos en lazo cerrado caen en cualquier punto de ella: el
  modo integral del H∞ (2.2 mN·m/(rad·s)) es demasiado débil para atravesarla. La k efectiva en reposo
  (`mgl·sinθ / (V − V_DZ)`) varió entre 4.4 y 5.3 mN·m/V a lo largo de la noche.
- Además el motor deriva unos pocos % entre ensayos (03:05 → 03:11: 4.74 → 4.79), por temperatura o fuente.

Consecuencias: el 0.93 es una corrección promedio y no quita la fricción, que solo puede compensar el
integrador del controlador (ver el rediseño de W2/`wb1` y `Wd` con fricción). Para un `!T2V` más fiel conviene
una rampa que **suba y baje** (`T`) y promediar las dos ramas: así se cancela la fricción de Coulomb en el mapa.
Los scripts de Python (`visualizador.py`, `simular_*.py`) siguen con `MGL = 0.0107` (el valor geométrico).

## MRAC con compensación de gravedad (C6)

Diseño y simulaciones en MATLAB Drive, carpeta `Aeropendulum/MRAC` (`mrac_params.m`, `mrac_aero.m`,
`mrac_sim.m`, `mrac_barrido_gamma.m`, Simulink `MRAC_AeropendulumNL.slx`). Usa la misma planta e
incertidumbre que el H∞ (`Hinf_SKST_conflict_copy_Anon_2026_12_12.m`): mgl = 0.0099 N·m, motor con
ganancia k = 0.8–1.2, constante de tiempo de 50 ms y retardo de 8 ms.

```
tau = J·v + mgl·sin θ                                 compensación de gravedad (como el H∞ y el LQR)
v   = kx1·θ + kx2·θ' + kr·r + th·sin θ                [rad/s²]
xm' = Am·xm + Bm·r,   Am = [0 1; −wm² −2·zm·wm],  Bm = [0; wm²]      modelo de referencia
s   = PB1·(θ − xm) + PB2·(θ' − xm')                   PB = P·[0; 1],  Am'·P + P·Am = −diag(10, 1)

si el torque NO satura (anti-windup: si satura se congela todo):
  kx1 -= Ts·Γx·θ·s     kx2 -= Ts·Γx·θ'·s     kr -= Ts·Γr·r·s     th -= Ts·Γθ·sin θ·s
```

- `th` arranca en 0: la gravedad ya la cancela `mgl·sin θ`, y `th` solo aprende lo que falta (p. ej. si el
  motor da un 20 % menos de torque que el modelo). `G` muestra `mgl estimado = mgl + J·th`.
- Valores por defecto (`mainSystem.ino`): **wm = 2.5 rad/s, zm = 0.9, Γx = Γr = 10, Γθ = 50**. Parámetros
  iniciales `kx = (−wm², −2·zm·wm)`, `kr = wm²`, `th = 0`.
- Las Γ salen de `mrac_barrido_gamma.m`, que recorre 64 combinaciones en los tres casos del H∞ con encoder de
  0.088°, ruido de gyro de 0.01 rad/s (medido en reposo) y el perfil `50 30 70 40 80 120 90 50` (10 s cada
  uno). Las Γ elegidas son las de menor error máximo entre las que no hacen temblar el torque. Con Ts = 4 ms,
  el error θ − θm queda en 0.29 / 0.64 / 0.46° RMS (nominal / k = 0.8 / k = 1.2) y 3.2° de máximo. Γθ ≥ 500
  sigue mejor al nominal, pero hace temblar el torque y con k ≠ 1 llega a 10° de error. Sin adaptar (Γ = 0)
  el caso k = 0.8 se cae.
- **Sin prefiltro** (`W` auto = 0): el modelo de referencia ya suaviza los escalones.
- Al arrancar desde reposo (`P`/`F`) o al pasar a `C6`, el modelo de referencia parte de (θ, θ') actuales y
  los parámetros vuelven a los nominales. Al cambiar de referencia con el lazo activo, lo aprendido se
  mantiene. `X` lo borra a mano.
- Cotas de seguridad (`MRAC_FACTOR_COTA` en `plantController.cpp`): |kx1|, |kr| ≤ 4·wm², |kx2| ≤ 4·(2·zm·wm + b/J),
  |J·th| ≤ mgl. En las simulaciones los parámetros quedan muy por dentro.

Primera prueba sugerida: `C6`, `P50,70` y esperar unos segundos. Después `F50,30,70,40,80,120,90,50,10000`
(el perfil de la simulación) y comparar con `C1`, `C4` (H∞ rápido) y `C5` (LQR). Para afinar en caliente, `N5,5,100` (más suave) o
`N20,20,50` (más rápido). `G` muestra los parámetros aprendidos.

## Modificación σ (C7)

`C7` es el mismo MRAC con una fuga hacia los valores nominales `p0` en cada ley de adaptación:

```
p' = −Γ·( señal·s + σ·(p − p0) )        p0 = (−wm², −2·zm·wm, wm², 0)  (los de X / resetMRACGains)
```

**Por qué hace falta.** Con el péndulo quieto, `s` y el regresor `θ'` llevan el mismo ruido del gyro, así
que `E[θ'·s] = PB2·var(gyro) ≠ 0` y el MRAC puro hace bajar `kx2` en línea recta, sin límite:

```
kx2' ≈ −Γx·PB2·var(gyro)  = −10 · 0.289 · 0.04²  ≈ −0.28 por minuto   (gyro con el motor encendido)
```

El ruido del gyro sale de la telemetría: 0.01 rad/s en reposo y 0.02–0.045 rad/s con el motor encendido. En
`mrac_deriva_sigma.m` (MATLAB Drive), con k = 0.8 y 60° sostenidos durante 15 min, `kx2` va de −5.4 a −9.1 sin σ
y se queda en −5.0 con σ = 1e-3. A la larga, sin σ, `kx2` llegaría a la cota de seguridad y metería cada
vez más ruido en el torque.

**Elección de σ.** La fuga impide que los parámetros lleguen del todo al ideal (sesgo):

| σ | `kx2` a los 15 min (quieto) | RMS del perfil (peor caso) | máx |
|---|---|---|---|
| 0 (`C6`) | −9.1 (deriva) | 0.64° | 3.2° |
| **1e-3 (por defecto)** | −5.0 | 0.62° | 3.4° |
| 3e-3 | −4.7 | 0.76° | 3.6° |
| 1e-2 | −4.6 | 1.48° | 4.4° (Θ no llega a aprender la gravedad) |

- Se congela con el anti-windup igual que el resto de la adaptación.
- `C6` ↔ `C7` con el lazo activo **no** reinicia los parámetros ni el modelo de referencia: solo cambia la ley.
- `Y<sigma>` cambia σ en caliente (`Y0` = igual que `C6`).

**Ensayo para ver la deriva** (todo en una captura de `communicate.py`): `C6`, `P60`, esperar 10–15 min quieto,
`C7`, otros 10 min. Después:

```
python python/analisis/graficar_mrac.py --guardar          # último registro de telemetria/registros
```

Grafica el ángulo y `kx1`, `kx2`, `kr`, `mgl estimado` contra el tiempo, con el fondo coloreado según el controlador
activo (naranja `C6`, azul `C7`). En cada tramo ajusta una recta a `kx2` (últimos 5 min) y la compara con
la deriva teórica calculada con el ruido del gyro medido en ese tramo. En una captura simulada de
10 + 10 min: `C6` −0.28 por minuto (teórica −0.28) y `C7` +0.02 por minuto. Con varios CSV los superpone (por ejemplo, un ensayo largo
solo con `C6` y otro solo con `C7`). Si se cambiaron Γx, wm o zm, usar `--gamma-x`, `--wm` y `--zm`.
La deriva real debería salir algo menor que la teórica, porque el firmware filtra el gyro (mediana + EMA) y
la varianza del gyro crudo es una cota alta.

## Cambios respecto a v8

- **H∞ `rapido` como `C4`** (ver [H∞ rápido (C4)](#h-rápido-c4)): juego nuevo en `HINF_JUEGOS`,
  `hinf_skst_rapido_exportar.m` + `hinf_skst_rapido_K.json`, entrada en `JUEGOS` de `hinf_coeficientes.py`.
  **Numeración:** LQR `C4` → `C5`, MRAC `C5` → `C6` (`CTRL_TIPO_LQR = HINF_NUM_JUEGOS + 1`).
- `C6` (antes `C5`) es el **MRAC con compensación de gravedad** de MATLAB Drive (`Aeropendulum/MRAC`), en vez del MRAC directo de
  v8. Diferencias con el de v8:
  - Aprende un término de gravedad (`th·sin θ`) además de `kx` y `kr`.
  - Los parámetros están en unidades de aceleración (τ = J·v), con las mismas Γ que en la simulación.
  - El modelo de referencia es `wm = 2.5`, `zm = 0.9`, con `Q = diag(10, 1)` (antes `wn = 4`, `ζ = 1`).
  - La adaptación se congela cuando el torque satura. La modificación σ pasa a un controlador aparte, `C7`.
- **`C7` = MRAC con modificación σ** (ver [Modificación σ (C7)](#modificación-σ-c7)): fuga hacia los valores
  nominales, multiplicada por Γ como en `mrac_sim.m` (en v8 estaba siempre activa, σ = 0.05 sin Γ: una
  fuga de 0.05/s, la misma para todos los parámetros). Comando `Y<sigma>` (por defecto 1e-3). `C6` ↔ `C7` conserva lo aprendido.
- Comandos: `M<wm>,<zm>` (igual que antes), `N<gx>,<gr>,<gth>` (antes `N<gx1>,<gx2>,<gr>[,<sigma>]`), `Y<sigma>` y `X`
  sin argumentos (antes también `X<kx1_0>,<kx2_0>,<kr_0>`).
- `communicate.py` muestra `C4` H∞ `rapido`, `C5` LQR, `C6` MRAC, `C7` MRAC σ y los comandos `M`, `N`, `Y`, `X` en el menú.
- **Telemetría: paquete de 69 bytes** (antes 52) con `kx1`, `kx2`, `kr`, `mgl` estimado y el controlador activo.
  `communicate.py` detecta solo el formato y sigue leyendo firmware anterior. Nuevo `python/analisis/graficar_mrac.py`.
- **`!PRUEBAS`** en `communicate.py`: batería de pruebas de todos los controladores (elegir → calibrar el cero →
  secuencia → CSV por prueba) y `python/analisis/analizar_pruebas.py` para compararlos
  (ver [Batería de pruebas](#batería-de-pruebas-pruebas)). No cambia el firmware.
- `python/analisis/contrastar_modelo_rampa.py`: modelo no lineal actual vs ensayo `T` (ver
  [Contraste del modelo](#contraste-del-modelo-no-lineal-con-un-ensayo-t)).
- Los coeficientes H∞ viven en `plantController.h` (antes `hinfCoeffs.h`), entre los marcadores `// >>> HINF GENERADO` y
  `// <<< HINF GENERADO`. `hinf_coeficientes.py` reescribe solo ese bloque y `simular_hinf.py` lo lee de ahí
  (antes seguían apuntando a `hinfCoeffs.h`, que ya no existía).


## Historial: cambios de v8 respecto a v7

- H∞ `skst` (`Hinf_SKST.m`) como **`C1`**; `dido` → `C2`, `retardo` → `C3`, LQR → `C4`.
- `HinfCoeffs` tiene un campo nuevo `ordenPrefiltro` (1 o 2). El prefiltro de referencia es de 2º orden cuando el
  juego H∞ activo lo pide; al cambiar de controlador con el lazo activo la referencia filtrada sigue sin salto.
- `G` muestra el orden del prefiltro.
- `hinf_coeficientes.py` lee el K del juego `skst` de `hinf_skst_K.json` (MATLAB) y sintetiza los otros dos;
  `simular_hinf.py` entiende el campo nuevo y simula el prefiltro de 2º orden.
- Telemetría: **sin cambios** (mismo paquete de 52 bytes).
- **Timeout de I2C de 2 ms** (antes el de defecto del ESP32, 50 ms). Con el motor en marcha el ruido traba el
  bus: en los registros de v7 había huecos de **exactamente 12–13 paquetes (~50 ms)**, ~30 por cada 1000
  muestras con motor y ~0.2 sin motor, con un overrun del lazo en cada uno (el ESP32 se quedaba esperando el
  I2C, **sin controlar** durante 50 ms). Ahora una lectura fallida del AS5600 mantiene el ángulo anterior y se
  cuenta: `I` muestra `errores I2C: AS5600=… MPU=…`.
- **Lectura directa del MPU6050** (`plantStatus::_leerMPU`, 1 transacción de 14 bytes) en vez de
  `mpu.getEvent()`. La librería de Adafruit no revisa si la lectura I2C falló y arma accel/gyro con un buffer
  sin inicializar: con el motor en marcha llegaba **gyro basura al PID/LQR** (probable origen de los picos que
  v7 filtra con la mediana). Además leía los registros de rango en cada llamada (3 transacciones por ciclo).
  Ahora si falla se mantienen los valores anteriores y se cuenta.
- **Plausibilidad del gyro**: a veces la lectura I2C se completa pero con bytes corruptos (`gz` salta de −1.1 a
  −0.02 rad/s un tick, con el ángulo avanzando suave; el PID respondía con saltos de PWM de 39 a 54 %). El brazo
  puede cambiar como mucho ~0.25 rad/s por tick, así que un salto > 0.6 rad/s se descarta (máx. 3 seguidos).
  Probado sobre los registros: elimina todos los picos (166 en el de v7 de las 02:07, 15 en el de v8 de las 02:47)
  y el gyro queda más cerca de la derivada del encoder. `I` muestra `picos gyro descartados`.
- PlatformIO compila con `-DCORE_DEBUG_LEVEL=0` (como el Arduino IDE): con logs, cada NACK del I2C
  (`ESP_ERR_INVALID_STATE`, 259) imprimía `[E][Wire.cpp…]` por el Serial en medio de los paquetes.
- `communicate.py`: los trozos de paquetes rotos (bytes binarios fuera de trama, mismo ruido en la línea serie)
  ya no se imprimen como `[ESP32] ...`; se cuentan en `Rotas:` en la línea de estado.
- El ruido es de hardware: ayudan un capacitor **cerámico de 100 nF** en bornes del motor (no uno grande: con
  PWM a 20 kHz un electrolítico de 100 µF ahí lo carga y descarga el puente H en cada flanco, con picos de
  corriente que exceden lo que aguanta el TB6612; los µF van entre VM y GND del driver), cables de I2C cortos y
  trenzados con GND, pull-ups de 2.2–4.7 kΩ y alimentar el motor aparte del ESP32.

## Controlador LQR

Diseño en `lqr_aero.m` (MATLAB Drive, carpeta Aeropendulum). Con la gravedad compensada la planta es

```
J θ'' + b θ' = v        A = [0 1; 0 −b/J],  B = [0; 1/J],  x = [θ − ref; θ']
K = lqr(A, B, Q, R)     Q = diag(1/(10°)², 1/(2 rad/s)²),  R = 1/(0.005 N·m)²
```

Ley en el firmware (`plantController::LQRcontroller`):

```
tau = mgl·sin θ  +  K1·e  −  K2·θ'          e = ref_filtrada − θ  [rad],  θ' = gyro filtrado [rad/s]
```

- Ganancias por defecto (`LQR_K1_INICIAL`, `LQR_K2_INICIAL` en `mainSystem.ino`): **K1 = 0.02865 N·m/rad,
  K2 = 0.005017 N·m·s/rad**. Polos de lazo cerrado en −6.3 ± 4.9j rad/s. En unidades del PID equivale a
  un PD con Kp = K1/J = 64 y Kd = K2/J = 11.2.
- Si cambias `Q` o `R` en `lqr_aero.m`, copia la nueva `K` con `L<K(1)>,<K(2)>` (en caliente) o en
  `mainSystem.ino` (permanente). Diseño continuo: a Ts = 4 ms la diferencia con `dlqr` es despreciable.
- **Sin integrador**: la fricción de Coulomb y el error en mgl dejan un error pequeño en estado estacionario.
- Prefiltro automático de 0.5 s (`W` para cambiarlo): evita que un escalón grande sature el motor.
- Cambio de controlador con el lazo activo: el LQR no tiene estado, así que al pasar a `C5` (`C4` en v8) el torque
  salta a `K1·e − K2·θ'`. Al salir del LQR hacia el PID o el H∞, ese cambio sí es sin salto (igual que en v6).

Primera prueba sugerida: `C5`, `P50,70`, luego `F40,60,50,30,50,3000`. Compara con `C0` en la misma secuencia.

## Historial: cambios de v7 respecto a v6

- Controlador LQR (`C3` en v7, `C4` en v8) y comando `L<k1>,<k2>`. `G` y `C` lo muestran.
- `CTRL_TIPO_LQR = HINF_NUM_JUEGOS + 1`: si se agregan juegos H∞ en `HINF_JUEGOS`, el número del LQR se corre.
- Python: menú de `communicate.py` con `C3` y `L`.
- Telemetría: **sin cambios** (mismo paquete de 52 bytes).
- **Mediana de 3 en el gyro** (antes del filtro EMA). El MPU6050 da lecturas falsas de una sola muestra
  (p. ej. −4.5 rad/s entre dos de −0.5; 228 saltos > 1 rad/s en `registro_datos_2026-12-02_12-56-45.csv`,
  también aparecen en v6). Con `K2` del LQR cada pico pedía torque negativo y **el motor se invertía un tick al
  55–70 % de PWM**. La mediana los elimina con 1 tick de retardo como máximo. Afecta también al PID (Kd).
- **Sin reversa por defecto** (`PERMITIR_REVERSA = false` en `mainSystem.ino`): el torque pedido se limita a
  ≥ 0, como en el modelo de MATLAB (`tau_min = 0`). Ese límite cuenta como saturación inferior para el
  anti-windup del PID y del H∞ (no integran hacia abajo mientras el motor está en 0). Para bajar, el péndulo cae
  por gravedad; cerca de 180° no hay con qué frenar si se pasa. Con `true` vuelve el comportamiento de v6.
  `C` muestra si la reversa está permitida.

## Controladores H∞ `dido` / `retardo` (C3)

> `dido` era `C2` hasta que lo reemplazó [`skst2`](#h-skst2-c2); se conserva en git y en este texto como
> referencia (es la base de `retardo`). Las tablas de abajo son de cuando estaba cargado.

### Qué es

El controlador de `Hinf_dido.m` (MATLAB): síntesis H∞ con planta generalizada `w = [d_o; d_i]`,
`z = [W1·y_o; W2·u; W3·y]`. La perturbación de entrada `d_i` evita que el controlador cancele los polos poco
amortiguados de la planta, que es lo que hacía oscilar al diseño con `mixsyn` (desarrollo en `Hinf_cancelacion.md`,
junto a `Hinf_dido.m` en MATLAB Drive).

Pesos (iguales a `Hinf_dido.m`): `W1 = (s/2 + 3)/(s + 3e-3)`, `W2 = 1/0.05`, `W3 = (s + 20/1.5)/(0.01 s + 20)`,
`W_di = 0.01 N·m`, `W_do = 1`. Planta de diseño `G = 1/(J s² + b s + k0)` con `k0 = mgl·cos 50°`.

### Implementación

```
tau = mgl·sin θ  +  k0·e  +  K(z)·e          e = ref_filtrada − θ   [rad]
      gravedad      resorte    H∞
      (como el PID) virtual
```

Con la gravedad compensada la planta queda `1/(J s² + b s)`. El resorte virtual `k0·e` la vuelve
`1/(J s² + b s + k0)`, que es exactamente la planta con la que se diseñó K. Así **el lazo lineal es el del
diseño en cualquier ángulo**, no solo en 50° (el `.slx` usaba un feedforward constante `mgl·sin 50°`, que solo
vale cerca de 50°).

K(z) se implementa como (ver `HINF_JUEGOS` en `plantController.h`):

```
uK = D·e + cS·xs + CF·xf
xs ← aS·xs + bS·e      modo lento (polo en −0.003 rad/s, casi integrador)
xf ← AF·xf + BF·e      resto de K, forma modal real
```

- Los modos que `hinfsyn` deja a −1e9 rad/s y el par polo-cero en −2000 rad/s se residualizan (se suman a D).
  El K que queda es de orden 2 (`dido`) o 3 (`retardo`).
- Se discretiza por ZOH con Ts = 4 ms. `HINF_JUEGOS` guarda el Ts usado y el firmware se niega a usar el H∞ si
  `TS_CONTROL_US` es otro (regenerar con `hinf_coeficientes.py`).
- **Anti-windup**: el modo lento no avanza mientras la salida satura en la dirección del error (igual que la
  integral del PID) y se limita a 2.5× el torque disponible.
- **Prefiltro de referencia**: el H∞ es de 1 grado de libertad y `|T|` tiene un pico de 1.11: sin prefiltro el
  sobrepico simulado es de 20–45 %. En modo auto (`W`) el H∞ usa un prefiltro de 0.5 s.
- **Cambio sin salto** (`C` con el lazo activo): el nuevo controlador arranca entregando el mismo torque que el
  anterior en el último ciclo (se carga en la integral del PID o en el modo lento del H∞).
- La medida es solo el ángulo del AS5600 (el H∞ no usa el gyro). Ruido de cuantización: 0.088° × |K(∞)| ≈
  0.08 mN·m (~0.4 % de PWM).

### Juegos de coeficientes

| `C` | Juego | Planta de diseño | γ | MF en el diseño | MF con 50 ms de retardo del motor |
|---|---|---|---|---|---|
| `C1` | `skst` | `Hinf_SKST.m`, ver [H∞ SKST (C1)](#h-skst-c1) | 0.696 | 53.0° @ 3.2 rad/s | 43.9° |
| `C2` | `skst2` | `skst` re-sintonizado, ver [H∞ skst2 (C2)](#h-skst2-c2) | 1.47 | 55.1° @ 5.2 rad/s | 41.0° |
| `C3` | `retardo` | igual + `1/(0.05 s + 1)` del motor, `w_b = 2`, `w_bT = 15` | 1.29 | 56.9° | 56.9° @ 6.6 rad/s |
| `C4` | `rapido` | `Hinf_SKST_rapido.m`, ver [H∞ rápido (C4)](#h-rápido-c4) | 1.30 | 52.7° @ 4.6 rad/s | 40.1° |

Para cambiar pesos o agregar juegos: editar `JUEGOS` en `python/analisis/hinf_coeficientes.py` y correr

```bash
cd firmware/v9/python/analisis
uv run --python 3.12 --with control --with slycot python hinf_coeficientes.py    # reescribe el bloque H∞ de mainSystem/plantController.h
```

### Simulación (`simular_hinf.py`, misma planta que `simular_pid.py`)

Retardo del motor 50 ms, fricción de Coulomb 0.3 mN·m, prefiltro auto. Sobrepico / asentamiento 2 %:

| Escalón | H∞ `dido` (C2) | H∞ `retardo` (C3) | PID 27/27/7.5 (C0) |
|---|---|---|---|
| 0→10° | 0 % / 2.0 s | 0 % / 1.4 s | 0.5 % / 2.4 s |
| 20→40° | 0 % / 2.1 s | 0 % / 1.1 s | 0.4 % / 2.3 s |
| 50→80° | 0.2 % / 3.5 s | 2.0 % / 2.0 s | 0 % / 2.3 s |
| 120→130° | **39 %** / 5.7 s | **29 %** / 1.7 s | 0 % / 2.6 s |
| 90→180° | 0.9 % / 2.2 s | 4.1 % / 2.3 s | 0 % / 2.8 s |

El H∞ llega al 90 % en 0.5–1 s (el PID en ~1.7 s). Limitaciones que muestra la simulación:

- **Escalones chicos por encima de ~90°** (100→110 … 140→150): sobrepico de 30–40 % con `dido`. No es saturación
  (el torque no pasa de 15 mN·m). La compensación de gravedad pasa por el retardo del motor; por encima de 90° la
  rigidez gravitatoria `mgl·cos θ` es negativa y el resto sin compensar desestabiliza. El H∞ tiene más ancho de
  banda que el PID (cruce en ~7 rad/s frente a ~3) y lo nota más. `C3` lo reduce pero no lo elimina.
- **Retardo del motor de 100 ms**: 120→130° pasa a 160–200 % y 90→180° no asienta en 10 s. El PID aguanta.
- **Sin prefiltro** (`W0`): sobrepico de 20–45 % en todos los escalones.

Primeras pruebas sugeridas en la planta real: cerca del punto de diseño y con PWM limitado, p. ej.
`C3`, `P50,70`, luego `F40,60,50,30,50,3000`. Comparar con `C0` en la misma secuencia.

## Historial: cambios de v6 respecto a v5

- **Controlador H∞ seleccionable** (`C0` PID, `C1`/`C2` H∞) con cambio sin salto, coeficientes en `hinfCoeffs.h`.
  `CONTROLADOR_INICIAL` en `mainSystem.ino` (0 = PID, como v5).
- `plantController`: el corte de seguridad, el prefiltro, el filtro del gyro y la conversión torque→PWM se
  sacaron a `update()` / `applyTorque()` y los comparten PID y H∞. La ley PID no cambió.
  El filtro del gyro corre siempre (también con H∞) para que el cambio a PID sea sin salto.
- El mensaje del corte de seguridad dice "control detenido" en vez de "PID detenido".
- `G` muestra el controlador activo; `C` lista los disponibles.
- Python: `simular_hinf.py` y `hinf_coeficientes.py`; menú de `communicate.py` con `C`.
- Telemetría: **sin cambios** (mismo paquete de 52 bytes). El controlador activo no va en el paquete; queda en la
  salida de texto (`[ESP32] Controlador ...`) que `communicate.py` muestra al mandar `C` o `G`.

## Historial: cambios de v5 respecto a v4

**Control**
- Un solo set de ganancias, las que v4 usaba a 90°: **Kp = 60, Ki = 45, Kd = 40** (`mainSystem.ino`).
  Se eliminó la tabla de gain scheduling, `setTablePID` y `setGlobalPID`. `K` ahora recibe 3 valores.
- Se quitó la compensación viscosa (en v4 ya estaba anulada con `0*_b`) y el parámetro `_b`.
- El estado del filtro del gyro pasó de `static` local a miembro de la clase y se reinicia en cada
  `P`/`F` (antes arrastraba el valor del ensayo anterior).

**Errores corregidos**
- **PID a periodo fijo** (ver sección anterior). En v4 corría en cada iteración del loop con `dt` medido,
  así que su tasa dependía del tiempo de las lecturas I2C y la telemetría iba por otro reloj.
- **MPU6050 leído 3 veces por ciclo**: llamar `getEvent()` en los sub-sensores de temp, accel y gyro repite la
  lectura I2C completa (14 bytes) cada vez. Ahora es una sola `mpu.getEvent(&a, &g, &t)`. El loop es más
  rápido; en los CSV de v4 las muestras llegaban cada ~3.3 ms (~300 Hz) aunque se pedían 500 Hz.
- **Cuelgue si el MPU6050 no responde**: los punteros `mpu_temp/accel/gyro` quedaban sin inicializar y se
  usaban en cada ciclo. Ahora se comprueba `mpuOK()`.
- **Paro de emergencia `E`**: no ponía `currentDuty` a 0 y la telemetría seguía mostrando el último PWM.
- **Calibración del ángulo**: promedio aritmético del valor crudo; si el reposo caía cerca del cruce
  0/4095 el cero quedaba en ~180°. Ahora es un promedio circular.
- `Serial.println` en el constructor del controlador (objeto global) se ejecutaba antes de `Serial.begin`.
- La dirección I2C del MPU que se pasaba a `SystemConfig` se ignoraba; ahora se usa en `mpu.begin()`.
- El buffer de comandos serie crecía sin límite si nunca llegaba fin de línea (ahora máx. 200 caracteres).

**Python**
- Lector de tramas con buffer: ya no pierde un byte al resincronizar y separa el texto del ESP32.
- Los CSV se guardan en `telemetria/`; los scripts de análisis leen y escriben ahí.
- `friccion_viscosa.py` usa `mgl = 0.0107` (el 0.0267 era un error previo). Solo afecta la ωn teórica
  que imprime; `c` se calcula con la ω medida.
- `pyproject.toml`: `serial` → `pyserial`, se agregaron `numpy`, `pandas`, `matplotlib`, y se quitó
  `readme = "README.md"` (el archivo no existe y hacía fallar `uv sync`).

## Modelo del motor (tensión → torque)

Identificado con `R5,10000,65` (`telemetria/experimentos/rampa_02_2026-11-29_22-28-25.csv`) usando el
equilibrio estático de cada escalón, τ = mgl·sin(θ_ss), con `python/analisis/curva_torque_rampa.py`:

| Modelo | RMSE [mN·m] | τ(100 %) [mN·m] | Nota |
|---|---|---|---|
| **lineal con zona muerta** k·(V−V0) | 0.19 | **17.3** | elegido: 2 parámetros, inversa exacta |
| potencia a·(V−V0)^n | 0.17 | 18.1 | n = 1.10, prácticamente lineal |
| poly2 b·(V−V0)+c·(V−V0)² | 0.16 | 18.9 | c casi nulo |
| cuadrático a·(V−V0)² | 0.41 | 23.9 | descartado (V0 < 0) |

### Re-identificar el modelo (automático)

1. `python communicate.py` → comando local `!T2V` (manda `R5,15000,55`: escalones de 5 % PWM cada 15 s
   hasta 55 %, ~2.8 min). Se guarda como `telemetria/experimentos/torque2voltage_<nn>_<fecha>.csv`.
   Con argumentos: `!T2V paso,t_s,max` (p. ej. `!T2V2.5,15,55`).
2. `python analisis/actualizar_torque2voltage.py` → toma el `torque2voltage_*.csv` más reciente, ajusta
   τ = K·(V−V_DZ), compara con el firmware actual y reescribe `_kTorque`, `_vDeadZone` (y comentarios) en
   `plantController.cpp`, más las copias en `visualizador.py`, `visualizar_experimento.py` y `simular_pid.py`.
   `--dry-run` solo muestra. Al final abre una gráfica con el ajuste nuevo, el anterior y los residuos (`--sin-grafica` para omitirla, `--guardar` la guarda en PNG). Aborta sin tocar nada si hay menos de 4 escalones
   útiles o RMSE > 0.6 mN·m (`--forzar` para saltarlo). Descarta escalones con θ > 85° o que oscilan.
3. Recompilar y flashear. La tabla de abajo es del ensayo de v5 y no se regenera.

Firmware (`plantController.cpp`):

```
K_TORQUE   = 0.00375 N·m/V
V_DZ       = 0.699 V    (13.2 % PWM)
TORQUE_SAT = K_TORQUE·(5.3 − V_DZ) = 0.01726 N·m   (extrapolado desde 65 %)
Torque2Voltage:  V = V_DZ + |τ|/K_TORQUE   (rampa suave de 0 a V_DZ para |τ| < 0.2 mN·m)
Voltage2Torque:  inversa exacta, saturada en TORQUE_SAT
```

**Cambio importante respecto al modelo anterior**: para sostener 90° (τ = mgl = 10.7 mN·m) el modelo viejo
pedía 41 % PWM; el ensayo muestra que hacen falta ~67 %. La compensación de gravedad ahora es correcta y
la integral ya no tiene que aportar ese ~25 % de PWM. Además la pendiente es 1/0.00375 frente a 1/0.0049:
la ganancia efectiva del PID sube ~31 % y el límite del anti-windup pasa de ~1.05 a ~2.1 rad. Con el modelo
correcto las ganancias se volvieron a diseñar (ver *Sintonía del PID*).

Límites del ensayo:
- Por encima de ~67 % PWM el péndulo pasaría de 90° y mgl·sinθ ya no puede medir el torque: el tramo
  65–100 % es extrapolación (rango entre modelos: 15.4–18.9 mN·m, según se ajuste hasta 55 % o hasta 65 %).
- Rampa solo ascendente: la fricción estática del pivote (se ve el stick-slip en `visualizar_experimento.py`)
  hace que el torque medido quede por debajo del real. Una rampa `T5,10000,65` (sube y baja) permite promediar
  ambos sentidos y quitar ese sesgo.
- Solo se midió un sentido de giro; el firmware asume el mismo modelo en reversa.
- Para validar TORQUE_SAT sin extrapolar: desde el reposo, `A100` (o el sentido que empuja hacia θ > 0) y
  medir la aceleración inicial: a θ ≈ 0, τ = J·θ̈ (derivada de Gyr_Z en los primeros ms).

## Sintonía del PID

Con `K60,45,40` el ensayo `registro_datos_2026-11-29_22-54-00.csv` (en el repo solo el tramo 120–245 s:
`registros/registro_datos_2026-11-29_22-54-00_recorte_120-245s.csv`) mostró un sobrepico de 25–40 % en todos
los escalones y un asentamiento de 7–8 s. Con la gravedad compensada, el lazo queda

```
θ'' = Kp·e + Ki·∫e − Kd·θ' − (b/J)·θ'   →   s³ + (Kd + b/J)·s² + Kp·s + Ki = 0,   lazo cerrado (Kp·s + Ki)/(…)
```

Con 60/45/40 los polos son −40 (Kd domina) y un par lento en −0.74 ± 0.76j, y el cero del PI en
−Ki/Kp = −0.75 cae justo encima de ese par: **ese cero es el que produce el sobrepico**. Bajar Ki o retocar
ganancias no lo quita.

Cambios:
1. **Prefiltro de referencia de 1er orden con τ = Kp/Ki** (automático, comando `W`). Cancela el cero del PI.
   Parte del ángulo actual al arrancar y continúa sin saltos al cambiar la referencia (P o F con el PID activo).
2. **Ganancias por ubicación de polos**, polo triple en −p: Kp = 3p², Ki = p³, Kd = 3p − b/J.
   Por defecto p = 3 → **Kp = 27, Ki = 27, Kd = 7.5**.
3. **Anti-windup condicional**: no integra mientras la salida está saturada en la dirección del error.
4. **Ya no se borra la integral al cambiar de referencia** con el PID activo; solo al arrancar desde reposo.

Simulación (`python/analisis/simular_pid.py`, con 50 ms de retardo del motor y 0.3 mN·m de fricción):

| Ganancias | Prefiltro | Sobrepico | Asentamiento 2 % |
|---|---|---|---|
| 60, 45, 40 | no | 20–26 % | ~5 s (real: 25–40 %, 7–8 s) |
| 60, 45, 40 | 1.33 s | ~5 % | 6.5–9 s |
| **27, 27, 7.5** | **1.0 s** | **0–1.6 %** | **~2.3 s** |
| 48, 64, 10.5 (p = 4) | 0.75 s | < 1 % | ~1.8 s |

Con 100 ms de retardo, en 120→130° el sobrepico de 27/27/7.5 sube a 5.5 % (0.55°). Si en la planta real
27/27/7.5 queda bien, se puede probar `K48,64,10.5` para ir más rápido. Para volver a lo anterior: `K60,45,40`.

## Rango de trabajo y corte de seguridad

El ángulo del AS5600 (0–360°) se pasa a un **rango continuo −90°…270°** (firmware y scripts de Python), así
180° (péndulo invertido) queda en medio del rango y no en el salto −180/+180.

- Referencias admitidas: **−55°…180°** (`REF_MIN`, `REF_MAX`).
- Corte de seguridad: fuera de **−60°…195°** (`ANGULO_CORTE_NEG`, `ANGULO_CORTE_POS`) el PID apaga el motor,
  **se detiene** y avisa por serie (`[ESP32] CORTE DE SEGURIDAD ...`). Hay que mandar otro `P`/`F`. Antes se
  reanudaba solo al salir de la zona, y eso producía la oscilación vista al pedir 140° con el corte en 135°.

**Cerca de 180° la planta es inestable en lazo abierto**: la gravedad empuja a alejarse del equilibrio con
mgl/J ≈ 24 rad/s². Kp = 27 > 24, así que el punto invertido se mantiene estable en lazo cerrado aunque la
compensación de gravedad fallara del todo, pero con poco margen; con 48/64/10.5 el margen es mayor.
Simulado (`simular_pid.py --pasos 130:180 90:180 ...`): sin sobrepico y asentamiento de 2–3.4 s, incluso con
mgl ±10 %, 100 ms de retardo del motor o empuje en reversa al 50 %.

En 180° el torque pedido ronda 0 y el motor cambia de sentido continuamente: es justo donde más importan la
zona muerta (V_DZ) y el empuje en reversa, que el modelo supone simétrico y no se midió. Es esperable un
pequeño ciclo límite ahí.

## Pendientes detectados (no modificados)

1. El corte de seguridad solo actúa con el PID activo; los comandos `H`/`A` y las rampas no tienen protección.
2. `driver/mcpwm.h` es el driver legado (deprecado en el core ESP32 3.x). Funciona, pero conviene migrar.
3. La SD se inicializa pero no se usa.
4. El lazo usa sondeo de `micros()`, no una interrupción: el jitter del tick es como mucho lo que tarde la
   iteración en curso (comandos serie / rampas), visible con `I`. El cálculo usa `dt = Ts` exacto.
