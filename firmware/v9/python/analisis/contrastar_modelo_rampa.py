"""
Contrasta el modelo no lineal actual de la planta con un ensayo de escalones de PWM que suben y bajan
(comando T<paso>,<t_ms>[,<max>]; communicate.py lo guarda como rampa_ascdesc_<nn>_<fecha>.csv).

Modelo actual (el del firmware v9 y del diseño H∞; constantes leídas de mainSystem/plantController.cpp):
    J θ'' + b θ' + mgl sin θ = τ_real
    τ_motor = K_TORQUE · (V − V_DZ)  si V > V_DZ, si no 0       V = PWM/100 · V_ALIM
    τ_real  = retardo θd + primer orden τm sobre τ_motor          (τm = 50 ms, θd = 8 ms; --tau-m, --retardo)
    b = PLANTA_B_OVER_J · J. Sin fricción de Coulomb (el H∞ no la modela).

Qué hace:
  1. Simula el modelo con el PWM registrado (misma señal, mismo ángulo inicial) y lo compara con el ángulo medido.
  2. Mide el ángulo estacionario de cada escalón (últimos 40 %) en la subida y en la bajada.
     - Torque medido en cada escalón: τ = mgl·sin θ_ss.
     - La diferencia entre subida y bajada al mismo PWM es la histéresis: el modelo actual no la tiene.
       Se interpreta como fricción seca:  τ_motor ≈ (τ_sube + τ_baja)/2,   Tc ≈ (τ_baja − τ_sube)/2.
  3. Con eso ajusta el "modelo estático" (K, V_DZ de la recta τ_motor(V) + Coulomb Tc; dinámica del firmware).
  4. mgl: el equilibrio solo fija K/mgl (sin θ = K/mgl·(V − V_DZ) ± Tc/mgl), así que este ensayo NO separa
     mgl de K. Los modelos dinámicos usan el mgl del firmware (--mgl para otro valor). Opcional: --libre [CSV]
     lo saca de un ensayo de oscilación libre (motor apagado; la frecuencia da mgl/J con J geométrico).
  5. Con ese mgl (K y Tc escalados para mantener el equilibrio medido) ajusta la dinámica a toda la señal:
       - "modelo dinámico": b y τm del motor
       - "modelo sin τm":   b solo, con τm = 0 (todo el retraso lo absorbe la fricción viscosa)
  6. Compara todo contra los valores del diseño H∞ (hinf_skst_rapido_exportar.m).

Uso:
    python contrastar_modelo_rampa.py                       -> el rampa_ascdesc más reciente (completo si hay)
    python contrastar_modelo_rampa.py archivo.csv           -> uno concreto (nombre o ruta)
    python contrastar_modelo_rampa.py registro_datos_X.csv  -> toma el tramo de rampa (Estado 2/3/4) del registro
    python contrastar_modelo_rampa.py archivo.csv --tc 3e-4 --guardar
    python contrastar_modelo_rampa.py --v-alim 5.0          -> si el ensayo se hizo con otra alimentación
    python contrastar_modelo_rampa.py --mgl 0.0099          -> mgl de los modelos dinámicos (default: el del firmware)
    python contrastar_modelo_rampa.py --libre               -> mgl de la oscilación libre (telemetria/ensayos/...)
    python contrastar_modelo_rampa.py --sin-dinamico        -> no ajustar b/τm (más rápido)
    python contrastar_modelo_rampa.py --actualizar          -> además escribe K y V_DZ ajustados en el firmware
                                                               (muestra el diff y pide confirmación; --si no pregunta)

La figura lleva una tabla con los parámetros y errores de todos los modelos y del diseño H∞.
--actualizar escribe K_TORQUE y V_DZ (Torque2Voltage / Voltage2Torque) en mainSystem/plantController.cpp y en las
copias de los scripts de Python, con las mismas funciones que actualizar_torque2voltage.py. Tc no se escribe: el
firmware no tiene compensación de fricción; mgl y b tampoco (cambiarlos pide rediseñar H∞/LQR/MRAC).
Después hay que recompilar y flashear.
"""
import argparse
import glob
import os
import re
import sys

import numpy as np
import pandas as pd
import matplotlib
import matplotlib.pyplot as plt
from scipy.optimize import least_squares

DIR_SCRIPT = os.path.dirname(os.path.abspath(__file__))
DIR_V9 = os.path.normpath(os.path.join(DIR_SCRIPT, "..", ".."))
FIRMWARE = os.path.join(DIR_V9, "mainSystem", "plantController.cpp")
DISENO_HINF = os.path.join(DIR_SCRIPT, "hinf_skst_rapido_exportar.m")   # diseño del H∞ 'rapido' (C4)
OSC_LIBRE = os.path.join(DIR_V9, "telemetria", "ensayos", "respuesta_libre_amortiguada.csv")
DIR_EXPERIMENTOS = os.path.join(DIR_V9, "telemetria", "experimentos")
DIR_GRAFICAS = os.path.join(DIR_V9, "telemetria", "graficas")

FRACCION_SS = 0.4         # se promedian los últimos 40 % de cada escalón
THETA_MIN_MAPA = 1.5      # grados: por debajo el péndulo no se despegó (no informa del torque)
DT_SIM = 1e-3             # s, paso de la simulación
W_STICK = 1e-3            # rad/s: por debajo se considera pegado (fricción estática = Tc)
THETA_VUELTA = 190.0      # grados: si el modelo pasa de acá, el péndulo "da la vuelta" (τ > mgl) y se corta
# Requisitos para escribir el firmware con --actualizar (como en actualizar_torque2voltage.py)
MIN_NIVELES_AJUSTE = 4    # niveles con subida y bajada despegadas
RMSE_MAX = 0.6e-3         # N m: RMSE máximo de la recta τ_motor(V)
# Ajuste dinámico
DT_AJUSTE = 2e-3          # s, paso de simulación durante el ajuste (el resultado final se simula con DT_SIM)
SUBMUESTREO = 5           # se compara 1 de cada 5 muestras (20 ms) en el ajuste
T_LIBRE = 6.0             # s de oscilación libre que se ajustan desde la suelta

# Colores: medido en tinta neutra, cada modelo con su tono (paleta categórica, en orden)
TINTA, TINTA2, REJILLA = "#1f1f1f", "#6b6b6b", "#e6e6e6"
COLORES = ["#257de0", "#f47230", "#00b894", "#f2a600"]   # actual, estático, dinámico, sin τm
C_ACTUAL, C_AJUSTADO = COLORES[0], COLORES[1]


# ---------------------------------------------------------------------------
# Modelo
# ---------------------------------------------------------------------------
def leer_parametro(texto, nombre):
    m = re.search(rf"\b{nombre}\s*=\s*([-+0-9.eE]+)f?\s*;", texto)
    if not m:
        raise SystemExit(f"No encontré {nombre} en {FIRMWARE}")
    return float(m.group(1))


def modelo_actual(args):
    fw = open(FIRMWARE, encoding="utf-8").read()
    J = leer_parametro(fw, "_J")
    return dict(
        nombre="modelo actual", clave="actual", corto="actual (firmware)", J=J, b=leer_parametro(fw, "PLANTA_B_OVER_J") * J, mgl=leer_parametro(fw, "_mgl"),
        k=leer_parametro(fw, "_kTorque"), v_dz=leer_parametro(fw, "_vDeadZone"),
        v_alim=args.v_alim or leer_parametro(fw, "_plantVoltage"),
        tau_m=args.tau_m, retardo=args.retardo, tc=0.0)


def torque_motor(pwm, m):
    v = np.clip(pwm, 0, 100) / 100.0 * m["v_alim"]
    return np.where(v > m["v_dz"], m["k"] * (v - m["v_dz"]), 0.0)


def simular(t, pwm, theta0_deg, m, dt=None):
    """Integra el modelo con el PWM registrado (retenido entre muestras). Devuelve θ [°] en los instantes t
    (NaN desde que el modelo da la vuelta) y el instante en que la dio (None si no)."""
    DT = dt or DT_SIM
    tt = np.arange(t[0], t[-1] + DT, DT)
    pwm_zoh = pwm[np.clip(np.searchsorted(t, tt, "right") - 1, 0, len(t) - 1)]   # retenido como en el ESP32
    tau_cmd = torque_motor(pwm_zoh, m)
    n_ret = int(round(m["retardo"] / DT))
    tau_ret = np.concatenate([np.full(n_ret, tau_cmd[0]), tau_cmd[:len(tau_cmd) - n_ret]]) if n_ret else tau_cmd
    J, b, mgl, tc, tm = m["J"], m["b"], m["mgl"], m["tc"], m["tau_m"]
    th, w, tau = np.radians(theta0_deg), 0.0, tau_ret[0]
    a = DT / tm if tm > 0 else 1.0
    out = np.full(len(tt), np.nan)
    lim = np.radians(THETA_VUELTA)
    t_vuelta = None
    for i in range(len(tt)):
        tau += a * (tau_ret[i] - tau)
        neto = tau - mgl * np.sin(th) - b * w
        if tc > 0:
            if abs(w) < W_STICK and abs(neto) <= tc:      # pegado: la fricción estática equilibra
                w, neto = 0.0, 0.0
            else:
                neto -= tc * np.sign(w if abs(w) >= W_STICK else neto)
        w += DT * neto / J
        th += DT * w
        if abs(th) > lim:
            t_vuelta = tt[i]
            break
        out[i] = th
    return np.degrees(np.interp(t, tt, out)), t_vuelta


def theta_estatico(tau, mgl):
    """Equilibrio estático θ = asin(τ/mgl); NaN si el torque supera mgl (se va sobre 90°)."""
    s = np.asarray(tau) / mgl
    return np.where(s <= 1.0, np.degrees(np.arcsin(np.clip(s, -1, 1))), np.nan)


# ---------------------------------------------------------------------------
# Datos
# ---------------------------------------------------------------------------
ESTADOS_RAMPA = (2, 3, 4)  # rampa, rampa descendente, rampa sube y baja (columna Estado del registro)


def cargar(ruta, avisar=False):
    d = pd.read_csv(ruta)
    if "Tiempo_s" in d:
        t = d["Tiempo_s"].to_numpy(float)
    else:
        ts = d["Timestamp_us"].to_numpy(np.int64)
        t = np.concatenate([[0], np.cumsum(np.diff(ts) & 0xFFFFFFFF)]) / 1e6   # tolera overflow de micros()
    if "Estado" in d:
        # registro_datos completo: quedarse con el tramo de rampa más largo
        est = d["Estado"].fillna(0).to_numpy().astype(int)
        en = np.isin(est, ESTADOS_RAMPA).astype(int)
        bordes = np.flatnonzero(np.diff(np.r_[0, en, 0]))
        tramos = list(zip(bordes[::2], bordes[1::2]))
        if not tramos:
            raise SystemExit(f"{os.path.basename(ruta)}: el registro no tiene ninguna rampa (Estado 2, 3 o 4).")
        i0, i1 = max(tramos, key=lambda ab: t[ab[1] - 1] - t[ab[0]])
        if avisar:
            print(f"[i] Registro completo: se usa el tramo de rampa más largo, t = {t[i0]:.1f}–{t[i1 - 1]:.1f} s "
                  f"({len(tramos)} tramo(s) de rampa en el registro)")
        d, t = d.iloc[i0:i1], t[i0:i1]
    ang = d["Angulo_Grados"].to_numpy(float)
    ang = np.where(ang >= 270.0, ang - 360.0, ang)            # 0..360 -> -90..270, como el firmware
    pwm = d["PWM_Porcentaje"].to_numpy(float)
    return t - t[0], ang, pwm


def escalones(t, ang, pwm):
    """Un registro por escalón de PWM: nivel, rama (sube/baja/tope), θ estacionario."""
    p = np.round(pwm, 2)
    cortes = np.flatnonzero(np.diff(p) != 0) + 1
    ini, fin = np.r_[0, cortes], np.r_[cortes, len(p)]
    filas = []
    for i0, i1 in zip(ini, fin):
        dur = t[i1 - 1] - t[i0]
        if dur < 2.0 or p[i0] <= 0:
            continue
        j = i0 + int((i1 - i0) * (1 - FRACCION_SS))
        filas.append(dict(pwm=p[i0], t0=t[i0], t1=t[i1 - 1], theta=np.mean(ang[j:i1]), std=np.std(ang[j:i1])))
    e = pd.DataFrame(filas)
    if e.empty:
        return e
    k_tope = int(e["pwm"].idxmax())
    e["rama"] = ["sube" if i < k_tope else ("tope" if i == k_tope else "baja") for i in range(len(e))]
    return e


def diagnostico(e, t, m):
    """Avisa de ensayos que no sirven para contrastar (todo bajo la zona muerta, sin bajada, ...)."""
    pwm_dz = 100.0 * m["v_dz"] / m["v_alim"]
    mov = e["theta"].abs().max()
    if e["pwm"].max() <= pwm_dz:
        print(f"[!] Todos los escalones (máx {e['pwm'].max():g} % PWM) están bajo la zona muerta del motor "
              f"(V_DZ = {m['v_dz']:.3f} V = {pwm_dz:.1f} % PWM con {m['v_alim']:g} V): ni el modelo ni la hélice dan "
              f"torque, así que no hay nada que contrastar. Con T5,10000 los dos primeros escalones (20 s) son así: "
              "es normal que la hélice no gire al principio; hay que dejar correr el ensayo hasta el final.")
    elif mov < THETA_MIN_MAPA:
        print(f"[!] El péndulo casi no se movió (máx {mov:.1f}°): el ensayo no informa del mapa del motor.")
    if (e["rama"] == "baja").sum() == 0:
        print(f"[!] El ensayo no tiene bajada (dura {t[-1]:.0f} s): se cortó antes del tope o fue una rampa R. "
              "Sin bajada no se puede medir la histéresis.")


def es_completo(ruta):
    try:
        e = escalones(*cargar(ruta))
        return len(e) >= 5 and (e["rama"] == "sube").sum() >= 2 and (e["rama"] == "baja").sum() >= 2
    except Exception:
        return False


def elegir_archivo(arg):
    if arg:
        for r in (arg, os.path.join(DIR_EXPERIMENTOS, arg)):
            if os.path.exists(r):
                return r
        raise SystemExit(f"No existe {arg}")
    candidatos = sorted(glob.glob(os.path.join(DIR_EXPERIMENTOS, "rampa_ascdesc_*.csv")), key=os.path.getmtime)
    if not candidatos:
        raise SystemExit(f"No hay ningún rampa_ascdesc_*.csv en {DIR_EXPERIMENTOS}. "
                         "Corre T<paso>,<t_ms>[,<max>] (Ej: T5,10000,60) o pasa un CSV.")
    for r in reversed(candidatos):
        if es_completo(r):
            return r
    print(f"[!] Ningún rampa_ascdesc de {DIR_EXPERIMENTOS} tiene subida y bajada completas: "
          f"se usa el más reciente igual.")
    return candidatos[-1]


# ---------------------------------------------------------------------------
# Ajuste desde la histéresis
# ---------------------------------------------------------------------------
def mapa_medido(e, m):
    """Por nivel con subida y bajada: τ_sube, τ_baja, τ_motor = media, Tc = media diferencia."""
    # el escalón del tope solo se alcanza subiendo: no tiene par en la bajada y no entra en el ajuste
    sube = e[e["rama"] == "sube"].groupby("pwm")["theta"].mean()
    baja = e[e["rama"] == "baja"].groupby("pwm")["theta"].mean()
    niv = sorted(set(sube.index) | set(baja.index))
    filas = []
    for p in niv:
        tu, td = sube.get(p, np.nan), baja.get(p, np.nan)
        filas.append(dict(pwm=p, v=p / 100 * m["v_alim"], theta_sube=tu, theta_baja=td,
                          tau_sube=m["mgl"] * np.sin(np.radians(tu)), tau_baja=m["mgl"] * np.sin(np.radians(td))))
    mp = pd.DataFrame(filas, columns=["pwm", "v", "theta_sube", "theta_baja", "tau_sube", "tau_baja"])
    ok = (mp["theta_sube"] > THETA_MIN_MAPA) & (mp["theta_baja"] > THETA_MIN_MAPA)
    mp["valido"] = ok
    mp["tau_motor"] = np.where(ok, (mp["tau_sube"] + mp["tau_baja"]) / 2, np.nan)
    mp["tc"] = np.where(ok, (mp["tau_baja"] - mp["tau_sube"]) / 2, np.nan)
    return mp


def ajustar(mp, m):
    v = mp.loc[mp["valido"], "v"].to_numpy()
    tau = mp.loc[mp["valido"], "tau_motor"].to_numpy()
    aj = dict(m, nombre="modelo estático", clave="estatico", corto="estático (K, V_DZ, Tc)",
              rmse=np.nan, n_ajuste=len(v))
    if len(v) >= 2:
        k, c = np.polyfit(v, tau, 1)
        aj["k"], aj["v_dz"] = k, -c / k
        aj["rmse"] = float(np.sqrt(np.mean((tau - (k * v + c)) ** 2)))
    tc = np.nanmedian(mp["tc"]) if mp["valido"].any() else 0.0
    aj["tc"] = max(0.0, tc)
    return aj


def diseno_hinf():
    """Parámetros de planta con los que se diseñó el H∞ (hinf_skst_rapido_exportar.m, copia del de MATLAB Drive)."""
    d = dict(J=np.nan, mgl=0.0099, b=6.74e-4, tau_max=0.01726, tau_m=0.05, retardo=0.008, tc=0.5e-3,
             fuente="valores por defecto")
    try:
        txt = open(DISENO_HINF, encoding="utf-8").read()
    except OSError:
        return d

    def num(patron):
        m = re.search(patron, txt, re.MULTILINE)
        # p. ej. "76.087e-6 + 12e-3*6.8e-2^2" (sintaxis MATLAB: ^ es potencia)
        return float(eval(m.group(1).replace("^", "**"), {"__builtins__": {}})) if m else None

    for clave, patron in (("J", r"^J\s*=\s*([^;%]+);"), ("mgl", r"^mgl\s*=\s*([0-9.eE+-]+)\s*;"),
                          ("b", r"^b\s*=\s*([0-9.eE+-]+)\s*;"), ("tau_max", r"^tau_max\s*=\s*([0-9.eE+-]+)\s*;"),
                          ("tau_m", r"^tau_m\s*=\s*([0-9.eE+-]+)\s*;"), ("tc", r"^Wd\s*=\s*eps_max\s*\+\s*([0-9.eE+-]+)")):
        try:
            v = num(patron)
        except Exception:
            v = None
        if v is not None:
            d[clave] = v
    d["fuente"] = os.path.basename(DISENO_HINF)
    return d


def oscilacion_libre(ruta, J):
    """Ajusta J θ'' + b θ' + Tc sgn(θ') + mgl sin θ = 0 a la oscilación libre (motor apagado).
    Devuelve dict(mgl, b, tc, rms, ...) o None. Con J fijo, la frecuencia da mgl y el decaimiento b y Tc."""
    if not ruta or not os.path.exists(ruta):
        return None
    d = pd.read_csv(ruta)
    t = (d["Timestamp_us"].to_numpy(np.int64) - int(d["Timestamp_us"].iloc[0])) / 1e6
    a = d["Angulo_Grados"].to_numpy(float)
    a = np.where(a > 270, a - 360, a)
    eq0 = np.median(a[-200:])
    i0 = int(np.argmax(np.abs(a - eq0)))               # la suelta = la mayor desviación
    m = (t >= t[i0]) & (t <= t[i0] + T_LIBRE)
    t, a = t[m] - t[i0], a[m]
    if len(t) < 100:
        return None
    dt = 5e-4
    n = int(t[-1] / dt) + 2

    def sim(p):
        mgl, b, tc, th0, w0, off = p
        th, w = np.radians(th0), w0
        out = np.empty(n)
        for i in range(n):
            out[i] = th
            w += dt * (-mgl * np.sin(th) - b * w - tc * np.tanh(w / 0.01)) / J
            th += dt * w
        return np.degrees(np.interp(t, np.arange(n) * dt, out)) + off

    p0 = [0.0099, 6.7e-4, 1e-4, a[0] - eq0, 0.0, eq0]
    s = least_squares(lambda p: sim(p) - a, p0, x_scale=[1e-3, 1e-4, 1e-4, 1, 0.1, 0.1],
                      bounds=([1e-3, 0, 0, -180, -5, -5], [0.05, 1e-2, 3e-3, 180, 5, 5]))
    return dict(mgl=s.x[0], b=s.x[1], tc=s.x[2], rms=float(np.sqrt(np.mean(s.fun ** 2))), t=t, ang=a,
                sim=sim(s.x), amp=abs(a[0] - eq0), archivo=os.path.basename(ruta))


def ajustar_dinamica(t, ang, pwm, base, mgl, con_tau_m):
    """Ajusta b (y τm si con_tau_m) a toda la señal con mgl fijo. K y Tc se escalan con mgl para que el
    equilibrio sea el medido (el ensayo solo fija K/mgl y Tc/mgl)."""
    esc = mgl / base["mgl"]
    m0 = dict(base, mgl=mgl, k=base["k"] * esc, tc=base["tc"] * esc)
    idx = np.arange(0, len(t), SUBMUESTREO)

    def modelo(p):
        return dict(m0, b=p[0] * m0["J"], tau_m=p[1] if con_tau_m else 0.0)

    def res(p):
        th, _ = simular(t, pwm, ang[0], modelo(p), dt=DT_AJUSTE)
        r = (th - ang)[idx]
        r[~np.isfinite(r)] = 200.0                       # dar la vuelta se castiga fuerte
        return r

    p0 = [base["b"] / base["J"], 0.1][: 2 if con_tau_m else 1]
    lo, hi = [0.0, 0.005][: len(p0)], [100.0, 1.5][: len(p0)]
    s = least_squares(res, p0, x_scale=[1.0, 0.05][: len(p0)], bounds=(lo, hi), diff_step=1e-2)
    m = modelo(s.x)
    if con_tau_m:
        m.update(nombre="modelo dinámico", clave="dinamico", corto="dinámico (b, τm)")
    else:
        m.update(nombre="modelo sin τm", clave="sin_tau_m", corto="sin τm (b; τm = 0)")
    return m


# ---------------------------------------------------------------------------
# Gráficas
# ---------------------------------------------------------------------------
def estilo(ax):
    ax.grid(True, color=REJILLA, lw=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bdbdbd")
    ax.tick_params(colors=TINTA2, labelsize=9)


def pwm_vuelta(m):
    """% PWM a partir del cual el modelo da más torque que mgl (el péndulo pasa de 90° y da la vuelta)."""
    return 100.0 * (m["v_dz"] + m["mgl"] / m["k"]) / m["v_alim"]


def tabla_parametros(ax, modelos, metricas, hinf, libre, estado):
    """Tabla parámetro × (diseño H∞, modelos) dentro de la figura."""
    J = modelos[0]["J"]

    def f_m(fmt, clave, escala=1.0):
        return lambda m: fmt.format(escala * m[clave]) if m is not None and np.isfinite(m.get(clave, np.nan)) else "—"

    filas = [
        ("mgl  [mN·m]", f_m("{:.2f}", "mgl", 1e3)),
        ("b  viscosa  [N·m·s/rad]", f_m("{:.2e}", "b")),
        ("b/J  [1/s]", lambda m: f"{m['b'] / m['J']:.2f}" if np.isfinite(m.get("b", np.nan)) and np.isfinite(m.get("J", np.nan)) else "—"),
        ("Tc  Coulomb [mN·m]", f_m("{:.2f}", "tc", 1e3)),
        ("τm motor [ms] / θd [ms]", lambda m: f"{1e3 * m['tau_m']:.0f} / {1e3 * m['retardo']:.0f}"),
        ("K_TORQUE [N·m/V]", f_m("{:.6f}", "k")),
        ("V_DZ [V]  (% PWM)", lambda m: f"{m['v_dz']:.4f}  ({100 * m['v_dz'] / m['v_alim']:.1f} %)" if "v_dz" in m else "—"),
        ("K/mgl  [1/V]  (fija el equilibrio)", lambda m: f"{m['k'] / m['mgl']:.4f}" if "k" in m else "—"),
        ("TORQUE_SAT [mN·m]  (100 % PWM)", lambda m: f"{1e3 * m['k'] * (m['v_alim'] - m['v_dz']):.2f}" if "k" in m
         else f"{1e3 * m['tau_max']:.2f}"),
        ("PWM con τ = mgl [%]  (da la vuelta)", lambda m: f"{pwm_vuelta(m):.1f}" if "k" in m else "—"),
    ]
    cols = [hinf] + list(modelos)
    celdas = [[n] + [f(c) for c in cols] for n, f in filas]
    rms_fila, ess_fila = ["Error θ RMS [°]  todo / sube / baja", "—"], ["|error| estacionario medio [°]", "—"]
    for m in modelos:
        mt = metricas[m["nombre"]]
        txt = " / ".join("—" if not np.isfinite(v) else f"{v:.2f}" for v in mt["rms"])
        rms_fila.append(txt + (" *" if mt["vuelta"] else ""))
        ess_fila.append(f"{mt['ess']:.2f}")
    celdas += [rms_fila, ess_fila]

    ax.axis("off")
    etiquetas = ["parámetro", "diseño H∞"] + [m["corto"] for m in modelos]
    ancho = 0.22
    tb = ax.table(cellText=celdas, colLabels=etiquetas, loc="upper center", cellLoc="left",
                  colWidths=[ancho] + [(1 - ancho) / len(cols)] * len(cols))
    tb.auto_set_font_size(False)
    tb.set_fontsize(8.5)
    tb.scale(1, 1.3)
    for (i, j), cel in tb.get_celld().items():
        cel.set_edgecolor(REJILLA)
        cel.get_text().set_color(TINTA)
        if i == 0:
            cel.set_facecolor("#f4f4f4")
            cel.get_text().set_fontweight("bold")
        if i in (1, 2) and j >= 1:                     # mgl y b: lo que más importa
            cel.set_facecolor("#fbfbfb")
            cel.get_text().set_fontweight("bold")
    # encabezado de cada modelo teñido con su color (la identidad la lleva el color; el texto queda en tinta)
    for j in range(len(modelos)):
        rgb = np.array(matplotlib.colors.to_rgb(COLORES[j]))
        tb[0, j + 2].set_facecolor(1 - 0.3 * (1 - rgb))

    notas = [f"Diseño H∞: {hinf['fuente']} (Tc = fricción estática de Wd; τ_max en la fila TORQUE_SAT). "
             f"J = {J:.4e} kg·m² (geométrico) en todos.  * el modelo da la vuelta: error hasta ese instante."]
    if libre is not None:
        notas.append(f"mgl de los modelos dinámicos: oscilación libre {libre['archivo']} (motor apagado, {libre['amp']:.0f}° de "
                     f"amplitud): mgl = {1e3 * libre['mgl']:.2f} mN·m, b = {libre['b']:.2e}, Tc = {1e3 * libre['tc']:.2f} mN·m "
                     f"(RMS {libre['rms']:.1f}°). Este ensayo T solo fija K/mgl.")
    else:
        mg = modelos[-1]["mgl"] if len(modelos) > 2 else modelos[0]["mgl"]
        notas.append(f"mgl de los modelos dinámicos: {1e3 * mg:.2f} mN·m "
                     f"({'el del firmware' if mg == modelos[0]['mgl'] else '--mgl'}). Este ensayo T solo fija K/mgl: "
                     "no identifica mgl.")
    fig = ax.figure
    fig.text(0.06, 0.038, "\n".join(notas), fontsize=8, color=TINTA2, va="top")
    fig.text(0.06, 0.012, estado, fontsize=9.5, color=TINTA, va="top", fontweight="bold")


def graficar_simple(t, ang, e, m, th, rms):
    """Una sola gráfica para el informe: ángulo medido en los escalones vs el modelo ajustado."""
    fig, ax = plt.subplots(figsize=(10, 4.6))
    ax.plot(t, ang, color=TINTA, lw=1.6, label="medido")
    ax.plot(t, th, color=COLORES[0], lw=1.4, label=m["nombre"])
    for _, f in e.iterrows():                 # % PWM de cada escalón, al pie del panel
        ax.text((f["t0"] + f["t1"]) / 2, 0.02, f"{f['pwm']:g}", transform=ax.get_xaxis_transform(),
                ha="center", va="bottom", fontsize=7, color=TINTA2)
    tm = f"τm = {1e3 * m['tau_m']:.0f} ms" if m["tau_m"] > 0 else "sin τm"
    ax.set_title(f"Escalones de PWM: medido vs {m['nombre']}   (RMS {rms:.2f}°; números abajo: % PWM)",
                 fontsize=10.5, color=TINTA, loc="left")
    ax.text(0.0, -0.2, f"mgl = {1e3 * m['mgl']:.2f} mN·m,  b = {m['b']:.2e} N·m·s/rad,  Tc = {1e3 * m['tc']:.2f} mN·m,  "
            f"{tm},  θd = {1e3 * m['retardo']:.0f} ms,  K = {m['k']:.6f} N·m/V,  V_DZ = {m['v_dz']:.4f} V,  "
            f"J = {m['J']:.4e} kg·m²", transform=ax.transAxes, fontsize=8.5, color=TINTA2, va="top")
    ax.set_xlabel("t [s]")
    ax.set_ylabel("ángulo [°]")
    ax.set_xlim(t[0], t[-1])
    ax.legend(loc="upper left", fontsize=9, frameon=False)
    estilo(ax)
    fig.tight_layout()
    return fig


def graficar_informe(t, ang, modelos, sims, ruta):
    """PDF para el informe (estilo de ensayo_simulado.ESTILO_PDF, sin titulos ni anotaciones): angulo medido vs
    el modelo ajustado con b efectivo (τm = 0: toda la dinamica que falta la absorbe la friccion viscosa),
    con el valor de b en la leyenda."""
    sys.path.insert(0, os.path.dirname(DIR_SCRIPT))
    import ensayo_simulado as es
    from matplotlib.ticker import MaxNLocator
    m, th = next((m, th) for m, th in zip(modelos, sims) if m["clave"] == "sin_tau_m")
    with plt.rc_context({**es.ESTILO_PDF, "font.size": 7.5, "axes.labelsize": 7.5, "xtick.labelsize": 6.5,
                         "ytick.labelsize": 6.5, "legend.fontsize": 7}):
        fig, ax = plt.subplots(figsize=(6.3, 2.5))
        ax.plot(t, ang, color="0.1", lw=0.9, label="Medido")
        ax.plot(t, th, color="#d9541e", lw=0.8,
                label=rf"Ajustado, $b_{{\mathrm{{ef}}}} = {m['b'] * 1e3:.2f}$ mN·m·s/rad")
        ax.set_xlim(t[0], t[-1])
        ax.set_xlabel("Tiempo [s]")
        ax.set_ylabel(r"$\theta$ [°]")
        ax.yaxis.set_major_locator(MaxNLocator(4))
        es.ejes_pdf(ax, loc="upper right", ncol=1)
        fig.savefig(ruta)
        plt.close(fig)


def graficar(nombre, t, ang, pwm, sims, e, mp, modelos, vueltas, metricas, estado, hinf, libre):
    fig = plt.figure(figsize=(16, 15.5))
    g = fig.add_gridspec(4, 2, height_ratios=[2.2, 1, 2.2, 2.4], hspace=0.42, wspace=0.22)
    ax_t = fig.add_subplot(g[0, :])
    ax_e = fig.add_subplot(g[1, :], sharex=ax_t)
    ax_s = fig.add_subplot(g[2, 0])
    ax_m = fig.add_subplot(g[2, 1])

    # 1) tiempo
    ax_t.plot(t, ang, color=TINTA, lw=1.6, label="medido")
    for (m, th), c in zip(zip(modelos, sims), COLORES):
        ax_t.plot(t, th, color=c, lw=1.3, label=m["nombre"])
        ax_e.plot(t, th - ang, color=c, lw=1.1, label=m["nombre"])
    for m, tv, c in zip(modelos, vueltas, COLORES):
        if tv is not None:
            for ax in (ax_t, ax_e):
                ax.axvline(tv, color=c, ls=":", lw=1.2)
            ax_t.text(tv, 0.95, f" {m['nombre']}: da la vuelta (τ > mgl)", transform=ax_t.get_xaxis_transform(),
                      fontsize=8, color=TINTA, va="top")
    for _, f in e.iterrows():                 # % PWM de cada escalón, al pie del panel (sin segundo eje)
        ax_t.text((f["t0"] + f["t1"]) / 2, 0.02, f"{f['pwm']:g}", transform=ax_t.get_xaxis_transform(),
                  ha="center", va="bottom", fontsize=7, color=TINTA2)
    ax_t.set_ylabel("ángulo [°]")
    ax_t.set_title(f"{nombre}  —  números abajo: % PWM de cada escalón", fontsize=10, color=TINTA, loc="left")
    ax_t.legend(loc="upper left", fontsize=9, frameon=False)
    ax_e.axhline(0, color="#bdbdbd", lw=1)
    ax_e.set_ylabel("modelo − medido [°]")
    ax_e.set_xlabel("t [s]")

    # 2) estático: ángulo vs PWM
    pw = np.linspace(0, max(100, e["pwm"].max()), 400)
    # los modelos dinámicos tienen el mismo equilibrio que el estático (mismos K/mgl y Tc/mgl)
    for m, c in zip(modelos[:2], COLORES):
        tau = torque_motor(pw, m)
        if m["tc"] > 0:
            lo, hi = theta_estatico(np.maximum(tau - m["tc"], 0), m["mgl"]), theta_estatico(tau + m["tc"], m["mgl"])
            ax_s.fill_between(pw, lo, hi, color=c, alpha=0.15, lw=0)
            ax_s.plot(pw, lo, color=c, lw=1.2, ls="--")
            ax_s.plot(pw, hi, color=c, lw=1.2, ls="--", label=f"{m['nombre']} (banda ±Tc)")
        else:
            ax_s.plot(pw, theta_estatico(tau, m["mgl"]), color=c, lw=2, label=f"{m['nombre']} (sin histéresis)")
    for rama, mk in (("sube", "^"), ("baja", "v"), ("tope", "D")):
        s = e[e["rama"] == rama]
        ax_s.plot(s["pwm"], s["theta"], mk, ms=8, color=TINTA, mfc="white" if rama == "baja" else TINTA,
                  label=f"medido ({rama})")
    ax_s.set_xlim(0, max(e["pwm"].max(), 100 * modelos[0]["v_dz"] / modelos[0]["v_alim"] * 1.5) * 1.1)
    ax_s.set_ylim(-2, min(95, max(np.nanmax(e["theta"]), 0) * 1.3 + 5))
    ax_s.set_xlabel("PWM [%]")
    ax_s.set_ylabel("ángulo estacionario [°]")
    ax_s.set_title("Equilibrio por escalón: subida ▲ / bajada ▽  (dinámicos = estático)", fontsize=10,
                   color=TINTA, loc="left")
    ax_s.legend(loc="upper left", fontsize=8, frameon=False)

    # 3) mapa del motor: τ vs V
    vv = np.linspace(0, max(mp["v"].max(), modelos[0]["v_dz"] * 2) * 1.1, 200)
    for m, c in zip(modelos[:2], COLORES):
        ax_m.plot(vv, 1e3 * torque_motor(vv / m["v_alim"] * 100, m), color=c, lw=2,
                  label=f"{m['nombre']}: K={m['k']:.5f}, V_DZ={m['v_dz']:.3f} V")
    ok = mp[mp["valido"]]
    ax_m.vlines(ok["v"], 1e3 * ok["tau_sube"], 1e3 * ok["tau_baja"], color=TINTA2, lw=1.2)
    ax_m.plot(mp["v"], 1e3 * mp["tau_sube"], "^", ms=7, color=TINTA, label="mgl·sin θ (subida)")
    ax_m.plot(mp["v"], 1e3 * mp["tau_baja"], "v", ms=7, color=TINTA, mfc="white", label="mgl·sin θ (bajada)")
    ax_m.plot(ok["v"], 1e3 * ok["tau_motor"], "o", ms=5, color=C_AJUSTADO, label="punto medio = τ motor estimado")
    ax_m.set_xlabel("V = PWM·V_ALIM [V]")
    ax_m.set_ylabel(f"torque [mN·m]  (con mgl = {1e3 * modelos[0]['mgl']:.2f} mN·m)")
    tc_txt = f"Tc ≈ {1e3 * modelos[1]['tc']:.2f} mN·m" if len(modelos) > 1 else "sin datos para estimar Tc"
    ax_m.set_title(f"Mapa del motor (barra = histéresis, {tc_txt})", fontsize=10, color=TINTA, loc="left")
    ax_m.legend(loc="upper left", fontsize=8, frameon=False)

    for ax in (ax_t, ax_e, ax_s, ax_m):
        estilo(ax)
    tabla_parametros(fig.add_subplot(g[3, :]), modelos, metricas, hinf, libre, estado)
    fig.suptitle("Modelo no lineal vs ensayo de escalones de PWM (subida y bajada)", color=TINTA)
    fig.subplots_adjust(top=0.95, bottom=0.075, left=0.06, right=0.97)
    return fig


# ---------------------------------------------------------------------------
# Escritura del firmware (reutiliza actualizar_torque2voltage.py)
# ---------------------------------------------------------------------------
def actualizar_firmware(args, modelos, nombre_csv, e):
    """Con --actualizar escribe K y V_DZ del modelo estático. Devuelve una línea de estado para la figura."""
    if len(modelos) < 2:
        return "Firmware sin cambios: no hay modelo estático (faltan niveles con subida y bajada)."
    aj = modelos[1]
    if not args.actualizar:
        print("\n[i] Para escribir K y V_DZ ajustados en el firmware:  --actualizar")
        return "Firmware sin cambios (para escribir K y V_DZ ajustados: --actualizar)."

    import actualizar_torque2voltage as t2v            # mismo directorio

    problemas = []
    if aj["n_ajuste"] < MIN_NIVELES_AJUSTE:
        problemas.append(f"solo {aj['n_ajuste']} niveles con subida y bajada (mínimo {MIN_NIVELES_AJUSTE})")
    if not np.isfinite(aj["rmse"]) or aj["rmse"] > RMSE_MAX:
        problemas.append(f"RMSE de la recta = {1e3 * aj['rmse']:.2f} mN·m > {1e3 * RMSE_MAX:.2f}")
    if not (0.0 < aj["v_dz"] < 0.5 * aj["v_alim"]) or aj["k"] <= 0:
        problemas.append(f"K = {aj['k']:.5f}, V_DZ = {aj['v_dz']:.3f} V fuera de rango")
    if problemas and not args.forzar:
        print("\n[!] No se escribe el firmware:\n     - " + "\n     - ".join(problemas) + "\n    (--forzar para escribir igual)")
        return "Firmware NO actualizado: " + "; ".join(problemas)

    paso = np.median(np.diff(np.sort(e["pwm"].unique()))) if e["pwm"].nunique() > 1 else e["pwm"].iloc[0]
    t_ms = int(round(np.median(e["t1"] - e["t0"]) + 0.004, 0)) * 1000
    cmd = f"T{paso:g},{t_ms},{e['pwm'].max():g}"
    fw_antes = t2v.leer(t2v.FIRMWARE)
    cambios = {t2v.FIRMWARE: (fw_antes, t2v.cambios_firmware(
        fw_antes, aj["k"], aj["v_dz"], aj["rmse"], aj["v_alim"], nombre_csv, cmd,
        metodo="el punto medio subida/bajada (Tc aparte) de", generador="contrastar_modelo_rampa.py"))}
    for ruta, cambiar in t2v.cambios_python(aj["k"], aj["v_dz"]):
        if not os.path.exists(ruta):
            continue
        antes, actual = cambios.get(ruta, (t2v.leer(ruta),) * 2)
        cambios[ruta] = (antes, cambiar(actual))

    print("\nCambios en el firmware y en las copias de Python:")
    for ruta, (antes, despues) in cambios.items():
        t2v.mostrar_diff(ruta, antes, despues)
    if not args.si:
        try:
            r = input("\n¿Escribir estos cambios? [s/N]: ").strip().lower()
        except EOFError:
            r = ""
        if r not in ("s", "si", "sí", "y", "yes"):
            print("No se escribió nada.")
            return "Firmware sin cambios (actualización cancelada)."
    for ruta, (antes, despues) in cambios.items():
        if antes != despues:
            t2v.escribir(ruta, despues)
    print("Escrito. Recompila y flashea mainSystem para que tenga efecto.")
    return (f"Firmware ACTUALIZADO con el modelo estático: K_TORQUE = {aj['k']:.6f}, V_DZ = {aj['v_dz']:.4f} V "
            "(recompilar y flashear). Tc no se escribe.")


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="Modelo no lineal vs ensayo T (escalones de PWM que suben y bajan)")
    ap.add_argument("archivo", nargs="?", help="rampa_ascdesc_*.csv (por defecto el más reciente completo)")
    ap.add_argument("--tau-m", type=float, default=0.05, help="constante de tiempo del motor [s] (default 0.05)")
    ap.add_argument("--retardo", type=float, default=0.008, help="retardo del actuador [s] (default 0.008)")
    ap.add_argument("--v-alim", type=float, default=None, help="tensión a 100 %% PWM [V] (default: la del firmware)")
    ap.add_argument("--tc", type=float, default=None, help="Coulomb del modelo estático [N m] (default: el de la histéresis)")
    ap.add_argument("--mgl", type=float, default=None,
                    help="mgl de los modelos dinámicos [N m] (default: el del firmware)")
    ap.add_argument("--libre", nargs="?", const=OSC_LIBRE, default=None,
                    help="sacar mgl de un ensayo de oscilación libre (sin valor: telemetria/ensayos/respuesta_libre_amortiguada.csv)")
    ap.add_argument("--sin-dinamico", action="store_true", help="no ajustar b y τm (solo actual y estático)")
    ap.add_argument("--actualizar", action="store_true",
                    help="escribir K y V_DZ del modelo estático en el firmware (muestra el diff y pide confirmación)")
    ap.add_argument("--si", action="store_true", help="con --actualizar: no preguntar")
    ap.add_argument("--forzar", action="store_true", help="con --actualizar: escribir aunque fallen las comprobaciones")
    ap.add_argument("--guardar", action="store_true", help="guardar la figura completa (PNG) y un PDF por modelo dinámico en telemetria/graficas")
    ap.add_argument("--sin-ventana", action="store_true")
    args = ap.parse_args()

    ruta = elegir_archivo(args.archivo)
    nombre = os.path.basename(ruta)
    t, ang, pwm = cargar(ruta, avisar=True)
    t = t - t[0]
    e = escalones(t, ang, pwm)
    actual = modelo_actual(args)
    if e.empty:
        raise SystemExit(f"{nombre}: {t[-1]:.1f} s de datos y ningún escalón de PWM de al menos 2 s; no hay nada "
                         "que contrastar.")

    print(f"\n{nombre}: {t[-1]:.0f} s, {len(e)} escalones (PWM {e['pwm'].min():g}–{e['pwm'].max():g} %)")
    diagnostico(e, t, actual)

    mp = mapa_medido(e, actual)
    modelos = [actual]
    if mp["valido"].sum() >= 2:
        ajustado = ajustar(mp, actual)
        if args.tc is not None:
            ajustado["tc"] = args.tc
        modelos.append(ajustado)
    else:
        print("[i] Menos de 2 niveles con subida y bajada con el péndulo despegado: no se ajusta K, V_DZ ni Tc "
              "(solo se compara el modelo actual).")

    hinf = diseno_hinf()
    libre = None
    if len(modelos) > 1 and not args.sin_dinamico:
        mgl_din = args.mgl
        if mgl_din is None and args.libre:
            print("Ajustando la oscilación libre (mgl) ...", flush=True)
            libre = oscilacion_libre(args.libre, actual["J"])
            if libre is None:
                print(f"[i] Sin oscilación libre ({args.libre}): los modelos dinámicos usan el mgl del firmware.")
        if mgl_din is None:
            mgl_din = libre["mgl"] if libre else actual["mgl"]
        for con_tau_m in (True, False):
            print(f"Ajustando b{' y τm' if con_tau_m else ' (τm = 0)'} con mgl = {1e3 * mgl_din:.2f} mN·m ...", flush=True)
            modelos.append(ajustar_dinamica(t, ang, pwm, modelos[1], mgl_din, con_tau_m))

    print(f"\n{'Parámetros':<28}{'diseño H∞':>14}" + "".join(f"{m['clave']:>14}" for m in modelos))
    def linea(nombre, f):
        print(f"{nombre:<28}" + "".join(f"{f(m):>14}" for m in [hinf] + modelos))
    fmt = lambda clave, fm, esc=1.0: (lambda m: fm.format(esc * m[clave]) if clave in m and np.isfinite(m[clave]) else "—")
    linea("mgl [mN·m]", fmt("mgl", "{:.3f}", 1e3))
    linea("b [N·m·s/rad]", fmt("b", "{:.3e}"))
    linea("Tc [mN·m]", fmt("tc", "{:.3f}", 1e3))
    linea("τm [ms]", fmt("tau_m", "{:.0f}", 1e3))
    linea("θd [ms]", fmt("retardo", "{:.0f}", 1e3))
    linea("K_TORQUE [N·m/V]", fmt("k", "{:.6f}"))
    linea("V_DZ [V]", fmt("v_dz", "{:.4f}"))
    linea("K/mgl [1/V]", lambda m: f"{m['k'] / m['mgl']:.4f}" if "k" in m else "—")
    print(f"(J = {actual['J']:.4e} kg·m² en todos; diseño H∞ leído de {hinf['fuente']})")
    if libre:
        print(f"Oscilación libre ({libre['archivo']}, motor apagado): mgl = {1e3 * libre['mgl']:.3f} mN·m, "
              f"b = {libre['b']:.3e} N·m·s/rad, Tc = {1e3 * libre['tc']:.3f} mN·m, RMS {libre['rms']:.2f}°")
    print()

    sims, vueltas = [], []
    for m in modelos:
        th, tv = simular(t, pwm, ang[0], m)
        sims.append(th)
        vueltas.append(tv)
        if tv is not None:
            p = pwm[min(np.searchsorted(t, tv), len(t) - 1)]
            print(f"[!] {m['nombre']}: da la vuelta (pasa de {THETA_VUELTA:g}°) en t = {tv:.1f} s, con {p:g} % PWM: "
                  f"su torque {1e3 * float(torque_motor(p, m)):.2f} mN·m supera mgl = {1e3 * m['mgl']:.2f} mN·m. "
                  "Desde ahí no se compara.")

    # Tabla por escalón: medido vs equilibrio del modelo actual (y la simulación al final de cada escalón)
    filas = []
    for _, f in e.iterrows():
        j = (t >= f["t0"] + (1 - FRACCION_SS) * (f["t1"] - f["t0"])) & (t <= f["t1"])
        fila = dict(pwm=f["pwm"], rama=f["rama"], medido=f["theta"])
        for m, th in zip(modelos, sims):
            fila[m["clave"]] = np.nanmean(th[j]) if np.isfinite(th[j]).any() else np.nan
        filas.append(fila)
    tab = pd.DataFrame(filas)
    for m in modelos:
        tab[f"err_{m['clave']}"] = tab[m["clave"]] - tab["medido"]
    print("Ángulo estacionario por escalón [°] (simulaciones promediadas en la misma ventana):")
    print(tab.to_string(index=False, na_rep="  vuelta", float_format=lambda x: f"{x:7.2f}"))

    print("\nError del ángulo [°]       RMS (todo)   RMS subida   RMS bajada   |err| estacionario medio  (hasta la vuelta)")
    k_tope = e.index[e["rama"] == "tope"]
    t_tope = e.loc[k_tope[0], "t1"] if len(k_tope) else t[-1]
    sube = t <= t_tope
    metricas = {}
    for m, th, tv in zip(modelos, sims, vueltas):
        col = "err_" + m["clave"]
        err = th - ang
        rms = lambda x: np.sqrt(np.nanmean(x ** 2)) if np.isfinite(x).any() else np.nan
        metricas[m["nombre"]] = dict(rms=(rms(err), rms(err[sube]), rms(err[~sube])),
                                     ess=np.nanmean(np.abs(tab[col])), vuelta=tv)
        print(f"  {m['nombre']:<22} {rms(err):9.2f}   {rms(err[sube]):9.2f}   {rms(err[~sube]):9.2f}"
              f"   {np.nanmean(np.abs(tab[col])):9.2f}")
    if mp["valido"].any():
        print(f"\nHistéresis: Tc por nivel = {', '.join(f'{1e3 * x:.2f}' for x in mp['tc'].dropna())} mN·m "
              f"(mediana {1e3 * np.nanmedian(mp['tc']):.2f} mN·m, {100 * np.nanmedian(mp['tc']) / actual['mgl']:.1f} % de mgl)")

    estado = actualizar_firmware(args, modelos, nombre, e)

    fig = graficar(nombre, t, ang, pwm, sims, e, mp, modelos, vueltas, metricas, estado, hinf, libre)
    if args.guardar:
        os.makedirs(DIR_GRAFICAS, exist_ok=True)
        base = os.path.join(DIR_GRAFICAS, f"contraste_modelo_{os.path.splitext(nombre)[0]}")
        fig.savefig(base + ".png", dpi=130, bbox_inches="tight")
        print(f"\nGuardado {base}.png (figura completa)")
        # PDF para el informe: solo los escalones medidos vs cada modelo ajustado con dinámica
        for m, th in zip(modelos, sims):
            if m["clave"] not in ("dinamico", "sin_tau_m"):
                continue
            fs = graficar_simple(t, ang, e, m, th, metricas[m["nombre"]]["rms"][0])
            ruta_pdf = f"{base}_{m['clave']}.pdf"
            fs.savefig(ruta_pdf, bbox_inches="tight")
            plt.close(fs)
            print(f"Guardado {ruta_pdf}")
        if any(m["clave"] == "sin_tau_m" for m in modelos):
            graficar_informe(t, ang, modelos, sims, f"{base}_informe.pdf")
            print(f"Guardado {base}_informe.pdf (informe: medido vs ajustado con b efectivo)")
    if not args.sin_ventana:
        plt.show()


if __name__ == "__main__":
    main()
