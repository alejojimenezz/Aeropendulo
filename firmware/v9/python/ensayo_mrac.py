"""
Estimacion de parametros del MRAC: C6 (puro) contra C7 (modificacion sigma) con el MISMO perfil,
buscando la deriva de parametros (parameter drift).

Con communicate.py corriendo (tiene el puerto serie), manda por su puerto local (127.0.0.1:8765),
igual que ensayo_simulado.py:
    1. S, Z (cero con el pendulo colgando quieto), C6, W  y  F<perfil>,<t_ms>  -> CSV de C6
    2. S, Z, C7, W  y  el mismo F                                          -> CSV de C7
Cada corrida arranca desde reposo, asi que el firmware parte de los parametros nominales
(resetMRACGains) en las dos. Despues simula las dos corridas con el modelo no lineal (misma
referencia y angulo inicial) y grafica, contra el tiempo:
    theta y referencia | kx1 | kx2 | kr | mgl estimado = mgl_ff + J*th
con C6 en naranja y C7 en azul (medido: linea llena, simulado: rayas).

En la simulacion la planta es conocida, asi que se dibuja tambien el valor IDEAL de cada parametro
(condiciones de matching del MRAC con la planta simulada):
    kx1* = -wm^2,   kx2* = -2 zm wm + b/J,   kr* = wm^2,   mgl* = mgl_real
La estimacion "buena" converge a esos valores; la deriva es que sigan moviendose (o se alejen)
aunque el error de seguimiento ya sea chico. Para la planta real el ideal no se conoce: la linea
gris es el de la planta simulada (sirve de referencia, no de verdad).

Fuentes de deriva que incluye la simulacion: ruido del gyro (filtrado como en el firmware:
mediana de 3 + EMA), cuantizacion del AS5600, friccion de Coulomb, retardo del motor y la
congelacion de la adaptacion mientras el torque satura (sin reversa, cada vez que pide tau < 0).

Metricas (consola): valor de cada parametro al final de cada repeticion del perfil y pendiente
en la segunda mitad de la corrida [unidad/min]. Con deriva, C6 sigue cambiando de repeticion en
repeticion; con C7 la pendiente deberia quedar cerca de 0. Para que la deriva se note, conviene
repetir el perfil (--repetir) o usar tramos largos.

Uso (communicate.py ya abierto en otra terminal):
    python ensayo_mrac.py                                         -> perfil por defecto, C6 y C7
    python ensayo_mrac.py --perfil 50,70 --t-ref 15 --repetir 4
Solo analizar CSV ya grabados (no hace falta el ESP32):
    python ensayo_mrac.py --csv6 ../telemetria/experimentos/secuencia_06_....csv --csv7 ..._07_....csv
Solo simular (sin placa ni CSV), por ejemplo una corrida larga para ver la deriva:
    python ensayo_mrac.py --solo-sim --perfil 60 --t-ref 600
    python ensayo_mrac.py --solo-sim --repetir 5 --ruido-gyro 0.05
"""
import argparse
import math
import os
import sys
import time
from datetime import datetime

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, DIR)
import ensayo_simulado as es   # noqa: E402  (Cliente, ensayo y parametros de la planta)

DIR_GRAFICAS = os.path.normpath(os.path.join(DIR, "..", "telemetria", "graficas"))

# ----------------------------------------------------------------------------------------
# Parametros del MRAC del firmware (mainSystem.ino / plantController.cpp)
# ----------------------------------------------------------------------------------------
WM, ZM = 2.5, 0.9
GAMMA_X, GAMMA_R, GAMMA_TH = 10.0, 10.0, 50.0
SIGMA = 1e-3
MRAC_Q1, MRAC_Q2 = 10.0, 1.0
FACTOR_COTA = 4.0
B_OVER_J_FW = 1.5               # PLANTA_B_OVER_J (para la cota de kx2)
MAX_SEQ_REFS = 20               # plantController.h: F admite como maximo 20 referencias
CUANTO_AS5600 = 360.0 / 4096.0  # resolucion del encoder [°]
ANGULO_CONTINUO_MIN = -90.0      # plantController.cpp: rango continuo -90° .. 270°

PERFIL_DEF = "50,30,70,40,80,120,90,50"
COLOR = {6: "#f47230", 7: "#257de0"}
NOMBRE = {6: "C6 MRAC puro", 7: "C7 MRAC sigma"}
PARAMS = ("kx1", "kx2", "kr", "mgl")
COLUMNA = {"kx1": "MRAC_kx1", "kx2": "MRAC_kx2", "kr": "MRAC_kr", "mgl": "MRAC_mgl"}
ETIQUETA = {"kx1": "kx1 [1/s²]", "kx2": "kx2 [1/s]", "kr": "kr [1/s²]",
            "mgl": "mgl estimado\nmgl_ff + J·th [mN·m]"}
ESCALA = {"kx1": 1.0, "kx2": 1.0, "kr": 1.0, "mgl": 1e3}
# PDF para el informe
COLOR_PDF = {6: "#d9541e", 7: "#1f5fa8"}
NOMBRE_PDF = {6: "MRAC", 7: r"MRAC-$\sigma$"}
ETIQUETA_PDF = {"kx1": r"$k_{x1}$ [s$^{-2}$]", "kx2": r"$k_{x2}$ [s$^{-1}$]", "kr": r"$k_r$ [s$^{-2}$]",
                "mgl": r"$\widehat{mgl}$ [mN·m]"}


def nominales(a):
    """Punto de partida (resetMRACGains) y destino de la fuga sigma."""
    return {"kx1": -a.wm ** 2, "kx2": -2 * a.zm * a.wm, "kr": a.wm ** 2, "mgl": es.MGL_FF}


def ideales(a):
    """Matching con la planta simulada: J th'' = tau - b th' - mgl_real sin th, tau = J v + mgl_ff sin th."""
    return {"kx1": -a.wm ** 2, "kx2": -2 * a.zm * a.wm + es.B / es.J, "kr": a.wm ** 2,
            "mgl": a.mgl_real}


# ----------------------------------------------------------------------------------------
# Simulacion del MRAC (igual que plantController::MRACController)
# ----------------------------------------------------------------------------------------
def simular_mrac(t_ref, ref_deg, th0, ctrl, a, semilla=0):
    """Simula a Ts con la referencia ref_deg(t_ref) (retencion de orden cero, sin prefiltro: W auto
    deja tau = 0 con el MRAC). Devuelve un DataFrame con t, theta, tau y los parametros."""
    TS, J = es.TS, es.J
    tau_max = es.K_TORQUE * (a.pwm / 100 * es.V_ALIM - es.V_DZ)
    n = int(round(t_ref[-1] / TS)) + 1
    t = np.arange(n) * TS
    idx = np.clip(np.searchsorted(t_ref, t, side="right") - 1, 0, len(t_ref) - 1)
    ref = np.radians(ref_deg[idx])
    ruido = a.ruido_gyro * np.random.default_rng(semilla).standard_normal(n)

    # setMRACModel: PB = P*[0;1], P = lyap(Am', diag(Q1, Q2))
    pb1 = MRAC_Q1 / (2 * a.wm ** 2)
    pb2 = (MRAC_Q2 + 2 * pb1) / (2 * 2 * a.zm * a.wm)
    nom = nominales(a)
    lim_pos = FACTOR_COTA * a.wm ** 2
    lim_vel = FACTOR_COTA * (2 * a.zm * a.wm + B_OVER_J_FW)
    lim_th = es.MGL_FF / J
    sg = a.sigma if ctrl == 7 else 0.0
    alpha = TS / (es.TAU_GYRO + TS)

    th, w, tau_m = math.radians(th0), 0.0, 0.0
    gz_hist = [0.0, 0.0]
    gz_f = 0.0
    kx1, kx2, kr, kth = nom["kx1"], nom["kx2"], nom["kr"], 0.0
    xm, xmd = th, 0.0                                     # resetMRACState
    out = {k: np.zeros(n) for k in ("theta", "tau", "kx1", "kx2", "kr", "mgl", "sat")}

    for i in range(n):
        # Sensores: AS5600 cuantizado, gyro con ruido -> mediana de 3 + EMA (update())
        th_med = math.radians(round(math.degrees(th) / CUANTO_AS5600) * CUANTO_AS5600)
        gz = w + ruido[i]
        g1, g2 = gz_hist
        gz_med = max(min(gz, g1), min(max(gz, g1), g2))   # mediana de 3
        gz_hist = [gz, gz_hist[0]]
        gz_f = alpha * gz_med + (1 - alpha) * gz_f
        r = ref[i]
        phi = math.sin(th_med)

        # 1. Ley de control + applyTorque (sin reversa: tau < 0 cuenta como saturacion inferior)
        v = kx1 * th_med + kx2 * gz_f + kr * r + kth * phi
        tau = J * v + es.MGL_FF * phi
        sat_inf = (not a.reversa) and tau < 0
        tau_lim = 0.0 if sat_inf else tau
        sat = 1 if tau_lim > tau_max else (-1 if (tau_lim < -tau_max or sat_inf) else 0)
        tau_lim = min(max(tau_lim, -tau_max), tau_max)

        # 2-3. Adaptacion, congelada mientras satura; C7 con fuga sigma hacia los nominales
        s = pb1 * (th_med - xm) + pb2 * (gz_f - xmd)
        if sat == 0:
            kx1 -= TS * a.gamma_x * (th_med * s + sg * (kx1 - nom["kx1"]))
            kx2 -= TS * a.gamma_x * (gz_f * s + sg * (kx2 - nom["kx2"]))
            kr -= TS * a.gamma_r * (r * s + sg * (kr - nom["kr"]))
            kth -= TS * a.gamma_th * (phi * s + sg * kth)
            kx1 = min(max(kx1, -lim_pos), lim_pos)
            kx2 = min(max(kx2, -lim_vel), lim_vel)
            kr = min(max(kr, -lim_pos), lim_pos)
            kth = min(max(kth, -lim_th), lim_th)

        # 4. Modelo de referencia (Euler explicito)
        xmdd = a.wm ** 2 * (r - xm) - 2 * a.zm * a.wm * xmd
        xm += TS * xmd
        xmd += TS * xmdd

        out["theta"][i], out["tau"][i], out["sat"][i] = math.degrees(th), tau, sat
        out["kx1"][i], out["kx2"][i], out["kr"][i] = kx1, kx2, kr
        out["mgl"][i] = es.MGL_FF + J * kth

        # Planta con subpasos (como ensayo_simulado.simular)
        for _ in range(8):
            dt = TS / 8
            tau_real = a.k_motor * tau_lim
            tau_m += (tau_real - tau_m) * (dt / a.lag) if a.lag > 0 else (tau_real - tau_m)
            acc = (tau_m - a.mgl_real * math.sin(th) - es.B * w) / J
            if a.fric > 0:
                if abs(w) < 1e-3 and abs(acc * J) < a.fric:
                    w, acc = 0.0, 0.0
                else:
                    acc -= a.fric * math.copysign(1.0, w if abs(w) > 1e-3 else acc) / J
            w += acc * dt
            th += w * dt

    d = pd.DataFrame(out)
    d.insert(0, "t", t)
    d["ref"] = np.degrees(ref)
    return d


# ----------------------------------------------------------------------------------------
# Datos medidos
# ----------------------------------------------------------------------------------------
def cargar_csv(ruta):
    d = pd.read_csv(ruta)
    faltan = {"Tiempo_s", "Referencia", "MRAC_kx2"} - set(d.columns)
    if faltan:
        sys.exit(f"{os.path.basename(ruta)}: no tiene {sorted(faltan)} (hace falta un CSV de experimento v9).")
    d = d[np.isfinite(d["Referencia"]) & d["MRAC_kx2"].notna()].reset_index(drop=True)
    if len(d) < 10:
        sys.exit(f"{os.path.basename(ruta)}: no hay muestras con el MRAC activo.")
    ctrl = int(d["Controlador"].dropna().iloc[0]) if "Controlador" in d else None
    ang = d["Angulo_Grados"].to_numpy(float)
    ang = np.where(ang >= ANGULO_CONTINUO_MIN + 360.0, ang - 360.0, ang)   # anguloContinuo()
    m = pd.DataFrame({"t": d["Tiempo_s"] - d["Tiempo_s"].iloc[0], "theta": ang,
                      "ref": d["Referencia"]})
    for p in PARAMS:
        m[p] = d[COLUMNA[p]]
    if "Tau_cmd" in d:
        m["tau"] = d["Tau_cmd"]
    return m, ctrl


def correr_en_placa(ctrl, a, refs):
    """Una corrida con communicate.py (reusa ensayo_simulado.ensayo). Devuelve la ruta del CSV."""
    ns = argparse.Namespace(puerto_cmd=a.puerto_cmd, sin_z=a.sin_z, ctrl=ctrl, w=None, ref=None,
                            perfil=",".join(f"{x:g}" for x in refs), t_ref=a.t_ref, t=a.t_ref)
    print(f"\n=== {NOMBRE[ctrl]} ===")
    return es.ensayo(ns)


# ----------------------------------------------------------------------------------------
# Metricas de deriva
# ----------------------------------------------------------------------------------------
def deriva(d, n_rep, t_rep):
    """Valor al final de cada repeticion y pendiente en la 2a mitad [por minuto] de cada parametro."""
    t = d["t"].to_numpy()
    res = {}
    for p in PARAMS:
        y = d[p].to_numpy() * ESCALA[p]
        fines = [float(np.interp(min(k * t_rep, t[-1]) - 0.05, t, y)) for k in range(1, n_rep + 1)]
        m = t >= t[-1] / 2
        pend = 60.0 * np.polyfit(t[m], y[m], 1)[0] if m.sum() > 50 else float("nan")
        res[p] = dict(fines=fines, pend=pend, final=y[-1])
    return res


def imprimir(titulo, res, ideal=None):
    print(f"\n  {titulo}")
    for p in PARAMS:
        r = res[p]
        fines = "  ".join(f"{v:8.3f}" for v in r["fines"])
        extra = f" | ideal {ideal[p] * ESCALA[p]:8.3f}" if ideal else ""
        print(f"    {p:>4}: fin de cada repeticion {fines} | pendiente 2a mitad "
              f"{r['pend']:+8.4f} /min{extra}")


# ----------------------------------------------------------------------------------------
# Grafica
# ----------------------------------------------------------------------------------------
def graficar(corridas, a, n_rep, t_rep, titulo, png):
    """corridas: lista de (ctrl, tipo, DataFrame) con tipo 'medido' o 'simulado'."""
    fig, ax = plt.subplots(len(PARAMS) + 1, 1, figsize=(12, 11), sharex=True,
                           gridspec_kw=dict(height_ratios=[2.2] + [1] * len(PARAMS)))
    nom, ide = nominales(a), ideales(a)
    ref_dibujada = False
    for ctrl, tipo, d in corridas:
        ls = "-" if tipo == "medido" else "--"
        lw = 1.3 if tipo == "medido" else 1.1
        lab = f"{NOMBRE[ctrl]} {tipo}"
        if not ref_dibujada:
            ax[0].step(d["t"], d["ref"], where="post", color="#8a8a8a", lw=1, ls=":", label="referencia")
            ref_dibujada = True
        ax[0].plot(d["t"], d["theta"], color=COLOR[ctrl], ls=ls, lw=lw, label=lab)
        for k, p in enumerate(PARAMS, start=1):
            ax[k].plot(d["t"], d[p] * ESCALA[p], color=COLOR[ctrl], ls=ls, lw=lw, label=lab)
    for k, p in enumerate(PARAMS, start=1):
        ax[k].axhline(nom[p] * ESCALA[p], color="#8a8a8a", lw=0.8, ls=":", label="nominal (inicio)")
        ax[k].axhline(ide[p] * ESCALA[p], color="#2b2b2b", lw=0.9, ls="-.", label="ideal (planta sim.)")
        ax[k].set_ylabel(ETIQUETA[p], fontsize=9)
    ax[0].set_ylabel("θ [°]")
    for a_ in ax:
        for k in range(1, n_rep):
            a_.axvline(k * t_rep, color="#bbbbbb", lw=0.7)
        a_.grid(True, color="#e2e2e2", lw=0.6)
        a_.spines[["top", "right"]].set_visible(False)
    h, l = ax[0].get_legend_handles_labels()
    ax[0].legend(h, l, frameon=False, fontsize=8, ncol=3, loc="best")
    h, l = ax[1].get_legend_handles_labels()
    ax[1].legend(dict(zip(l, h)).values(), dict(zip(l, h)).keys(), frameon=False, fontsize=7.5,
                 ncol=3, loc="best")
    ax[-1].set_xlabel("Tiempo [s]")
    fig.suptitle(titulo, fontsize=10)
    fig.tight_layout()
    fig.savefig(png, dpi=130)
    print(f"\nGrafica: {png}")
    graficar_pdf(corridas, a, n_rep, t_rep, os.path.splitext(png)[0] + ".pdf")
    if not a.no_mostrar:
        plt.show()


def graficar_pdf(corridas, a, n_rep, t_rep, ruta_pdf):
    """La misma figura, compacta para el informe (menos de media pagina con el ancho del texto):
    theta a todo el ancho y los cuatro parametros en una cuadricula 2x2 debajo, una sola leyenda
    arriba, sin titulos ni anotaciones. Estilo ensayo_simulado.ESTILO_PDF; medido: linea llena,
    simulado: rayas."""
    from matplotlib.lines import Line2D
    from matplotlib.ticker import MaxNLocator
    nom, ide = nominales(a), ideales(a)
    with plt.rc_context({**es.ESTILO_PDF, "font.size": 7.5, "axes.labelsize": 7.5,
                         "xtick.labelsize": 6.5, "ytick.labelsize": 6.5, "legend.fontsize": 7}):
        fig = plt.figure(figsize=(6.3, 4.2))
        g = fig.add_gridspec(3, 2, height_ratios=[1.45, 1, 1], hspace=0.16, wspace=0.24)
        ax_th = fig.add_subplot(g[0, :])
        ax_p = [fig.add_subplot(g[1 + k // 2, k % 2], sharex=ax_th) for k in range(len(PARAMS))]
        ax = [ax_th] + ax_p

        d0 = corridas[0][2]
        ax_th.step(d0["t"], d0["ref"], where="post", color="0.45", lw=0.6, ls="--")
        for ctrl, tipo, d in corridas:
            ls = "-" if tipo == "medido" else (0, (3.5, 1.5))
            lw = 0.75 if tipo == "medido" else 0.65
            ax_th.plot(d["t"], d["theta"], color=COLOR_PDF[ctrl], ls=ls, lw=lw)
            for axp, p in zip(ax_p, PARAMS):
                axp.plot(d["t"], d[p] * ESCALA[p], color=COLOR_PDF[ctrl], ls=ls, lw=lw)
        for axp, p in zip(ax_p, PARAMS):
            axp.axhline(nom[p] * ESCALA[p], color="0.55", lw=0.55, ls=":")
            axp.axhline(ide[p] * ESCALA[p], color="0.2", lw=0.55, ls="-.")
            axp.set_ylabel(ETIQUETA_PDF[p])
            axp.yaxis.set_major_locator(MaxNLocator(3))
        ax_th.set_ylabel(r"$\theta$ [°]")
        ax_th.yaxis.set_major_locator(MaxNLocator(4))
        ax_th.set_xlim(float(d0["t"].iloc[0]), max(float(d["t"].iloc[-1]) for _, _, d in corridas))
        for axx in ax[:-2]:
            axx.tick_params(labelbottom=False)
        for axx in ax[-2:]:
            axx.set_xlabel("Tiempo [s]")
        for axx in ax:
            for j in range(1, n_rep):                     # fin de cada repeticion del perfil
                axx.axvline(j * t_rep, color="0.75", lw=0.4)
            es.ejes_pdf(axx, leyenda=False)
        fig.align_ylabels([ax_p[0], ax_p[2]])
        fig.align_ylabels([ax_p[1], ax_p[3]])

        # Una sola leyenda para toda la figura, encima del panel de theta
        # (se llena por columnas: Referencia/Nominal, luego medido/simulado de cada controlador, Ideal)
        h = [Line2D([], [], color="0.45", lw=0.9, ls="--", label="Referencia"),
             Line2D([], [], color="0.55", lw=0.9, ls=":", label="Nominal")]
        for ctrl, tipo, _ in corridas:
            h.append(Line2D([], [], color=COLOR_PDF[ctrl], lw=1.0, ls="-" if tipo == "medido" else (0, (3.5, 1.5)),
                            label=f"{NOMBRE_PDF[ctrl]} {tipo}"))
        h.append(Line2D([], [], color="0.2", lw=0.9, ls="-.", label="Ideal"))
        ax_th.legend(handles=h, loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=4 if len(h) > 6 else len(h),
                     frameon=False, handlelength=2.2, columnspacing=1.4, borderaxespad=0.15)
        fig.savefig(ruta_pdf)
        plt.close(fig)
    print(f"PDF (informe): {ruta_pdf}")


# ----------------------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="MRAC C6 vs C7: estimacion de parametros y deriva")
    ap.add_argument("--perfil", default=PERFIL_DEF, help=f"referencias a1,a2,... [°] (default {PERFIL_DEF})")
    ap.add_argument("--t-ref", type=float, default=10.0, help="tiempo por referencia [s]")
    ap.add_argument("--repetir", type=int, default=1, help="repeticiones del perfil (max. 20 refs en total)")
    ap.add_argument("--csv6", help="no ensayar: CSV de experimento ya grabado con C6")
    ap.add_argument("--csv7", help="no ensayar: CSV de experimento ya grabado con C7")
    ap.add_argument("--solo-sim", action="store_true", help="sin placa ni CSV: solo simular C6 y C7")
    ap.add_argument("--th0", type=float, default=0.0, help="angulo inicial con --solo-sim [°]")
    ap.add_argument("--sin-sim", action="store_true", help="no simular (solo datos medidos)")
    ap.add_argument("--sin-z", action="store_true", help="no recalibrar el cero antes de cada corrida")
    ap.add_argument("--pausa", type=float, default=15.0,
                    help="con --sin-z: espera entre corridas para que el pendulo quede quieto [s]")
    ap.add_argument("--puerto-cmd", type=int, default=8765)
    # Planta simulada
    ap.add_argument("--mgl-real", type=float, default=es.MGL_FF, help="mgl de la planta simulada [N m]")
    ap.add_argument("--lag", type=float, default=0.05, help="constante del motor [s]")
    ap.add_argument("--fric", type=float, default=3e-4, help="friccion de Coulomb [N m]")
    ap.add_argument("--k-motor", type=float, default=1.0, help="torque real / torque del modelo del firmware")
    ap.add_argument("--ruido-gyro", type=float, default=0.03,
                    help="desvio del ruido del gyro [rad/s] (medido con motor: 0.02-0.04)")
    ap.add_argument("--pwm", type=float, default=100.0, help="PWM maximo [%%] (F usa 100)")
    ap.add_argument("--reversa", action="store_true", default=es.REVERSA, help="simular con reversa")
    ap.add_argument("--semilla", type=int, default=0, help="semilla del ruido (la misma para C6 y C7)")
    # MRAC (deben coincidir con el firmware; cambiarlos si se usaron los comandos M / N)
    ap.add_argument("--wm", type=float, default=WM)
    ap.add_argument("--zm", type=float, default=ZM)
    ap.add_argument("--gamma-x", type=float, default=GAMMA_X)
    ap.add_argument("--gamma-r", type=float, default=GAMMA_R)
    ap.add_argument("--gamma-th", type=float, default=GAMMA_TH)
    ap.add_argument("--sigma", type=float, default=SIGMA)
    ap.add_argument("--no-mostrar", action="store_true", help="solo guardar el PNG y el PDF")
    a = ap.parse_args()

    base = [float(x) for x in a.perfil.split(",")]
    refs = base * max(1, a.repetir)
    n_rep = max(1, a.repetir)
    t_rep = len(base) * a.t_ref

    # 1. Datos: placa, CSV o nada
    medidos = {}
    if a.csv6 or a.csv7:
        for ctrl, ruta in ((6, a.csv6), (7, a.csv7)):
            if ruta:
                medidos[ctrl] = (ruta, *cargar_csv(ruta))
    elif not a.solo_sim:
        if len(refs) > MAX_SEQ_REFS:
            ap.error(f"F admite {MAX_SEQ_REFS} referencias como maximo y el perfil repetido tiene "
                     f"{len(refs)}: baja --repetir o alarga --t-ref")
        for k, ctrl in enumerate((6, 7)):
            if k > 0 and a.sin_z:
                print(f"\nEsperando {a.pausa:g} s a que el pendulo quede quieto...")
                time.sleep(a.pausa)
            ruta = correr_en_placa(ctrl, a, refs)
            medidos[ctrl] = (ruta, *cargar_csv(ruta))

    for ctrl, (ruta, d, c_csv) in medidos.items():
        if c_csv is not None and c_csv != ctrl:
            print(f"Aviso: {os.path.basename(ruta)} dice Controlador = C{c_csv}, no C{ctrl}.")

    # Con CSV, el perfil y las repeticiones salen de los datos si no se pasaron
    if medidos and (a.csv6 or a.csv7):
        d0 = next(iter(medidos.values()))[1]
        dur = float(d0["t"].iloc[-1])
        t_rep = min(t_rep, dur) if n_rep > 1 else dur

    # 2. Simulacion de cada corrida (misma referencia y angulo inicial que el CSV)
    corridas = []
    sims = {}
    if not a.sin_sim:
        for ctrl in (6, 7):
            if ctrl in medidos:
                d = medidos[ctrl][1]
                t_r, r_r, th0 = d["t"].to_numpy(), d["ref"].to_numpy(), float(d["theta"].iloc[0])
            elif a.solo_sim or not medidos:
                t_r = np.arange(len(refs) + 1) * a.t_ref
                r_r = np.array(refs + [refs[-1]], float)
                th0 = a.th0
            else:
                continue
            print(f"Simulando {NOMBRE[ctrl]} ({t_r[-1]:.0f} s)...")
            sims[ctrl] = simular_mrac(t_r, r_r, th0, ctrl, a, a.semilla)

    for ctrl in (6, 7):
        if ctrl in medidos:
            corridas.append((ctrl, "medido", medidos[ctrl][1]))
        if ctrl in sims:
            corridas.append((ctrl, "simulado", sims[ctrl]))
    if not corridas:
        sys.exit("Nada que graficar.")

    # 3. Metricas
    ide = ideales(a)
    print("\nParametros (mgl en mN m). Deriva: pendiente != 0 cuando el seguimiento ya es bueno, o "
          "valores que siguen cambiando de una repeticion a la siguiente.")
    for ctrl, tipo, d in corridas:
        imprimir(f"{NOMBRE[ctrl]} {tipo}", deriva(d, n_rep, t_rep), ide if tipo == "simulado" else None)
    for tipo in ("medido", "simulado"):
        r = {c: deriva(d, n_rep, t_rep) for c, t_, d in corridas if t_ == tipo}
        if 6 in r and 7 in r:
            print(f"\n  {tipo}: |pendiente| C6 / C7 -> " + "  ".join(
                f"{p} {abs(r[6][p]['pend']):.4f}/{abs(r[7][p]['pend']):.4f}" for p in PARAMS))

    # 4. Grafica
    if medidos:
        ruta0 = next(iter(medidos.values()))[0]
        png = os.path.splitext(ruta0)[0] + "_mrac_C6_C7.png"
        fuente = " + ".join(os.path.basename(v[0]) for v in medidos.values())
    else:
        os.makedirs(DIR_GRAFICAS, exist_ok=True)
        png = os.path.join(DIR_GRAFICAS, f"mrac_sim_C6_C7_{datetime.now():%Y-%m-%d_%H-%M-%S}.png")
        fuente = f"solo simulación, perfil {a.perfil} × {n_rep}, {a.t_ref:g} s por referencia"
    titulo = (f"MRAC C6 (puro) vs C7 (σ = {a.sigma:g}) — {fuente}\n"
              f"γx {a.gamma_x:g}, γr {a.gamma_r:g}, γθ {a.gamma_th:g}, wm {a.wm:g}, zm {a.zm:g} | "
              f"sim: mgl real {a.mgl_real * 1e3:.2f} mN·m (ff {es.MGL_FF * 1e3:.2f}), motor "
              f"{a.lag * 1e3:.0f} ms, fricción {a.fric * 1e3:g} mN·m, ruido gyro {a.ruido_gyro:g} rad/s")
    graficar(corridas, a, n_rep, t_rep, titulo, png)


if __name__ == "__main__":
    main()
