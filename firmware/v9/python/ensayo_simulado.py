"""
Ensayo en la planta real + la misma corrida simulada, en una grafica.

Con communicate.py corriendo (tiene el puerto serie), este script le manda los comandos por su
puerto local (127.0.0.1:8765):
    1. S y calibrar el cero (Z) con el pendulo colgando quieto
    2. C<n> (controlador) y W (prefiltro)
    3. F<ref>,<t_ms> (--ref, secuencia de un elemento)   o   F<a1>,..,<an>,<t_ms>  (--perfil)
    4. S al terminar
Despues lee el CSV de experimento que grabo communicate.py, simula la MISMA corrida (mismo angulo
inicial, misma referencia en el tiempo, mismo controlador y prefiltro) con el modelo no lineal y
grafica medido vs simulado.

Simulacion (igual que plantController.cpp):
    planta   J th'' + b th' + mgl_real sin th = tau_motor (+ friccion de Coulomb)
    motor    1er orden de --lag s, saturado en tau_max(pwm); sin reversa: tau >= 0
    control  feedforward mgl_ff*sin(th) + PID (C0), H-inf (C1..C4, coeficientes de plantController.h)
             o LQR (C5), con el anti-windup y el prefiltro del firmware. El MRAC (C6, C7 sigma) se
             simula con ensayo_mrac.simular_mrac (parametros por defecto de ese script, ruido de gyro
             incluido); su "referencia filtrada" es el modelo de referencia, que no se dibuja.

Uso (communicate.py ya abierto en otra terminal):
    python ensayo_simulado.py --ctrl 2 --ref 70 --t 15
    python ensayo_simulado.py --ctrl 2 --perfil 50,30,70,40,80 --t-ref 10
    python ensayo_simulado.py --ctrl 0 --perfil 50,70 --t-ref 8 --w 0 --sin-z
Solo simular y graficar un CSV ya grabado (no hace falta el ESP32):
    python ensayo_simulado.py --csv ../telemetria/experimentos/secuencia_03_....csv
"""
import argparse
import os
import socket
import sys
import time

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(DIR, "analisis"))
import simular_hinf as sh   # noqa: E402  (coeficientes H-inf de plantController.h)

# ----------------------------------------------------------------------------------------
# Parametros del firmware (plantController.cpp / mainSystem.ino)
# ----------------------------------------------------------------------------------------
TS = 0.004
J = 4.4823e-4
B = 6.75e-4
MGL_FF = 0.0099          # _mgl: el que usa la compensacion de gravedad
K_TORQUE = 0.003663      # _kTorque
V_DZ = 0.4562            # _vDeadZone
V_ALIM = 5.3             # _plantVoltage
TAU_GYRO = 1.35e-3
AW = 2.5                 # limite del integrador: AW * torque maximo
PID = (27.0, 27.0, 7.5)  # KP/KI/KD_INICIAL
LQR = (0.01581, 0.005623)  # LQR_K1/K2_INICIAL [N m/rad, N m s/rad] (Q = diag(10, 1) del MRAC, R = 4e4)
LQR_TAU_PREFILTRO = 0.5    # prefiltro automatico del LQR [s]
REVERSA = False          # PERMITIR_REVERSA
NOMBRES = {0: "PID", 1: "H-inf skst", 2: "H-inf skst2", 3: "H-inf retardo", 4: "H-inf rapido",
           5: "LQR", 6: "MRAC", 7: "MRAC sigma"}


# ----------------------------------------------------------------------------------------
# Comunicacion con communicate.py
# ----------------------------------------------------------------------------------------
class Cliente:
    def __init__(self, puerto):
        try:
            self.sock = socket.create_connection(("127.0.0.1", puerto), timeout=5)
        except OSError:
            sys.exit(f"No se pudo conectar a 127.0.0.1:{puerto}. ¿Esta corriendo communicate.py "
                     "(v9, con el puerto de comandos)?")
        self.f = self.sock.makefile("rw", encoding="utf-8", newline="\n")

    def pedir(self, linea):
        self.f.write(linea + "\n")
        self.f.flush()
        return self.f.readline().strip()

    def cmd(self, linea, espera=0.3):
        r = self.pedir(linea)
        if r != "OK":
            sys.exit(f"'{linea}' -> {r}")
        print(f"  > {linea}")
        time.sleep(espera)

    def ultimo(self):
        ruta, _, n = self.pedir("?ULTIMO").partition("|")
        return ruta or None, int(n or 0)

    def grabando(self):
        return self.pedir("?GRABANDO") == "1"


def ensayo(args):
    cli = Cliente(args.puerto_cmd)
    cli.cmd("S", 0.5)
    if not args.sin_z:
        input("\nCalibrar el cero: deja el pendulo COLGANDO QUIETO y presiona Enter...")
        cli.cmd("Z", 1.0)
    cli.cmd(f"C{args.ctrl}")
    cli.cmd("W" if args.w is None else f"W{args.w:g}")

    previo, _ = cli.ultimo()
    # Siempre con F: con P el firmware deja estado = 0 y communicate.py no abre CSV de experimento.
    # Una referencia unica es una secuencia de un elemento (F<ref>,<t_ms>). F usa PWM maximo 100 %.
    if args.perfil:
        refs, t_ref = [float(x) for x in args.perfil.split(",")], args.t_ref
    else:
        refs, t_ref = [args.ref], args.t
    dur = len(refs) * t_ref
    cli.cmd(f"F{','.join(f'{a:g}' for a in refs)},{int(t_ref * 1000)}", 0)

    print(f"\nEnsayo en curso ({dur:.0f} s). Ctrl+C manda S y aborta.")
    t0 = time.time()
    try:
        while time.time() - t0 < 5 and not cli.grabando():
            time.sleep(0.1)
        if not cli.grabando():
            cli.cmd("S")
            sys.exit("El ESP32 no arranco el ensayo (no se abrio ningun CSV de experimento).")
        while time.time() - t0 < dur + 30:
            if not cli.grabando():                        # la secuencia termino sola
                break
            time.sleep(0.2)
    except KeyboardInterrupt:
        cli.cmd("S")
        sys.exit("\nAbortado.")
    cli.cmd("S", 0)
    for _ in range(50):                                   # espera a que se cierre el CSV
        ruta, n = cli.ultimo()
        if ruta and ruta != previo:
            print(f"CSV: {ruta} ({n} muestras)")
            return ruta
        time.sleep(0.1)
    sys.exit("No aparecio el CSV del ensayo.")


# ----------------------------------------------------------------------------------------
# Simulacion de la misma corrida
# ----------------------------------------------------------------------------------------
def simular(t_dat, ref_dat, th0, ctrl, w, pwm, mgl_real, lag, fric, reversa, k_motor=1.0):
    """Simula a Ts con la referencia (setpoint) registrada. Devuelve t, theta[°], ref filtrada[°], tau_cmd."""
    tau_max = K_TORQUE * (pwm / 100 * V_ALIM - V_DZ)
    n = int(round(t_dat[-1] / TS)) + 1
    t = np.arange(n) * TS
    idx = np.clip(np.searchsorted(t_dat, t, side="right") - 1, 0, len(t_dat) - 1)
    ref = ref_dat[idx]                                    # retencion de orden cero del setpoint

    if ctrl == 0:
        Kp, Ki, Kd = PID
        tau_w, orden = (Kp / Ki if Ki > 0 else 0.0) if w is None else w, 1
        max_int = AW * tau_max / (J * Ki) if Ki > 0 else 0.0
        alpha = TS / (TAU_GYRO + TS)
    elif ctrl == 5:
        K1, K2 = LQR
        tau_w, orden = (LQR_TAU_PREFILTRO if w is None else w), 1
        alpha = TS / (TAU_GYRO + TS)
    else:
        c = sh.leer_coeficientes()[ctrl - 1]
        tau_w, orden = (c["tau_pref"] if w is None else w), c["orden_pref"]
        lim_xs = AW * tau_max / abs(c["cS"])
        signo_modo = 1.0 if c["cS"] >= 0 else -1.0
        xs, xf = 0.0, np.zeros(c["nF"])

    th, wv, tau_m = np.radians(th0), 0.0, 0.0
    rf = rf1 = th0
    integ, gz, sat = 0.0, 0.0, 0
    th_o, rf_o, tau_o = np.zeros(n), np.zeros(n), np.zeros(n)
    for i in range(n):
        if tau_w > 0:                                     # prefiltro (plantController::update)
            a = TS / (tau_w + TS)
            if orden == 2:
                rf1 += (ref[i] - rf1) * a
                rf += (rf1 - rf) * a
            else:
                rf += (ref[i] - rf) * a
        else:
            rf = ref[i]
        e = np.radians(rf) - th
        ff = MGL_FF * np.sin(th)
        if ctrl == 0:
            gz = alpha * wv + (1 - alpha) * gz
            if Ki > 0:
                if sat * e <= 0:
                    integ += e * TS
                integ = np.clip(integ, -max_int, max_int)
            tau = J * (Kp * e + Ki * integ - Kd * gz) + ff
        elif ctrl == 5:                                   # LQRcontroller()
            gz = alpha * wv + (1 - alpha) * gz
            tau = K1 * e - K2 * gz + ff
        else:
            uK = c["D"] * e + c["cS"] * xs + c["CF"] @ xf
            tau = c["k0"] * e + uK + ff
        # applyTorque: saturacion (y sin reversa, tau >= 0)
        sat_inf = (not reversa) and tau < 0
        tau_lim = 0.0 if sat_inf else tau
        sat = 1 if tau_lim > tau_max else (-1 if (tau_lim < -tau_max or sat_inf) else 0)
        tau_lim = float(np.clip(tau_lim, -tau_max, tau_max))
        if 1 <= ctrl <= 4:                                # estados del H-inf despues de la salida
            if sat * e * signo_modo <= 0:
                xs = c["aS"] * xs + c["bS"] * e
            xs = float(np.clip(xs, -lim_xs, lim_xs))
            xf = c["AF"] @ xf + c["BF"] * e
        th_o[i], rf_o[i], tau_o[i] = np.degrees(th), rf, tau
        for _ in range(8):                                # planta con subpasos
            dt = TS / 8
            tau_real = k_motor * tau_lim                  # torque real / torque del modelo del motor
            tau_m += (tau_real - tau_m) * (dt / lag) if lag > 0 else (tau_real - tau_m)
            acc = (tau_m - mgl_real * np.sin(th) - B * wv) / J
            if fric > 0:
                if abs(wv) < 1e-3 and abs(acc * J) < fric:
                    wv, acc = 0.0, 0.0
                else:
                    acc -= fric * np.sign(wv if abs(wv) > 1e-3 else acc) / J
            wv += acc * dt
            th += wv * dt
    return t, th_o, (rf_o if tau_w > 0 else None), tau_o, tau_max   # sin prefiltro: ref. filtrada = ref.


def simular_mrac(t_dat, ref_dat, th0, ctrl, pwm, mgl_real, lag, fric, reversa, k_motor=1.0):
    """C6/C7 con ensayo_mrac.simular_mrac (misma interfaz de salida que simular; sin ref. filtrada)."""
    from types import SimpleNamespace
    import ensayo_mrac as em                              # importa este modulo: import diferido
    a = SimpleNamespace(wm=em.WM, zm=em.ZM, gamma_x=em.GAMMA_X, gamma_r=em.GAMMA_R,
                        gamma_th=em.GAMMA_TH, sigma=em.SIGMA, ruido_gyro=0.03, pwm=pwm,
                        mgl_real=mgl_real, lag=lag, fric=fric, reversa=reversa, k_motor=k_motor)
    d = em.simular_mrac(t_dat, ref_dat, th0, ctrl, a)
    tau_max = K_TORQUE * (pwm / 100 * V_ALIM - V_DZ)
    return d["t"].to_numpy(), d["theta"].to_numpy(), None, d["tau"].to_numpy(), tau_max


def metricas_escalones(t, th, ref):
    """Sobrepico [°] y asentamiento a +-1° [s] de cada cambio de referencia. El primer tramo cuenta
    como escalon desde el angulo inicial (con --ref es el unico)."""
    ref = np.asarray(ref, float).copy()
    ref = np.concatenate(([th[0]], ref))
    th = np.concatenate(([th[0]], th))
    t = np.concatenate(([t[0]], t))
    cambios = np.flatnonzero(np.abs(np.diff(ref)) > 1e-6) + 1
    limites = list(cambios) + [len(t)]
    out = []
    for k, i0 in enumerate(cambios):
        i1 = limites[k + 1]
        r0, r1 = ref[i0 - 1], ref[i0]
        y = th[i0:i1]
        os_ = max(0.0, np.max(np.sign(r1 - r0) * (y - r1)))
        fuera = np.flatnonzero(np.abs(y - r1) > 1.0)
        ts = (t[i0 + fuera[-1]] - t[i0] + TS) if len(fuera) else 0.0
        if len(fuera) and fuera[-1] == len(y) - 1:
            ts = np.inf
        out.append((r0, r1, os_, ts))
    return out


# Estilo del PDF para el informe: serif tipo LaTeX, trazos finos, ancho de una columna de texto
ESTILO_PDF = {
    "font.family": "serif",
    "font.serif": ["STIX Two Text", "STIXGeneral", "DejaVu Serif"],
    "mathtext.fontset": "stix",
    "font.size": 8.5,
    "axes.labelsize": 8.5,
    "legend.fontsize": 7.5,
    "xtick.labelsize": 7.5,
    "ytick.labelsize": 7.5,
    "axes.linewidth": 0.5,
    "xtick.major.width": 0.5,
    "ytick.major.width": 0.5,
    "xtick.major.size": 2.5,
    "ytick.major.size": 2.5,
    "xtick.direction": "in",
    "ytick.direction": "in",
    "lines.solid_capstyle": "round",
    "pdf.fonttype": 42,                                   # fuentes TrueType embebidas (texto seleccionable)
    "savefig.bbox": "tight",
    "savefig.pad_inches": 0.02,
}


def ejes_pdf(a, leyenda=True, **kw):
    """Rejilla tenue, sin bordes arriba/derecha y leyenda sin marco (para las figuras del informe)."""
    a.grid(True, color="0.88", lw=0.35)
    a.set_axisbelow(True)
    a.spines[["top", "right"]].set_visible(False)
    if not leyenda:
        return
    opciones = dict(frameon=False, ncol=4, loc="best", handlelength=1.8, columnspacing=1.2, borderaxespad=0.2)
    leg = a.legend(**{**opciones, **kw})
    for h in leg.legend_handles:                          # muestras de la leyenda legibles aunque el trazo sea fino
        h.set_linewidth(max(h.get_linewidth(), 0.9))


def graficar_pdf(ruta_pdf, t_dat, th_dat, ref_dat, tau_dat, sim):
    """Angulo y torque de la figura de pantalla (sin el panel del error), sin titulos ni anotaciones: solo ejes y leyendas."""
    with plt.rc_context(ESTILO_PDF):
        fig, ax = plt.subplots(2, 1, figsize=(6.3, 3.8), sharex=True,
                               gridspec_kw=dict(height_ratios=[3, 2], hspace=0.12))
        ax[0].plot(t_dat, ref_dat, color="0.45", lw=0.7, ls="--", label="Referencia")
        if sim:
            t, th, rf, tau, tau_max = sim
            if rf is not None:
                ax[0].plot(t, rf, color="0.45", lw=0.6, ls=":", label="Referencia filtrada")
        ax[0].plot(t_dat, th_dat, color="#1f5fa8", lw=0.9, label="Medido")
        if sim:
            ax[0].plot(t, th, color="#d9541e", lw=0.9, label="Simulado")
        ax[0].set_ylabel(r"$\theta$ [°]")

        if tau_dat is not None:
            ax[1].plot(t_dat, tau_dat * 1e3, color="#1f5fa8", lw=0.6, label="Medido")
        if sim:
            ax[1].plot(t, tau * 1e3, color="#d9541e", lw=0.6, label="Simulado")
            ax[1].axhline(tau_max * 1e3, color="0.3", lw=0.5, ls="--", label=r"$\tau_{\max}$")
            ax[1].axhline(0, color="0.3", lw=0.4)
        ax[1].set_ylabel(r"$\tau$ [mN·m]")

        ax[-1].set_xlabel("Tiempo [s]")
        ax[-1].set_xlim(t_dat[0], t_dat[-1])
        for a in ax:
            ejes_pdf(a)
        fig.align_ylabels(ax)
        fig.savefig(ruta_pdf)
        plt.close(fig)


def graficar(ruta, args):
    d = pd.read_csv(ruta)
    d = d[np.isfinite(d["Referencia"])].reset_index(drop=True)
    if len(d) < 10:
        sys.exit(f"{ruta}: el CSV tiene muy pocas muestras con referencia.")
    t_dat = d["Tiempo_s"].to_numpy() - d["Tiempo_s"].iloc[0]
    th_dat = d["Angulo_Grados"].to_numpy(float)
    th_dat = np.where(th_dat >= 270.0, th_dat - 360.0, th_dat)   # anguloContinuo(): rango -90° .. 270°
    ref_dat = d["Referencia"].to_numpy()
    ctrl = args.ctrl if args.ctrl is not None else int(d["Controlador"].dropna().iloc[0])
    nombre = NOMBRES.get(ctrl, f"C{ctrl}")

    sim = None
    if ctrl <= 5:
        sim = simular(t_dat, ref_dat, th_dat[0], ctrl, args.w, args.pwm, args.mgl_real, args.lag,
                      args.fric, args.reversa, args.k_motor)
    elif ctrl in (6, 7):
        if args.w:
            print(f"Aviso: el MRAC se simula sin prefiltro (W auto = 0); se ignora --w {args.w:g}.")
        sim = simular_mrac(t_dat, ref_dat, th_dat[0], ctrl, args.pwm, args.mgl_real, args.lag,
                           args.fric, args.reversa, args.k_motor)
    else:
        print(f"C{ctrl} ({nombre}) no se simula: solo se grafican los datos.")

    fig, ax = plt.subplots(3, 1, figsize=(11, 8.5), sharex=True,
                           gridspec_kw=dict(height_ratios=[3, 2, 1.4]))
    ax[0].plot(t_dat, ref_dat, color="#8a8a8a", lw=1, ls="--", label="referencia")
    ax[0].plot(t_dat, th_dat, color="#257de0", lw=1.4, label="medido")
    if sim:
        t, th, rf, tau, tau_max = sim
        if rf is not None:
            ax[0].plot(t, rf, color="#8a8a8a", lw=0.9, ls=":", label="ref. filtrada (sim)")
        ax[0].plot(t, th, color="#f47230", lw=1.4, label="simulado")
    ax[0].set_ylabel("θ [°]")
    ax[0].legend(frameon=False, fontsize=8, ncol=4, loc="best")

    if "Tau_cmd" in d:
        ax[1].plot(t_dat, d["Tau_cmd"] * 1e3, color="#257de0", lw=1, label="τ pedido medido")
    if sim:
        ax[1].plot(t, tau * 1e3, color="#f47230", lw=1, label="τ pedido simulado")
        ax[1].axhline(tau_max * 1e3, color="#c0392b", lw=0.8, ls="--", label="τ máx")
        ax[1].axhline(0, color="#c0392b", lw=0.8, ls="--")
    ax[1].set_ylabel("τ [mN·m]")
    ax[1].legend(frameon=False, fontsize=8, ncol=3, loc="best")

    if sim:
        th_sim_en_dat = np.interp(t_dat, t, th)
        dif = th_dat - th_sim_en_dat
        ax[2].plot(t_dat, dif, color="#6a4ce2", lw=1)
        ax[2].axhline(0, color="#8a8a8a", lw=0.6)
        rmse = float(np.sqrt(np.mean(dif ** 2)))
        ax[2].set_title(f"medido − simulado (RMSE {rmse:.2f}°)", fontsize=9, loc="left")
    ax[2].set_ylabel("Δθ [°]")
    ax[2].set_xlabel("Tiempo [s]")
    for a in ax:
        a.grid(True, color="#dddddd", lw=0.6)
        a.spines[["top", "right"]].set_visible(False)
    w_txt = "auto" if args.w is None else f"{args.w:g} s"
    fig.suptitle(f"C{ctrl} {nombre} — {os.path.basename(ruta)}\n"
                 f"simulación: mgl real {args.mgl_real:g} (ff {MGL_FF:g}), motor {args.lag * 1e3:.0f} ms, "
                 f"fricción {args.fric * 1e3:g} mN·m, k motor x{args.k_motor:g}, prefiltro {w_txt}, PWM máx {args.pwm:g} %", fontsize=10)
    fig.tight_layout()

    print(f"\nC{ctrl} {nombre}: {os.path.basename(ruta)}")
    med = metricas_escalones(t_dat, th_dat, ref_dat)
    if sim:
        simm = metricas_escalones(t, th, np.interp(t, t_dat, ref_dat))
        print(f"  {'escalón':>12}   {'sobrepico med / sim [°]':>24}   {'ts ±1° med / sim [s]':>22}")
        for (r0, r1, o1, s1), (_, _, o2, s2) in zip(med, simm):
            print(f"  {r0:5.0f}→{r1:<5.0f}   {o1:10.2f} / {o2:<10.2f}   {s1:9.2f} / {s2:<9.2f}")
        print(f"  RMSE medido − simulado: {rmse:.2f}°")
    png = os.path.splitext(ruta)[0] + "_vs_sim.png"
    fig.savefig(png, dpi=130)
    print(f"  Grafica: {png}")
    pdf = os.path.splitext(ruta)[0] + "_vs_sim.pdf"
    graficar_pdf(pdf, t_dat, th_dat, ref_dat, d["Tau_cmd"].to_numpy() if "Tau_cmd" in d else None, sim)
    print(f"  PDF (informe): {pdf}")
    if not args.no_mostrar:
        plt.show()


def main():
    ap = argparse.ArgumentParser(description="Ensayo con communicate.py + simulacion de la misma corrida")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--ref", type=float, help="referencia unica [°] (comando P)")
    g.add_argument("--perfil", help="perfil de referencias a1,a2,... [°] (comando F)")
    g.add_argument("--csv", help="no ensayar: simular y graficar este CSV de experimento")
    ap.add_argument("--ctrl", type=int, help="controlador C<n> (en --csv, por defecto el del CSV)")
    ap.add_argument("--t", type=float, default=15.0, help="duracion con --ref [s]")
    ap.add_argument("--t-ref", type=float, default=10.0, help="tiempo por referencia con --perfil [s]")
    ap.add_argument("--w", type=float, help="prefiltro [s] (W<tau>); sin esto, W auto")
    ap.add_argument("--pwm", type=float, default=100.0, help="PWM maximo de la simulacion [%%] (F usa 100)")
    ap.add_argument("--sin-z", action="store_true", help="no recalibrar el cero")
    ap.add_argument("--puerto-cmd", type=int, default=8765)
    ap.add_argument("--mgl-real", type=float, default=MGL_FF, help="mgl de la planta simulada [N m]")
    ap.add_argument("--lag", type=float, default=0.05, help="constante del motor en la simulacion [s]")
    ap.add_argument("--fric", type=float, default=3e-4, help="friccion de Coulomb en la simulacion [N m]")
    ap.add_argument("--k-motor", type=float, default=1.0,
                    help="torque real / torque del modelo del firmware (_kTorque) en la simulacion")
    ap.add_argument("--reversa", action="store_true", default=REVERSA, help="simular con reversa permitida")
    ap.add_argument("--no-mostrar", action="store_true", help="solo guardar el PNG y el PDF")
    args = ap.parse_args()

    if args.csv:
        ruta = args.csv
    else:
        if args.ref is None and args.perfil is None:
            ap.error("hace falta --ref, --perfil o --csv")
        if args.ctrl is None:
            ap.error("hace falta --ctrl para ensayar")
        ruta = ensayo(args)
    graficar(ruta, args)


if __name__ == "__main__":
    main()
