"""
Barrido de pesos del H-inf 'skst' (C1, Hinf_SKST.m) para acelerar la accion integral.

Reconstruye en python-control la planta generalizada de hinf_skst_exportar.m (designMode =
'inputDist': r y d_i a la entrada, z = [W1 e; W2 u; W3 y]) y barre:
    wb1      ancho de banda de S en W1 = (s/M1 + wb1)/(s + wb1*A1)       (C1: 1.2 rad/s)
    Wd       peso de la perturbacion de torque a la entrada, en veces de 0.15*mgl  (C1: x1)
Cada K pasa por la misma reduccion/discretizacion que hinf_coeficientes.py (lo que se flashea) y se
evalua con:
    Ki eq    residuo del modo lento c_s [N m/(rad s)]  (PID C0 27/27/7.5: J*27 = 0.0121)
    cero PI  Ki eq / Kp eq [rad/s], Kp eq = K(0) sin el modo lento  (PID C0: 1.0 rad/s)
    MF       margen de fase con la planta de diseño y con 50 ms de motor + 6 ms (ZOH + computo)
    OS/ts    escalon 50->70 simulado (simular_hinf.simular: lag 50 ms, friccion), sin prefiltro y
             con prefiltro de 1er orden de 0.5 s
    FF       recuperacion de un error de feedforward: arranca quieto en 50 deg con mgl real = 0.9 mgl
             del modelo; caida maxima y tiempo hasta que |e| queda < 0.3 deg

Uso:
    uv run --python 3.12 --with control --with slycot --with matplotlib python barrido_hinf_skst.py
    ... barrido_hinf_skst.py --wb 1.2 2 3 --wd 1 3 --mgl-err 0.8
    ... barrido_hinf_skst.py --wb 3.5 --wd 2 --tauu 0.3 --rinf 1.2 --exportar hinf_skst2_K.json --tr 0.5
        -> guarda K(s) de ese unico diseño en el formato de hinf_skst_K.json (lo lee hinf_coeficientes.py)
"""
import argparse
import json
import os

import numpy as np
import control as ct

import hinf_coeficientes as hc
import simular_hinf as sh
import simular_pid as sp

s = ct.tf("s")

# Parametros de hinf_skst_exportar.m
J, MGL, B = hc.J, hc.MGL, 6.74e-4
TAU_MAX = 0.01726
TH_DISENO = np.radians(50)
DTAU = min(MGL * np.sin(TH_DISENO), TAU_MAX - MGL * np.sin(TH_DISENO))
M1, A1 = 3.0, 0.3 / 30
R_STEP = np.radians(20)
R0, TAU_U, R_INF = 0.16, 0.04 + 0.005, 2.5
EPS_MAX = 0.15 * MGL
EPS0 = 1e-3

G_REAL = 1 / (J * s**2 + B * s)
G_SYN = 1 / (J * (s + EPS0) * (s + B / J))
LAG, RETARDO = 0.05, 1.5 * hc.TS


def sintetizar(wb1, wd_factor, r0=R0, tau_u=TAU_U, r_inf=R_INF):
    W1 = (s / M1 + wb1) / (s + wb1 * A1)
    W2 = ct.tf(R_STEP / DTAU, 1)
    W3 = (tau_u * s + r0) / ((tau_u / r_inf) * s + 1)
    Wd = ct.tf(wd_factor * EPS_MAX, 1)

    def blk(W, i, o, n):
        W = ct.ss(W)
        W.input_labels, W.output_labels, W.name = [i], [o], n
        return W

    P = ct.interconnect(
        [blk(G_SYN, "ut", "y", "G"), blk(Wd, "di", "dt", "Wd"),
         blk(W1, "e", "z1", "W1"), blk(W2, "u", "z2", "W2"), blk(W3, "y", "z3", "W3"),
         ct.summing_junction(["u", "dt"], "ut", name="Su"),
         ct.summing_junction(["r", "-y"], "e", name="Se")],
        inplist=["r", "di", "u"], outlist=["z1", "z2", "z3", "e"])
    K, _, gamma, _ = ct.hinfsyn(P, 1, 1)
    return ct.ss(K), gamma


def margen_fase(K):
    pade = ct.tf(*ct.pade(RETARDO, 3))
    out = []
    for G in (G_REAL, G_REAL / (LAG * s + 1) * pade):
        gm, pm, _, wc = ct.margin(G * K)
        out.append((pm, wc))
    out.append(20 * np.log10(gm) if np.isfinite(gm) else np.inf)   # MG con motor [dB]
    return out


def tiempo_dentro(t, err, tol):
    fuera = np.flatnonzero(np.abs(err) > tol)
    return t[fuera[-1]] + hc.TS if len(fuera) else 0.0


def ensayos(fn, mgl_err):
    """fn(th0, ref, tau_w, mgl_real, T) -> (t, th, ...). Devuelve metricas."""
    r = {}
    for nombre, tw in (("W0", 0.0), ("W0.5", 0.5)):
        t, th = fn(50, 70, tw, sp.MGL, 10.0)[:2]
        r[nombre] = sp.metricas(t, th, 50, 70)
    t, th = fn(50, 50, 0.0, mgl_err * sp.MGL, 30.0)[:2]
    e = th - 50
    r["FF"] = (np.abs(e).max(), tiempo_dentro(t, e, 0.3))
    return r


def evaluar_hinf(wb1, wd_factor, mgl_err, **w3):
    K, gamma = sintetizar(wb1, wd_factor, **w3)
    Dn, p_s, c_s, K_f = hc.separar(K)
    d = hc.discretizar(Dn, p_s, c_s, K_f)
    Kr = ct.ss(hc.reconstruir_continuo(Dn, p_s, c_s, K_f))
    kp = Dn + (float(ct.dcgain(K_f)) if K_f is not None else 0.0)
    coefs = dict(nombre=f"wb{wb1}_wd{wd_factor}", ts=hc.TS, k0=0.0, D=d["D"], aS=d["aS"], bS=d["bS"],
                 cS=d["cS"], nF=d["AF"].shape[0], AF=d["AF"], BF=d["BF"], CF=d["CF"],
                 tau_pref=0.0, orden_pref=1)

    def fn(th0, ref, tw, mgl_real, T):
        return sh.simular(coefs, th0, ref, tau_w=tw, T=T, lag=LAG, mgl_real=mgl_real)

    return dict(gamma=gamma, ki=c_s, ps=p_s, cero=c_s / kp, mf=margen_fase(Kr), sim=ensayos(fn, mgl_err),
                polos=np.sort(np.linalg.eigvals(K.A).real))


def fila(nombre, r):
    (mf0, wc0), (mf1, _), mg1 = r["mf"] if r.get("mf") else ((np.nan, np.nan), (np.nan, np.nan), np.nan)
    os0, _, ts0 = r["sim"]["W0"]
    os1, _, ts1 = r["sim"]["W0.5"]
    caida, tff = r["sim"]["FF"]
    g = f"{r['gamma']:5.2f}" if "gamma" in r else "  -  "
    return (f"{nombre:<36} {g}  {r['ki']:8.5f}  {r['cero']:6.2f}  {mf0:5.1f}@{wc0:4.1f}  {mf1:5.1f} {mg1:5.1f}   "
            f"{os0:5.1f}  {ts0:5.2f}   {os1:5.1f}  {ts1:5.2f}   {caida:5.2f}  {tff:5.2f}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--wb", nargs="+", type=float, default=[1.2, 1.8, 2.5, 3.5])
    ap.add_argument("--wd", nargs="+", type=float, default=[1, 2, 4])
    ap.add_argument("--r0", nargs="+", type=float, default=[R0], help="W3(0): incertidumbre en baja frecuencia")
    ap.add_argument("--tauu", nargs="+", type=float, default=[TAU_U], help="W3: constante de tiempo [s] (cruce de 100 %%)")
    ap.add_argument("--rinf", nargs="+", type=float, default=[R_INF], help="W3(inf): incertidumbre en alta frecuencia")
    ap.add_argument("--mgl", type=float, help="mgl del diseño (W2, Wd) y de la simulacion [N m]; por defecto "
                    "el geometrico 0.010713 (el firmware compensa con 0.0099)")
    ap.add_argument("--exportar", help="JSON donde guardar K(s) (requiere un unico diseño)")
    ap.add_argument("--tr", type=float, default=0.5, help="tau del prefiltro auto del juego exportado [s]")
    ap.add_argument("--mgl-err", type=float, default=0.9, help="mgl real / mgl del modelo en el ensayo FF")
    args = ap.parse_args()
    if args.mgl:
        global MGL, DTAU, EPS_MAX
        MGL = args.mgl
        DTAU = min(MGL * np.sin(TH_DISENO), TAU_MAX - MGL * np.sin(TH_DISENO))
        EPS_MAX = 0.15 * MGL
        sp.MGL = MGL          # feedforward y planta de las simulaciones

    print(f"mgl={MGL:g} (dtau={DTAU*1e3:.2f} mN m, eps_max={EPS_MAX*1e3:.2f} mN m)  Ts={hc.TS*1e3:.0f} ms, lag motor={LAG*1e3:.0f} ms, retardo extra={RETARDO*1e3:.0f} ms, "
          f"FF: mgl real = {args.mgl_err:g} x mgl\n")
    print(f"{'diseño':<36} {'gamma':>5}  {'Ki eq':>8}  {'ceroPI':>6}  {'MF dis.':>10}  {'MF mot':>5} {'MGmot':>5}   "
          f"{'OS W0':>5}  {'ts W0':>5}   {'OS .5':>5}  {'ts .5':>5}   {'caida':>5}  {'t FF':>5}")
    print(f"{'':<36} {'':>5}  {'Nm/rad s':>8}  {'rad/s':>6}  {'deg@rad/s':>10}  {'deg':>5} {'dB':>5}   "
          f"{'%':>5}  {'s':>5}   {'%':>5}  {'s':>5}   {'deg':>5}  {'s':>5}")

    # Referencia: PID C0 (sin margenes; mismo ensayo)
    Kp, Ki, Kd = 27, 27, 7.5
    pid = dict(ki=sp.J * Ki, cero=Ki / Kp,
               sim=ensayos(lambda a, r, tw, m, T: sp.simular(Kp, Ki, Kd, a, r, tau_w=tw, T=T, lag=LAG, mgl_real=m),
                           args.mgl_err))
    print(fila("PID 27/27/7.5", pid))

    import itertools
    if args.exportar:
        combos = list(itertools.product(args.wd, args.wb, args.r0, args.tauu, args.rinf))
        if len(combos) != 1:
            raise SystemExit("--exportar necesita un unico valor de --wd, --wb, --r0, --tauu y --rinf")
        wd, wb, r0, tu, ri = combos[0]
        K, gamma = sintetizar(wb, wd, r0=r0, tau_u=tu, r_inf=ri)
        out = dict(nombre="skst2",
                   origen=(f"barrido_hinf_skst.py: estructura de Hinf_SKST.m (inputDist) con wb1={wb:g}, "
                           f"Wd={wd:g}x0.15 mgl, mgl={MGL:g}, W3 r0={r0:g} tauU={tu:g} r_inf={ri:g}"),
                   gamma=float(gamma), A=np.asarray(K.A).tolist(), B=np.asarray(K.B).tolist(),
                   C=np.asarray(K.C).tolist(), D=np.asarray(K.D).tolist(), tr_prefiltro=args.tr)
        ruta = os.path.join(os.path.dirname(os.path.abspath(__file__)), args.exportar)
        with open(ruta, "w", encoding="utf-8") as fh:
            json.dump(out, fh, indent=2)
        print(f"gamma = {gamma:.3f}, polos de K: {np.round(np.linalg.eigvals(K.A), 3)}")
        print(f"Escrito {ruta}")
        return
    for wd, wb, r0, tu, ri in itertools.product(args.wd, args.wb, args.r0, args.tauu, args.rinf):
            nombre = f"wb{wb:g} Wd{wd:g} r0={r0:g} tu={tu:g} ri={ri:g}"
            try:
                r = evaluar_hinf(wb, wd, args.mgl_err, r0=r0, tau_u=tu, r_inf=ri)
                print(fila(nombre, r))
            except (Exception, SystemExit) as ex:
                print(f"{nombre:<36} falla: {ex}")


if __name__ == "__main__":
    main()
