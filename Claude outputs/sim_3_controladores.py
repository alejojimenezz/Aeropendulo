import sys, os, argparse
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
PY = os.path.expanduser("~/mnt/Aeropendulo/firmware/v9/python")
sys.path.insert(0, PY); sys.path.insert(0, os.path.join(PY, "analisis"))
import ensayo_simulado as es, ensayo_mrac as em

perfil = [50, 30, 70, 40, 80, 120, 90, 50]; tr = 10.0
t_ref = np.arange(len(perfil)) * tr; t_ref = np.append(t_ref, len(perfil) * tr)
ref = np.array(perfil + [perfil[-1]], float)
a = argparse.Namespace(mgl_real=es.MGL_FF, lag=0.05, fric=3e-4, k_motor=1.0, ruido_gyro=0.03, pwm=100.0,
                       reversa=False, wm=em.WM, zm=em.ZM, gamma_x=em.GAMMA_X, gamma_r=em.GAMMA_R,
                       gamma_th=em.GAMMA_TH, sigma=em.SIGMA)
res = {}
for c, nom in [(0, "PID (C0)"), (1, "H∞ skst (C1)")]:
    t, th, rf, tau, tmax = es.simular(t_ref, ref, 50.0, c, 0.0, 100.0, es.MGL_FF, 0.05, 3e-4, False)
    res[nom] = (t, th, tau)
d = em.simular_mrac(t_ref, ref, 50.0, 6, a)
res["MRAC (C6)"] = (d["t"].values, d["theta"].values, d["tau"].values)
tt = res["PID (C0)"][0]
r_t = ref[np.clip(np.searchsorted(t_ref, tt, side="right") - 1, 0, len(ref) - 1)]

col = {"PID (C0)": "#257de0", "H∞ skst (C1)": "#f47230", "MRAC (C6)": "#6b4fe0"}
plt.rcParams.update({"font.size": 13})
fig, ax = plt.subplots(2, 1, figsize=(13, 7.2), sharex=True, gridspec_kw={"height_ratios": [2.2, 1]})
ax[0].plot(tt, r_t, "k--", lw=1.4, label="Referencia r")
for k, (t, th, tau) in res.items():
    ax[0].plot(t, th, lw=2, color=col[k], label=k)
    ax[1].plot(t, tau * 1e3, lw=1.5, color=col[k])
ax[0].set_ylabel("θ [°]"); ax[1].set_ylabel("τ pedido [mN·m]"); ax[1].set_xlabel("t [s]")
ax[0].legend(ncol=4, loc="upper left", frameon=False); ax[0].set_ylim(15, 140)
ax[0].set_title("Simulación no lineal (modelo del firmware v9, sin prefiltro): misma secuencia de referencias", loc="left", fontsize=13)
for x in ax: x.grid(alpha=.3); x.spines[["top", "right"]].set_visible(False)
ax[1].set_xlim(0, 80)
fig.tight_layout(); out = os.path.expanduser("~/sim/sim_3_controladores.png"); fig.savefig(out, dpi=170)

def met(t, th):
    rr = ref[np.clip(np.searchsorted(t_ref, t, side="right") - 1, 0, len(ref) - 1)]
    e = rr - th; m = t >= 10
    iae = np.trapezoid(np.abs(e[m]), t[m]); rms = np.sqrt(np.mean(e[m] ** 2))
    mps, tss, ess = [], [], []
    for i in range(1, len(perfil)):
        r0, r1 = perfil[i - 1], perfil[i]; s = (t >= i * tr) & (t < (i + 1) * tr); y = th[s]; ts_ = t[s]
        mps.append(max(0, np.max((y - r1) * np.sign(r1 - r0))) / abs(r1 - r0) * 100)
        band = np.abs(y - r1) > 0.02 * abs(r1 - r0)
        tss.append((ts_[np.where(band)[0][-1]] - i * tr) if band.any() else 0)
        ess.append(abs(y[-1] - r1))
    return rms, iae, np.mean(mps), np.max(mps), np.mean(tss), np.max(ess)
for k, (t, th, tau) in res.items():
    print(k, "RMS %.2f IAE %.1f Mp_med %.1f Mp_max %.1f ts_med %.2f ess_max %.2f" % met(t, th), "tau %.1f-%.1f" % (tau.min()*1e3, tau.max()*1e3))
