"""
Analisis de una bateria de pruebas de controladores (!PRUEBAS en communicate.py).

Lee los CSV prueba_C<n>_<nombre>_<nn>_<fecha>.csv de una carpeta pruebas_<fecha> (los *_abortada.csv
se ignoran), mide cada escalon de la secuencia y compara los controladores.

Por escalon (Referencia cambia de valor):
    sobrepico [%]      cuanto se pasa de la referencia, relativo al tamano del escalon
    t_subida [s]       del 10 % al 90 % del escalon
    t_establec. [s]    desde el escalon hasta que el angulo entra para siempre en +-banda (por defecto 2 grados);
                       vacio si no llega a entrar
    e_ss [grados]      error medio (theta - ref) en los ultimos 2 s del escalon
Por prueba:
    RMS e, IAE (integral de |e|), medias de lo anterior, % del tiempo con el torque saturado
    (Tau_cmd fuera de [0, TORQUE_SAT]) y chatter (RMS de la diferencia del PWM entre muestras).

Salida (en <carpeta>/analisis/):
    resumen.csv, pasos.csv
    respuesta.png    angulo, error y PWM de todas las pruebas superpuestas
    metricas.png     barras por controlador
    pasos.png        sobrepico y tiempo de establecimiento por escalon (mapa de calor)
    mrac.png         parametros adaptativos (si hay pruebas con C6 / C7)
    informe_*.pdf    las mismas figuras para el informe (ancho del texto, sin titulos, solo ejes y
                     leyendas, estilo de ensayo_simulado.ESTILO_PDF): respuesta (angulo y PWM),
                     metricas, pasos y mrac

Uso:
    python analizar_pruebas.py                  -> la carpeta pruebas_* mas reciente
    python analizar_pruebas.py <carpeta>        -> una concreta
    python analizar_pruebas.py a.csv b.csv      -> archivos sueltos (salida junto al primero)
    python analizar_pruebas.py --banda 1 --sin-ventana
"""
import argparse
import glob
import os
import re
import sys
import warnings

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator

DIR_SCRIPT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(DIR_SCRIPT))
import ensayo_simulado as es   # noqa: E402  (ESTILO_PDF y ejes_pdf: mismo estilo que las otras figuras del informe)
DIR_EXPERIMENTOS = os.path.normpath(os.path.join(DIR_SCRIPT, "..", "..", "telemetria", "experimentos"))

# Firmware v9 (plantController.cpp): torque a 100 % PWM
TORQUE_SAT = 0.003663 * (5.3 - 0.4562)

warnings.filterwarnings("ignore", message="Mean of empty slice")       # metricas sin escalones validos: NaN
warnings.filterwarnings("ignore", message="All-NaN slice encountered")

NOMBRES = {0: "PID", 1: "H∞ skst", 2: "H∞ dido", 3: "H∞ retardo", 4: "H∞ rápido",
           5: "LQR", 6: "MRAC", 7: "MRAC σ"}
# Un color fijo por controlador (paleta categorica validada, en orden): el mismo en todas las figuras
COLORES = {0: "#257de0", 1: "#f47230", 2: "#00b894", 3: "#f2a600",
           4: "#ee7fac", 5: "#008a17", 6: "#6a4ce2", 7: "#ec4647"}
TINTA, TINTA2, REJILLA = "#1f1f1f", "#6b6b6b", "#e6e6e6"
ESCALON_MIN = 3.0      # grados: escalones mas chicos no dan sobrepico / t_subida con sentido
VENTANA_ESS = 2.0      # s al final de cada escalon para el error estacionario


# ---------------------------------------------------------------------------
# Carga
# ---------------------------------------------------------------------------
def buscar_archivos(args):
    if not args.entradas:
        carpetas = sorted(glob.glob(os.path.join(DIR_EXPERIMENTOS, "pruebas_*")), key=os.path.getmtime)
        if not carpetas:
            raise SystemExit(f"No hay carpetas pruebas_* en {DIR_EXPERIMENTOS}. Corre !PRUEBAS en communicate.py.")
        entradas = [carpetas[-1]]
    else:
        entradas = args.entradas
    archivos = []
    for e in entradas:
        if os.path.isdir(e):
            archivos += sorted(glob.glob(os.path.join(e, "prueba_C*.csv")))
        elif os.path.exists(e):
            archivos.append(e)
        else:
            raise SystemExit(f"No existe {e}")
    archivos = [a for a in archivos if "_abortada" not in os.path.basename(a)]
    if not archivos:
        raise SystemExit("No hay pruebas completas (prueba_C*.csv) para analizar.")
    base = entradas[0] if os.path.isdir(entradas[0]) else os.path.dirname(os.path.abspath(entradas[0]))
    return archivos, base


def cargar(ruta):
    d = pd.read_csv(ruta)
    m = re.match(r"prueba_C(\d+)_", os.path.basename(ruta))
    if m:
        n = int(m.group(1))
    elif "Controlador" in d and d["Controlador"].notna().any():
        n = int(d["Controlador"].mode().iloc[0])
    else:
        n = -1
    d = d[d["Referencia"].notna()].reset_index(drop=True)
    ang = d["Angulo_Grados"].to_numpy(float)
    d["Angulo_Grados"] = np.where(ang >= 270.0, ang - 360.0, ang)   # anguloContinuo(): -90° .. 270°
    d["e"] = d["Angulo_Grados"] - d["Referencia"]
    return n, d


# ---------------------------------------------------------------------------
# Metricas
# ---------------------------------------------------------------------------
def escalones(d, banda):
    t = d["Tiempo_s"].to_numpy()
    y = d["Angulo_Grados"].to_numpy()
    r = d["Referencia"].to_numpy()
    inicios = np.concatenate([[0], np.flatnonzero(np.diff(r) != 0) + 1])
    finales = np.concatenate([inicios[1:], [len(r)]])
    filas = []
    for k, (i0, i1) in enumerate(zip(inicios, finales)):
        if i1 - i0 < 10:
            continue
        ts, ys, ref = t[i0:i1] - t[i0], y[i0:i1], r[i0]
        y0 = np.median(y[max(0, i0 - 10):i0]) if i0 > 0 else ys[0]
        delta = ref - y0
        fila = dict(paso=k + 1, ref=ref, desde=y0, delta=delta, duracion=ts[-1],
                    sobrepico=np.nan, t_subida=np.nan, t_establec=np.nan)
        if abs(delta) >= ESCALON_MIN:
            sgn = np.sign(delta)
            fila["sobrepico"] = max(0.0, np.max((ys - ref) * sgn)) / abs(delta) * 100.0
            avance = (ys - y0) * sgn / abs(delta)
            i10 = np.flatnonzero(avance >= 0.1)
            i90 = np.flatnonzero(avance >= 0.9)
            if len(i10) and len(i90):
                fila["t_subida"] = ts[i90[0]] - ts[i10[0]]
        fuera = np.flatnonzero(np.abs(ys - ref) > banda)
        if len(fuera) == 0:
            fila["t_establec"] = 0.0
        elif fuera[-1] < len(ys) - 1:
            fila["t_establec"] = ts[fuera[-1] + 1]
        fin = ts >= ts[-1] - VENTANA_ESS
        fila["e_ss"] = np.mean(ys[fin] - ref)
        filas.append(fila)
    return pd.DataFrame(filas)


def resumen(n, d, pasos):
    t = d["Tiempo_s"].to_numpy()
    e = d["e"].to_numpy()
    dt = np.diff(t, prepend=t[0])
    tau = d["Tau_cmd"].to_numpy() if "Tau_cmd" in d else np.full(len(d), np.nan)
    sat = (tau > TORQUE_SAT) | (tau < 0.0)
    pwm = d["PWM_Porcentaje"].to_numpy()
    return dict(
        controlador=n, nombre=NOMBRES.get(n, f"C{n}"), duracion_s=t[-1] - t[0], muestras=len(d),
        rms_e=np.sqrt(np.mean(e ** 2)), iae=np.sum(np.abs(e) * dt),
        sobrepico_medio=np.nanmean(pasos["sobrepico"]), sobrepico_max=np.nanmax(pasos["sobrepico"]),
        t_subida_medio=np.nanmean(pasos["t_subida"]), t_establec_medio=np.nanmean(pasos["t_establec"]),
        pasos_sin_establecer=int(pasos["t_establec"].isna().sum()),
        e_ss_medio_abs=np.mean(np.abs(pasos["e_ss"])),
        saturacion_pct=100.0 * np.mean(sat[np.isfinite(tau)]) if np.isfinite(tau).any() else np.nan,
        chatter_pwm=np.sqrt(np.mean(np.diff(pwm) ** 2)),
    )


# ---------------------------------------------------------------------------
# Graficas
# ---------------------------------------------------------------------------
def estilo(ax):
    ax.grid(True, color=REJILLA, lw=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bdbdbd")
    ax.tick_params(colors=TINTA2, labelsize=9)
    ax.yaxis.label.set_color(TINTA)
    ax.xaxis.label.set_color(TINTA)


def etiqueta(p):
    return p["etiqueta"]


def fig_respuesta(pruebas):
    fig, axs = plt.subplots(3, 1, sharex=True, figsize=(13, 9), height_ratios=[3, 1.5, 1.5])
    ref = max(pruebas, key=lambda p: len(p["d"]))["d"]
    axs[0].plot(ref["Tiempo_s"], ref["Referencia"], color=TINTA, ls="--", lw=1.2, label="referencia")
    for p in pruebas:
        d, kw = p["d"], dict(color=p["color"], lw=1.4, ls=p["ls"], label=etiqueta(p))
        axs[0].plot(d["Tiempo_s"], d["Angulo_Grados"], **kw)
        axs[1].plot(d["Tiempo_s"], d["e"], **kw)
        axs[2].plot(d["Tiempo_s"], d["PWM_Porcentaje"], **kw)
    axs[0].set_ylabel("ángulo [°]")
    axs[1].set_ylabel("θ − ref [°]")
    axs[1].axhline(0, color="#bdbdbd", lw=1)
    axs[2].set_ylabel("PWM [%]")
    axs[2].set_xlabel("t [s]")
    for ax in axs:
        estilo(ax)
    axs[0].legend(loc="upper left", fontsize=9, ncol=min(5, len(pruebas) + 1), frameon=False)
    fig.suptitle("Respuesta de cada controlador a la misma secuencia", color=TINTA)
    fig.tight_layout()
    return fig


def fig_metricas(pruebas, res):
    metricas = [("rms_e", "RMS del error [°]"), ("iae", "IAE [°·s]"),
                ("sobrepico_medio", "Sobrepico medio [%]"), ("t_establec_medio", "T. de establecimiento medio [s]"),
                ("e_ss_medio_abs", "|Error estacionario| medio [°]"), ("saturacion_pct", "Tiempo saturado [%]")]
    fig, axs = plt.subplots(2, 3, figsize=(14, 7.5))
    y = np.arange(len(pruebas))
    for ax, (col, titulo) in zip(axs.flat, metricas):
        v = res[col].to_numpy(float)
        ax.barh(y, np.nan_to_num(v), height=0.62, color=[p["color"] for p in pruebas],
                edgecolor="white", linewidth=2)
        for yi, vi in zip(y, v):
            txt = "—" if not np.isfinite(vi) else f"{vi:.2f}" if abs(vi) < 10 else f"{vi:.1f}"
            ax.text(np.nan_to_num(vi), yi, f" {txt}", va="center", fontsize=8.5, color=TINTA)
        ax.set_yticks(y, [etiqueta(p) for p in pruebas])
        ax.invert_yaxis()
        ax.set_title(titulo, fontsize=10, color=TINTA, loc="left")
        ax.margins(x=0.18)
        estilo(ax)
        ax.grid(axis="y", visible=False)
    fig.suptitle("Comparación de controladores (menos es mejor en todas)", color=TINTA)
    fig.tight_layout()
    return fig


def fig_pasos(pruebas):
    fig, axs = plt.subplots(1, 2, figsize=(14, 0.55 * len(pruebas) + 2.4))
    for ax, (col, titulo, fmt) in zip(axs, [("sobrepico", "Sobrepico [%]", "{:.0f}"),
                                            ("t_establec", "Tiempo de establecimiento [s]", "{:.1f}")]):
        M = np.array([p["pasos"][col].to_numpy(float) for p in pruebas], dtype=object)
        n = max(len(m) for m in M)
        Z = np.full((len(pruebas), n), np.nan)
        for i, m in enumerate(M):
            Z[i, :len(m)] = m
        im = ax.imshow(Z, aspect="auto", cmap="Blues", vmin=0)
        for i in range(Z.shape[0]):
            for j in range(Z.shape[1]):
                v = Z[i, j]
                txt = "no" if (not np.isfinite(v) and col == "t_establec" and j < len(M[i])) else \
                      ("" if not np.isfinite(v) else fmt.format(v))
                claro = np.isfinite(v) and v > 0.6 * np.nanmax(Z)
                ax.text(j, i, txt, ha="center", va="center", fontsize=8.5, color="white" if claro else TINTA)
        pasos0 = max(pruebas, key=lambda p: len(p["pasos"]))["pasos"]
        refs = pasos0["ref"].to_numpy()
        nombres = [("reposo" if j == 0 else f"{refs[j - 1]:.0f}") + f"→{refs[j]:.0f}°" for j in range(len(refs))]
        ax.set_xticks(range(n), nombres, fontsize=8.5, rotation=30)
        ax.set_yticks(range(len(pruebas)), [etiqueta(p) for p in pruebas], fontsize=9)
        ax.set_title(titulo, fontsize=10, color=TINTA, loc="left")
        fig.colorbar(im, ax=ax, fraction=0.04)
    fig.suptitle("Por escalón (\"no\" = no entra en la banda antes del siguiente escalón)", color=TINTA)
    fig.tight_layout()
    return fig


def fig_mrac(pruebas):
    mr = [p for p in pruebas if "MRAC_kx2" in p["d"] and p["d"]["MRAC_kx2"].notna().any()]
    if not mr:
        return None
    cols = [("MRAC_kx1", "kx1 [1/s²]"), ("MRAC_kx2", "kx2 [1/s]"), ("MRAC_kr", "kr [1/s²]"),
            ("MRAC_mgl", "mgl estimado [N m]")]
    fig, axs = plt.subplots(len(cols), 1, sharex=True, figsize=(12, 9))
    for ax, (c, nombre) in zip(axs, cols):
        for p in mr:
            ax.plot(p["d"]["Tiempo_s"], p["d"][c], color=p["color"], ls=p["ls"], lw=1.4, label=etiqueta(p))
        ax.set_ylabel(nombre)
        estilo(ax)
    axs[0].legend(loc="best", fontsize=9, frameon=False)
    axs[-1].set_xlabel("t [s]")
    fig.suptitle("Parámetros del MRAC durante la prueba (para la deriva larga: graficar_mrac.py)", color=TINTA)
    fig.tight_layout()
    return fig


# ---------------------------------------------------------------------------
# Figuras para el informe (PDF)
# ---------------------------------------------------------------------------
ESTILO_INFORME = {**es.ESTILO_PDF, "font.size": 7.5, "axes.labelsize": 7.5, "xtick.labelsize": 6.5,
                  "ytick.labelsize": 6.5, "legend.fontsize": 7}
NOMBRES_PDF = {0: "PID", 1: r"$H_\infty$ skst", 2: r"$H_\infty$ dido", 3: r"$H_\infty$ retardo",
               4: r"$H_\infty$ rápido", 5: "LQR", 6: "MRAC", 7: r"MRAC-$\sigma$"}


def etiqueta_pdf(p):
    return NOMBRES_PDF.get(p["n"], f"C{p['n']}") + (f" ({p['rep']})" if p["rep"] > 1 else "")


def leyenda_arriba(ax, pruebas, ref=True, ncol=None):
    """Una sola leyenda encima del eje, fuera de los datos."""
    h = [Line2D([], [], color="0.3", lw=0.9, ls="--", label="Referencia")] if ref else []
    h += [Line2D([], [], color=p["color"], lw=1.0, ls=p["ls"], label=etiqueta_pdf(p)) for p in pruebas]
    ax.legend(handles=h, loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=ncol or min(len(h), 7),
              frameon=False, handlelength=2.0, columnspacing=1.3, borderaxespad=0.15)


def pdf_respuesta(pruebas, ruta):
    with plt.rc_context(ESTILO_INFORME):
        fig, axs = plt.subplots(2, 1, sharex=True, figsize=(6.3, 3.4),
                                gridspec_kw=dict(height_ratios=[2.2, 1], hspace=0.1))
        ref = max(pruebas, key=lambda p: len(p["d"]))["d"]
        axs[0].plot(ref["Tiempo_s"], ref["Referencia"], color="0.3", ls="--", lw=0.6)
        for p in pruebas:
            d, kw = p["d"], dict(color=p["color"], lw=0.7, ls=p["ls"])
            axs[0].plot(d["Tiempo_s"], d["Angulo_Grados"], **kw)
            axs[1].plot(d["Tiempo_s"], d["PWM_Porcentaje"], **kw)
        axs[0].set_ylabel(r"$\theta$ [°]")
        axs[1].set_ylabel("PWM [%]")
        axs[1].set_xlabel("Tiempo [s]")
        axs[1].set_xlim(0, ref["Tiempo_s"].iloc[-1])
        axs[1].yaxis.set_major_locator(MaxNLocator(3))
        for ax in axs:
            es.ejes_pdf(ax, leyenda=False)
        leyenda_arriba(axs[0], pruebas)
        fig.align_ylabels(axs)
        fig.savefig(ruta)
        plt.close(fig)


def pdf_metricas(pruebas, res, ruta):
    metricas = [("rms_e", "RMS del error [°]"), ("iae", "IAE [°·s]"),
                ("sobrepico_medio", "Sobrepico medio [%]"), ("t_establec_medio", "Establecimiento medio [s]"),
                ("e_ss_medio_abs", "|Error estacionario| [°]"), ("saturacion_pct", "Tiempo saturado [%]")]
    with plt.rc_context(ESTILO_INFORME):
        fig, axs = plt.subplots(2, 3, sharey=True, figsize=(6.3, 0.22 * len(pruebas) * 2 + 1.1),
                                gridspec_kw=dict(hspace=0.48, wspace=0.12))
        y = np.arange(len(pruebas))
        for ax, (col, nombre) in zip(axs.flat, metricas):
            v = res[col].to_numpy(float)
            ax.barh(y, np.nan_to_num(v), height=0.62, color=[p["color"] for p in pruebas], lw=0)
            for yi, vi in zip(y, v):
                txt = "—" if not np.isfinite(vi) else f"{vi:.2f}" if abs(vi) < 10 else f"{vi:.1f}"
                ax.text(np.nan_to_num(vi), yi, f" {txt}", va="center", fontsize=6)
            ax.set_xlabel(nombre)
            ax.margins(x=0.3)
            ax.xaxis.set_major_locator(MaxNLocator(3))
            es.ejes_pdf(ax, leyenda=False)
            ax.grid(axis="y", visible=False)
            ax.tick_params(axis="y", length=0)
        axs[0, 0].set_yticks(y, [etiqueta_pdf(p) for p in pruebas])
        axs[0, 0].invert_yaxis()
        fig.savefig(ruta)
        plt.close(fig)


def pdf_pasos(pruebas, ruta):
    with plt.rc_context(ESTILO_INFORME):
        fig, axs = plt.subplots(1, 2, sharey=True, figsize=(6.3, 0.24 * len(pruebas) + 1.25),
                                gridspec_kw=dict(wspace=0.08))
        pasos0 = max(pruebas, key=lambda p: len(p["pasos"]))["pasos"]
        refs = pasos0["ref"].to_numpy()
        nombres = [("0" if j == 0 else f"{refs[j - 1]:.0f}") + f"→{refs[j]:.0f}" for j in range(len(refs))]
        for ax, (col, nombre, fmt) in zip(axs, [("sobrepico", "Sobrepico [%]", "{:.0f}"),
                                                ("t_establec", "Tiempo de establecimiento [s]", "{:.1f}")]):
            M = [p["pasos"][col].to_numpy(float) for p in pruebas]
            Z = np.full((len(pruebas), max(len(m) for m in M)), np.nan)
            for i, m in enumerate(M):
                Z[i, :len(m)] = m
            cmap = plt.get_cmap("Blues").copy()
            cmap.set_bad("0.92")                          # sin dato / no se establece: gris claro
            ax.imshow(np.ma.masked_invalid(Z), aspect="auto", cmap=cmap, vmin=0, vmax=np.nanmax(Z) * 1.15,
                      interpolation="nearest")
            for i in range(Z.shape[0]):
                for j in range(Z.shape[1]):
                    v = Z[i, j]
                    txt = "—" if (not np.isfinite(v) and col == "t_establec" and j < len(M[i])) else \
                          ("" if not np.isfinite(v) else fmt.format(v))
                    claro = np.isfinite(v) and v > 0.55 * np.nanmax(Z)
                    ax.text(j, i, txt, ha="center", va="center", fontsize=6, color="white" if claro else "0.1")
            ax.set_xticks(range(Z.shape[1]), nombres[:Z.shape[1]], rotation=45, ha="right",
                          rotation_mode="anchor")
            ax.set_xlabel(f"{nombre}, escalón [°]")
            ax.tick_params(length=0)
            for sp in ax.spines.values():
                sp.set_visible(False)
        axs[0].set_yticks(range(len(pruebas)), [etiqueta_pdf(p) for p in pruebas])
        fig.savefig(ruta)
        plt.close(fig)


def pdf_mrac(pruebas, ruta):
    mr = [p for p in pruebas if "MRAC_kx2" in p["d"] and p["d"]["MRAC_kx2"].notna().any()]
    if not mr:
        return False
    cols = [("MRAC_kx1", r"$k_{x1}$ [s$^{-2}$]", 1), ("MRAC_kx2", r"$k_{x2}$ [s$^{-1}$]", 1),
            ("MRAC_kr", r"$k_r$ [s$^{-2}$]", 1), ("MRAC_mgl", r"$\widehat{mgl}$ [mN·m]", 1e3)]
    with plt.rc_context(ESTILO_INFORME):
        fig, axs = plt.subplots(2, 2, sharex=True, figsize=(6.3, 2.9),
                                gridspec_kw=dict(hspace=0.14, wspace=0.26))
        for ax, (c, nombre, esc) in zip(axs.flat, cols):
            for p in mr:
                ax.plot(p["d"]["Tiempo_s"], p["d"][c] * esc, color=p["color"], ls=p["ls"], lw=0.7)
            ax.set_ylabel(nombre)
            ax.yaxis.set_major_locator(MaxNLocator(4))
            es.ejes_pdf(ax, leyenda=False)
        for ax in axs[1]:
            ax.set_xlabel("Tiempo [s]")
        axs[0, 0].set_xlim(0, max(p["d"]["Tiempo_s"].iloc[-1] for p in mr))
        fig.align_ylabels(axs[:, 0])
        fig.align_ylabels(axs[:, 1])
        h = [Line2D([], [], color=p["color"], lw=1.0, ls=p["ls"], label=etiqueta_pdf(p)) for p in mr]
        fig.legend(handles=h, loc="lower center", bbox_to_anchor=(0.5, 0.86), ncol=len(h), frameon=False,
                   handlelength=2.0, columnspacing=1.3)
        fig.savefig(ruta)
        plt.close(fig)
    return True


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="Compara los controladores de una bateria !PRUEBAS")
    ap.add_argument("entradas", nargs="*", help="Carpeta pruebas_<fecha> o CSV sueltos (por defecto la mas reciente)")
    ap.add_argument("--banda", type=float, default=2.0, help="Banda de establecimiento [grados] (default 2)")
    ap.add_argument("--sin-ventana", action="store_true", help="Solo guardar las figuras")
    args = ap.parse_args()

    archivos, base = buscar_archivos(args)
    salida = os.path.join(base, "analisis")
    os.makedirs(salida, exist_ok=True)

    pruebas = []
    for ruta in archivos:
        n, d = cargar(ruta)
        if len(d) < 50:
            print(f"[!] {os.path.basename(ruta)}: muy pocas muestras con control, se ignora")
            continue
        pruebas.append(dict(n=n, d=d, ruta=ruta, pasos=escalones(d, args.banda)))
    if not pruebas:
        raise SystemExit("Ninguna prueba con datos suficientes.")
    pruebas.sort(key=lambda p: (p["n"], p["ruta"]))

    # Repeticiones del mismo controlador: mismo color, otro trazo y un numero en la etiqueta
    trazos = ["-", "--", ":", "-."]
    vistos = {}
    for p in pruebas:
        k = vistos.get(p["n"], 0)
        vistos[p["n"]] = k + 1
        p["color"] = COLORES.get(p["n"], "#8a8a8a")
        p["ls"] = trazos[k % len(trazos)]
        p["rep"] = k + 1
        p["etiqueta"] = f"C{p['n']} {NOMBRES.get(p['n'], '?')}" + (f" ({k + 1})" if k else "")

    res = pd.DataFrame([dict(resumen(p["n"], p["d"], p["pasos"]), prueba=p["etiqueta"],
                             archivo=os.path.basename(p["ruta"])) for p in pruebas])
    pasos = pd.concat([p["pasos"].assign(prueba=p["etiqueta"]) for p in pruebas], ignore_index=True)
    res.to_csv(os.path.join(salida, "resumen.csv"), index=False, float_format="%.4f")
    pasos.to_csv(os.path.join(salida, "pasos.csv"), index=False, float_format="%.4f")

    pd.set_option("display.width", 200)
    cols = ["prueba", "rms_e", "iae", "sobrepico_medio", "sobrepico_max", "t_subida_medio",
            "t_establec_medio", "pasos_sin_establecer", "e_ss_medio_abs", "saturacion_pct", "chatter_pwm"]
    print(f"\n{len(pruebas)} pruebas en {base}  (banda de establecimiento ±{args.banda:g}°)\n")
    print(res[cols].to_string(index=False, float_format=lambda x: f"{x:.2f}"))
    mejor = res.loc[res["iae"].idxmin()]
    print(f"\nMenor IAE: {mejor['prueba']} ({mejor['iae']:.1f} °·s, RMS {mejor['rms_e']:.2f}°)")

    figuras = {"respuesta": fig_respuesta(pruebas), "metricas": fig_metricas(pruebas, res),
               "pasos": fig_pasos(pruebas), "mrac": fig_mrac(pruebas)}
    for nombre, fig in figuras.items():
        if fig is not None:
            fig.savefig(os.path.join(salida, f"{nombre}.png"), dpi=130)
    print(f"Guardado en {salida}: resumen.csv, pasos.csv y " +
          ", ".join(f"{k}.png" for k, f in figuras.items() if f is not None))

    pdfs = ["informe_respuesta.pdf", "informe_metricas.pdf", "informe_pasos.pdf"]
    pdf_respuesta(pruebas, os.path.join(salida, pdfs[0]))
    pdf_metricas(pruebas, res, os.path.join(salida, pdfs[1]))
    pdf_pasos(pruebas, os.path.join(salida, pdfs[2]))
    if pdf_mrac(pruebas, os.path.join(salida, "informe_mrac.pdf")):
        pdfs.append("informe_mrac.pdf")
    print("PDF (informe): " + ", ".join(pdfs))
    if not args.sin_ventana:
        plt.show()


if __name__ == "__main__":
    main()
