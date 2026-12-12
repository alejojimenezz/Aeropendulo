"""
Evolucion de los parametros del MRAC (C6 puro / C7 con modificacion sigma) en la planta real.

Lee la telemetria que guarda communicate.py (firmware v9: columnas MRAC_kx1, MRAC_kx2,
MRAC_kr, MRAC_mgl y Controlador) y grafica, contra el tiempo:
    1) angulo y referencia
    2) kx1, kx2, kr y la gravedad estimada mgl + J*th, con su valor nominal
El fondo se colorea segun el controlador activo (C6 naranja, C7 azul).

Deriva: en cada tramo con el mismo controlador ajusta una recta a kx2 en sus ultimos 5 min
(sin el transitorio inicial ni la recuperacion al pasar a C7) y la compara con la deriva teorica del MRAC puro por el ruido del gyro:
    kx2' ~ -gamma_x * PB2 * var(gyro)        (E[w*s] = PB2 * var(gyro) != 0)
Con C7 la pendiente deberia quedar ~0; con C6, cerca de la teorica (o menor: el firmware
filtra el gyro con mediana + EMA antes de usarlo, asi que var(gyro) crudo es una cota alta).

Ensayo sugerido para ver la deriva (todo en una sola captura):
    C6, P60  -> esperar 10-15 min quieto en 60 grados  -> C7 (conserva lo aprendido)
    -> otros 10 min. En la grafica kx2 baja en linea recta con C6 y se frena con C7.

Uso:
    python graficar_mrac.py                       -> el registro mas reciente (telemetria/registros)
    python graficar_mrac.py archivo.csv [...]     -> uno o varios (varios: se superponen)
    python graficar_mrac.py --guardar             -> ademas guarda PNG en telemetria/graficas
    python graficar_mrac.py --gamma-x 10 --wm 2.5 --zm 0.9   (si se cambiaron con N / M)
"""
import argparse
import glob
import os

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

DIR_SCRIPT = os.path.dirname(os.path.abspath(__file__))
DIR_TELEMETRIA = os.path.normpath(os.path.join(DIR_SCRIPT, "..", "..", "telemetria"))
DIR_REGISTROS = os.path.join(DIR_TELEMETRIA, "registros")
DIR_EXPERIMENTOS = os.path.join(DIR_TELEMETRIA, "experimentos")
DIR_GRAFICAS = os.path.join(DIR_TELEMETRIA, "graficas")

# Deben coincidir con el firmware (plantController.cpp / mainSystem.ino)
CTRL_MRAC, CTRL_MRAC_SIGMA = 6, 7
MRAC_Q1, MRAC_Q2 = 10.0, 1.0
MGL_NOMINAL = 0.0099           # N m (_ssModel.mgl)
TRANSITORIO_S = 60.0           # s que se ignoran al inicio de cada tramo para el ajuste de deriva
VENTANA_DERIVA_S = 300.0       # la recta se ajusta a los ultimos 5 min del tramo (ya asentado)

COLOR = {CTRL_MRAC: "#f47230", CTRL_MRAC_SIGMA: "#257de0"}
NOMBRE = {CTRL_MRAC: "C6 MRAC puro", CTRL_MRAC_SIGMA: "C7 MRAC sigma"}


def pb2(wm, zm):
    """Segunda componente de P*[0; 1], P = lyap(Am', diag(Q1, Q2)) (igual que setMRACModel)."""
    a, c = wm * wm, 2.0 * zm * wm
    p12 = MRAC_Q1 / (2.0 * a)
    return (MRAC_Q2 + 2.0 * p12) / (2.0 * c)


def tiempo(d):
    if "Tiempo_s" in d:
        return d["Tiempo_s"].to_numpy(float)
    ts = d["Timestamp_us"].to_numpy(np.int64)
    dts = np.diff(ts) & 0xFFFFFFFF                     # tolera el overflow de micros()
    return np.concatenate([[0.0], np.cumsum(dts)]) / 1e6


def cargar(ruta):
    d = pd.read_csv(ruta)
    faltan = {"MRAC_kx1", "MRAC_kx2", "MRAC_kr", "MRAC_mgl"} - set(d.columns)
    if faltan:
        raise SystemExit(f"{os.path.basename(ruta)}: no tiene {sorted(faltan)}. "
                         "Hace falta telemetria del firmware v9 (paquete de 69 bytes).")
    d["t"] = tiempo(d)
    d = d[d["MRAC_kx2"].notna()].copy()
    if d.empty:
        raise SystemExit(f"{os.path.basename(ruta)}: no hay muestras con el MRAC activo (C6 o C7).")
    if "Controlador" not in d or d["Controlador"].isna().all():
        d["Controlador"] = CTRL_MRAC
    d["Controlador"] = d["Controlador"].ffill().bfill().fillna(CTRL_MRAC).astype(int)
    return d


def tramos(d):
    """Indices [i0, i1) de los tramos consecutivos con el mismo controlador."""
    c = d["Controlador"].to_numpy()
    cortes = np.flatnonzero(np.diff(c)) + 1
    limites = np.concatenate([[0], cortes, [len(c)]])
    return [(limites[k], limites[k + 1], int(c[limites[k]])) for k in range(len(limites) - 1)]


def deriva(d, i0, i1, gamma_x, wm, zm):
    """Pendiente de kx2 [1/s por minuto] y la teorica del MRAC puro con el ruido del gyro."""
    seg = d.iloc[i0:i1]
    t = seg["t"].to_numpy()
    m = t >= max(t[0] + TRANSITORIO_S, t[-1] - VENTANA_DERIVA_S)
    if m.sum() < 100:
        return None
    pend, ord0 = np.polyfit(t[m], seg["MRAC_kx2"].to_numpy()[m], 1)
    teor = float("nan")
    if "Gyr_Z" in seg:
        gz = seg["Gyr_Z"].to_numpy(float)[m]
        var = np.var(np.diff(gz)) / 2.0                 # ruido blanco: var(diff) = 2 var
        teor = -gamma_x * pb2(wm, zm) * var
    return dict(t=t[m], recta=pend * t[m] + ord0, pend_min=60.0 * pend, teor_min=60.0 * teor,
                sigma_gyro=np.sqrt(var) if "Gyr_Z" in seg else float("nan"))


def sombrear(ax, d):
    for i0, i1, c in tramos(d):
        t0, t1 = d["t"].iloc[i0] / 60.0, d["t"].iloc[i1 - 1] / 60.0
        ax.axvspan(t0, t1, color=COLOR.get(c, "#8a8a8a"), alpha=0.08, lw=0)


def graficar(rutas, args):
    nominal = {"MRAC_kx1": -args.wm ** 2, "MRAC_kx2": -2.0 * args.zm * args.wm,
               "MRAC_kr": args.wm ** 2, "MRAC_mgl": MGL_NOMINAL}
    etiquetas = {"MRAC_kx1": "kx1 [1/s²]", "MRAC_kx2": "kx2 [1/s]", "MRAC_kr": "kr [1/s²]",
                 "MRAC_mgl": "mgl estimado\nmgl + J·th [N m]"}
    params = list(nominal)

    fig, axs = plt.subplots(len(params) + 1, 1, sharex=True, figsize=(12, 11))
    fig.suptitle("Estimacion de parametros del MRAC (fondo: naranja = C6 puro, azul = C7 sigma)")

    for ruta in rutas:
        d = cargar(ruta)
        nombre = os.path.basename(ruta)
        varios = len(rutas) > 1
        tm = d["t"].to_numpy() / 60.0
        paso = max(1, len(d) // 20000)                  # decimado solo para dibujar

        axs[0].plot(tm[::paso], d["Angulo_Grados"].to_numpy()[::paso], lw=1,
                    label=f"θ  {nombre}" if varios else "θ")
        if not varios:
            axs[0].plot(tm[::paso], d["Referencia"].to_numpy()[::paso], "k--", lw=1, label="referencia")
            for ax in axs:
                sombrear(ax, d)

        for ax, p in zip(axs[1:], params):
            y = d[p].to_numpy()
            if varios:
                ax.plot(tm[::paso], y[::paso], lw=1.2, label=nombre)
            else:
                for i0, i1, c in tramos(d):
                    ax.plot(tm[i0:i1:paso], y[i0:i1:paso], lw=1.4, color=COLOR.get(c, "k"),
                            label=NOMBRE.get(c, f"C{c}"))

        print(f"\n{nombre}: {len(d)} muestras con MRAC, {d['t'].iloc[-1] / 60.0:.1f} min")
        for i0, i1, c in tramos(d):
            r = deriva(d, i0, i1, args.gamma_x, args.wm, args.zm)
            dur = (d["t"].iloc[i1 - 1] - d["t"].iloc[i0]) / 60.0
            if r is None:
                print(f"  {NOMBRE.get(c, c)}: {dur:.1f} min (muy corto para medir deriva)")
                continue
            print(f"  {NOMBRE.get(c, c)}: {dur:.1f} min | kx2 {d['MRAC_kx2'].iloc[i0]:.2f} -> "
                  f"{d['MRAC_kx2'].iloc[i1 - 1]:.2f} | pendiente {r['pend_min']:+.3f} /min "
                  f"(teorica sin sigma {r['teor_min']:+.3f} /min con ruido de gyro {r['sigma_gyro']:.3f} rad/s)")
            axs[2].plot(r["t"] / 60.0, r["recta"], ":", color="k", lw=1.2)
            axs[2].annotate(f"{r['pend_min']:+.2f} /min", (r["t"][-1] / 60.0, r["recta"][-1]),
                            textcoords="offset points", xytext=(-60, 8), fontsize=9)

    axs[0].set_ylabel("ángulo [°]")
    axs[0].legend(loc="best", fontsize=8)
    for ax, p in zip(axs[1:], params):
        ax.axhline(nominal[p], color="#8a8a8a", ls="--", lw=1, label="nominal (sin aprender)")
        ax.set_ylabel(etiquetas[p])
        h, l = ax.get_legend_handles_labels()
        unicos = dict(zip(l, h))
        ax.legend(unicos.values(), unicos.keys(), loc="best", fontsize=8)
    for ax in axs:
        ax.grid(alpha=0.3)
    axs[-1].set_xlabel("t [min]")
    fig.tight_layout()

    if args.guardar:
        os.makedirs(DIR_GRAFICAS, exist_ok=True)
        base = os.path.splitext(os.path.basename(rutas[0]))[0]
        salida = os.path.join(DIR_GRAFICAS, f"mrac_parametros_{base}.png")
        fig.savefig(salida, dpi=130)
        print(f"\nGuardado {salida}")
    if not args.sin_ventana:
        plt.show()


def resolver(nombre):
    if os.path.exists(nombre):
        return nombre
    for carpeta in (DIR_REGISTROS, DIR_EXPERIMENTOS):
        ruta = os.path.join(carpeta, nombre)
        if os.path.exists(ruta):
            return ruta
    raise SystemExit(f"No existe {nombre}")


def main():
    ap = argparse.ArgumentParser(description="Parametros del MRAC y su deriva (telemetria v9)")
    ap.add_argument("archivos", nargs="*", help="CSV de communicate.py (por defecto el registro mas reciente)")
    ap.add_argument("--guardar", action="store_true", help="Guardar PNG en telemetria/graficas")
    ap.add_argument("--sin-ventana", action="store_true", help="No abrir la ventana (solo --guardar)")
    ap.add_argument("--gamma-x", type=float, default=10.0, help="gamma_x usado (comando N), para la deriva teorica")
    ap.add_argument("--wm", type=float, default=2.5, help="wm del modelo de referencia (comando M)")
    ap.add_argument("--zm", type=float, default=0.9, help="zm del modelo de referencia (comando M)")
    args = ap.parse_args()

    if args.archivos:
        rutas = [resolver(a) for a in args.archivos]
    else:
        archivos = glob.glob(os.path.join(DIR_REGISTROS, "registro_datos_*.csv"))
        if not archivos:
            raise SystemExit(f"No hay registros en {DIR_REGISTROS}")
        rutas = [max(archivos, key=os.path.getmtime)]
    graficar(rutas, args)


if __name__ == "__main__":
    main()
