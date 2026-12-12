"""
Ajusta el modelo del motor a partir del ultimo ensayo !T2V y escribe los coeficientes en el firmware.

Flujo:
    1) python communicate.py   ->  !T2V    (escalones de 5 % PWM cada 15 s hasta 55 %)
    2) python analisis/actualizar_torque2voltage.py
    3) recompilar y flashear mainSystem

En cada escalon el pendulo se queda en theta_ss, donde el motor equilibra la gravedad:
    tau_motor = mgl * sin(theta_ss)
Con esos puntos se ajusta el modelo del firmware (Voltage2Torque / Torque2Voltage):
    tau = K_TORQUE * (V - V_DZ)  para V > V_DZ        V = V_DZ + tau / K_TORQUE

Uso:
    python actualizar_torque2voltage.py                 -> torque2voltage_*.csv mas reciente
    python actualizar_torque2voltage.py <archivo.csv>   -> uno concreto (sirve tambien una rampa_*.csv)
    --dry-run      solo muestra el ajuste y los cambios, no escribe nada
    Al terminar abre una grafica con los puntos medidos, el ajuste nuevo, el modelo anterior y los residuos.
    --sin-grafica  no la muestra          --guardar  la guarda en telemetria/graficas (PNG)

Escribe:
    mainSystem/plantController.cpp   _kTorque, _vDeadZone (+ comentarios del ensayo, % PWM y TORQUE_SAT)
    python/visualizador.py, python/visualizar_experimento.py, python/analisis/simular_pid.py,
    python/analisis/analizar_pruebas.py
                                     (copias de K_TORQUE / V_DZ, para que las graficas sigan al firmware)
"""
import argparse
import difflib
import glob
import os
import re
import sys

import numpy as np
import pandas as pd
from scipy.optimize import curve_fit

DIR_SCRIPT = os.path.dirname(os.path.abspath(__file__))
DIR_PYTHON = os.path.dirname(DIR_SCRIPT)
DIR_V7 = os.path.dirname(DIR_PYTHON)
DIR_TELEMETRIA = os.path.join(DIR_V7, "telemetria")
DIR_EXPERIMENTOS = os.path.join(DIR_TELEMETRIA, "experimentos")
DIR_GRAFICAS = os.path.join(DIR_TELEMETRIA, "graficas")
FIRMWARE = os.path.join(DIR_V7, "mainSystem", "plantController.cpp")

PREFIJO_ENSAYO = "torque2voltage_"      # = ETIQUETA_T2V de communicate.py

FRACCION_ESTACIONARIA = 0.5   # se promedia la ultima mitad de cada escalon
T_MIN_ESCALON = 3.0           # s; segmentos mas cortos (transitorios, cortes) se ignoran
THETA_MAX = 85.0              # grados; cerca de 90 sin() se aplana y el torque queda mal condicionado
THETA_STD_MAX = 3.0           # grados; si oscila mas, el escalon no estaba en reposo
MIN_PUNTOS_ACTIVOS = 4        # escalones por encima de la zona muerta necesarios para ajustar
RMSE_MAX = 0.6e-3             # N m; por encima se aborta (el ajuste v5 dio 0.19 mN m)


# ---------------------------------------------------------------------------
# Lectura del firmware
# ---------------------------------------------------------------------------
def leer(ruta):
    """Texto con finales de linea normalizados a '\\n' (los fuentes del repo son CRLF)."""
    with open(ruta, encoding="utf-8") as f:
        return f.read()


def escribir(ruta, texto):
    """Escribe conservando el final de linea original del archivo (CRLF o LF)."""
    with open(ruta, "rb") as f:
        crlf = b"\r\n" in f.read()
    with open(ruta, "w", encoding="utf-8", newline="\r\n" if crlf else "\n") as f:
        f.write(texto)


def leer_parametro(texto, nombre):
    m = re.search(rf"\b{nombre}\s*=\s*([-+0-9.eE]+)f?\s*;", texto)
    if not m:
        raise SystemExit(f"No encuentro '{nombre} = ...;' en {FIRMWARE}")
    return float(m.group(1))


def resolver_archivo(arg):
    if arg is None:
        archivos = glob.glob(os.path.join(DIR_EXPERIMENTOS, PREFIJO_ENSAYO + "*.csv"))
        if not archivos:
            raise SystemExit(f"No hay {PREFIJO_ENSAYO}*.csv en {DIR_EXPERIMENTOS}.\n"
                             "Haz el ensayo con communicate.py -> !T2V  (o pasa la ruta de una rampa_*.csv)")
        return max(archivos, key=os.path.getmtime)
    for ruta in (arg, os.path.join(DIR_EXPERIMENTOS, arg)):
        if os.path.exists(ruta):
            return ruta
    raise SystemExit(f"No se encontro {arg}")


# ---------------------------------------------------------------------------
# Puntos estacionarios y ajuste
# ---------------------------------------------------------------------------
def puntos_estacionarios(ruta, v_alim, mgl):
    d = pd.read_csv(ruta)
    faltan = {"Tiempo_s", "PWM_Porcentaje", "Angulo_Grados"} - set(d.columns)
    if faltan:
        raise SystemExit(f"{os.path.basename(ruta)} no tiene las columnas {sorted(faltan)}")
    ang = d["Angulo_Grados"].where(d["Angulo_Grados"] < 270, d["Angulo_Grados"] - 360).to_numpy()
    t = d["Tiempo_s"].to_numpy()
    pwm = d["PWM_Porcentaje"].round(2).to_numpy()
    bordes = np.concatenate(([0], np.flatnonzero(np.diff(pwm) != 0) + 1, [len(d)]))
    filas = []
    for i0, i1 in zip(bordes[:-1], bordes[1:]):
        t0, t1 = t[i0], t[i1 - 1]
        if t1 - t0 < T_MIN_ESCALON or pwm[i0] <= 0:
            continue
        est = ang[i0:i1][t[i0:i1] >= t1 - FRACCION_ESTACIONARIA * (t1 - t0)]
        filas.append({"PWM": pwm[i0], "dur": t1 - t0, "theta": est.mean(), "theta_std": est.std()})
    if not filas:
        raise SystemExit("No se encontro ningun escalon de PWM en el archivo.")
    p = pd.DataFrame(filas)
    p["V"] = p["PWM"] / 100.0 * v_alim
    p["tau"] = mgl * np.sin(np.radians(p["theta"]))
    p["usar"] = (p["theta"] <= THETA_MAX) & (p["theta_std"] <= THETA_STD_MAX)
    return p


def lineal_dz(v, k, v0):
    return np.where(v > v0, k * (v - v0), 0.0)


def ajustar(V, T, k_ini, v0_ini, v_alim):
    (k, v0), _ = curve_fit(lineal_dz, V, T, p0=[k_ini, v0_ini],
                           bounds=([1e-6, 0.0], [1.0, v_alim]), maxfev=50000)
    rmse = float(np.sqrt(np.mean((T - lineal_dz(V, k, v0)) ** 2)))
    return float(k), float(v0), rmse


def comando_ensayo(p):
    """Reconstruye el comando de rampa del firmware (R<paso>,<t_ms>,<max>) a partir de los escalones."""
    pwm = np.sort(p["PWM"].unique())
    paso = pwm[0] if len(pwm) == 1 else float(np.median(np.diff(pwm)))
    t_ms = int(round(np.median(p["dur"]), 0) * 1000)
    return f"R{paso:g},{t_ms},{pwm[-1]:g}"


# ---------------------------------------------------------------------------
# Reescritura de archivos
# ---------------------------------------------------------------------------
def sustituir(texto, patron, reemplazo, archivo):
    nuevo, n = re.subn(patron, reemplazo, texto, flags=re.MULTILINE)
    if n != 1:
        raise SystemExit(f"[!] En {archivo} el patron {patron!r} aparece {n} veces (se esperaba 1). "
                         "No se ha modificado ningun archivo.")
    return nuevo


def sustituir_valor(texto, prefijo, nuevo, archivo, comentario=None):
    """Cambia el numero que sigue a `prefijo` (regex) en una linea 'X = <num>[f;]   // comentario',
    manteniendo la columna del comentario. Si se da `comentario`, tambien reemplaza su texto."""
    patron = rf"^(.*?{prefijo})([-+0-9.eE]+)(f?;?)([ \t]*)((?://|#).*)?$"

    def repl(m):
        pre, num, suf, ws, com = m.groups()
        if com is None:
            return pre + nuevo + suf + ws
        if comentario is not None:
            com = ("//" if com.startswith("//") else "#") + " " + comentario
        return pre + nuevo + suf + " " * max(1, len(num) + len(ws) - len(nuevo)) + com

    return sustituir(texto, patron, repl, archivo)


def cambios_firmware(texto, k, v0, rmse, v_alim, nombre_csv, cmd,
                     metodo="la rampa", generador="actualizar_torque2voltage.py"):
    tau_sat = k * (v_alim - v0)
    # Reemplaza el comentario del modelo del motor (la linea de cabecera y las de comentario que la sigan)
    texto = sustituir(
        texto,
        r"^([ \t]*)// Modelo del motor \(tension -> torque\).*(?:\n[ \t]*//.*)*$",
        lambda m: (f"{m.group(1)}// Modelo del motor (tension -> torque), identificado con {metodo} {cmd}\n"
                   f"{m.group(1)}// (telemetria/experimentos/{nombre_csv}). RMSE = {rmse * 1e3:.2f} mN m.\n"
                   f"{m.group(1)}// Generado por python/analisis/{generador}"),
        FIRMWARE)
    # si ya habia una linea "Generado por ..." de una ejecucion anterior, se queda solo una
    texto = re.sub(r"(// Generado por python/analisis/actualizar_torque2voltage\.py\n)"
                   r"[ \t]*// Generado por python/analisis/actualizar_torque2voltage\.py\n", r"\1", texto)
    texto = sustituir_valor(texto, r"\b_kTorque\s*=\s*", f"{k:.6f}", FIRMWARE)
    texto = sustituir_valor(texto, r"\b_vDeadZone\s*=\s*", f"{v0:.4f}", FIRMWARE,
                            comentario=f"{v0 / v_alim * 100:.1f} % PWM")
    texto = sustituir(texto, r"(\b_torqueSat\s*=.*;\s*//\s*)[0-9.]+( N m)",
                      rf"\g<1>{tau_sat:.5f}\g<2>", FIRMWARE)
    return texto


def cambios_python(k, v0):
    """[(ruta, funcion texto->texto)] para las copias de las constantes en los scripts."""
    vis = os.path.join(DIR_PYTHON, "visualizador.py")
    exp = os.path.join(DIR_PYTHON, "visualizar_experimento.py")
    sim = os.path.join(DIR_SCRIPT, "simular_pid.py")
    pru = os.path.join(DIR_SCRIPT, "analizar_pruebas.py")
    ks, v0s = f"{k:.6f}", f"{v0:.4f}"
    patron_sat = r"^(TORQUE_SAT\s*=\s*)[0-9.eE]+(\s*\*\s*\(\s*[0-9.]+\s*-\s*)[0-9.eE]+(\s*\))"
    return [
        (vis, lambda t: sustituir(t, patron_sat, rf"\g<1>{ks}\g<2>{v0s}\g<3>", vis)),
        (pru, lambda t: sustituir(t, patron_sat, rf"\g<1>{ks}\g<2>{v0s}\g<3>", pru)),
        (exp, lambda t: sustituir_valor(t, r"^K_TORQUE\s*=\s*", ks, exp)),
        (exp, lambda t: sustituir_valor(t, r"^V_DZ\s*=\s*", v0s, exp)),
        (sim, lambda t: sustituir_valor(t, r"^K_TORQUE\s*=\s*", ks, sim)),
        (sim, lambda t: sustituir_valor(t, r"^V_DZ\s*=\s*", v0s, sim)),
    ]


def mostrar_diff(ruta, antes, despues):
    rel = os.path.relpath(ruta, DIR_V7)
    for linea in difflib.unified_diff(antes.splitlines(), despues.splitlines(), rel, rel, n=0, lineterm=""):
        if not linea.startswith("@@"):
            print("   " + linea)


# ---------------------------------------------------------------------------
def graficar(p, k, v0, k_old, v0_old, v_alim, mgl, rmse, ruta, estado, guardar, mostrar=True):
    """Curva medida + ajuste nuevo + modelo anterior del firmware, y residuos del ajuste nuevo.
    `estado` es una linea corta para el titulo (aplicado / dry-run / rechazado)."""
    import matplotlib.pyplot as plt
    fig, (ax, axr) = plt.subplots(2, 1, figsize=(10, 7.5), sharex=True,
                                  gridspec_kw={"height_ratios": [3, 1]})
    u, n = p[p["usar"]], p[~p["usar"]]
    v_med = float(p["V"].max())
    v = np.linspace(0, v_med, 300)
    v_ext = np.linspace(v_med, v_alim, 200)

    ax.plot(v, lineal_dz(v, k_old, v0_old) * 1e3, "--", color="#8a8a8a", lw=1.5,
            label=f"Firmware anterior: K={k_old:.5f} N·m/V, V_DZ={v0_old:.3f} V")
    ax.plot(v_ext, lineal_dz(v_ext, k_old, v0_old) * 1e3, "--", color="#8a8a8a", lw=1.0, alpha=0.5)
    ax.plot(v, lineal_dz(v, k, v0) * 1e3, color="#257de0", lw=2.4,
            label=f"Ajuste nuevo: K={k:.5f} N·m/V, V_DZ={v0:.3f} V ({v0 / v_alim * 100:.1f} % PWM)")
    ax.plot(v_ext, lineal_dz(v_ext, k, v0) * 1e3, ":", color="#257de0", lw=2.0)
    ax.plot(u["V"], u["tau"] * 1e3, "o", ms=7, color="#222222", mfc="white", mew=1.5,
            zorder=5, label="Medido: mgl·sin(θ_ss)")
    if len(n):
        ax.plot(n["V"], n["tau"] * 1e3, "x", ms=8, color="#f47230", mew=2, zorder=5, label="Descartado")

    tau_sat = k * (v_alim - v0)
    ax.plot([v_alim], [tau_sat * 1e3], "s", ms=8, color="#257de0", zorder=6)
    ax.annotate(f"TORQUE_SAT ≈ {tau_sat * 1e3:.2f} mN·m", (v_alim, tau_sat * 1e3),
                xytext=(-10, 8), textcoords="offset points", ha="right", fontsize=9)
    ax.axhline(mgl * 1e3, color="#8a8a8a", lw=1, ls=":")
    ax.text(0.05, mgl * 1e3, " mgl (θ = 90°)", va="bottom", fontsize=8, color="#555555")
    ax.axvspan(v_med, v_alim, color="#8a8a8a", alpha=0.08, lw=0)
    ax.text(v_alim - 0.05, 0.5, "extrapolación", ha="right", fontsize=8, color="#555555")
    tau_sat_old = k_old * (v_alim - v0_old)
    ax.set_ylim(top=max(tau_sat, tau_sat_old, mgl, float(p["tau"].max())) * 1e3 * 1.15)
    ax.set_ylabel("Torque [mN·m]")
    ax.set_title(f"Torque2Voltage —{os.path.basename(ruta)}\n{estado}", loc="left", fontsize=11)
    ax.legend(frameon=False, loc="upper left", fontsize=9)
    sec = ax.secondary_xaxis("top", functions=(lambda x: x / v_alim * 100, lambda q: q * v_alim / 100))
    sec.set_xlabel("PWM [%]")

    axr.axhline(0, color="#8a8a8a", lw=1)
    axr.plot(u["V"], (u["tau"] - lineal_dz(u["V"].to_numpy(), k, v0)) * 1e3, "o-", ms=5, lw=1,
             color="#257de0")
    axr.set_ylabel("Residuo [mN·m]")
    axr.set_xlabel("Tensión [V]")
    axr.text(0.99, 0.92, f"RMSE = {rmse * 1e3:.3f} mN·m", transform=axr.transAxes, ha="right",
             va="top", fontsize=9)
    for a in (ax, axr):
        a.grid(True, color="#dddddd", lw=0.6)
        a.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    if guardar:
        os.makedirs(DIR_GRAFICAS, exist_ok=True)
        salida = os.path.join(DIR_GRAFICAS, "t2v_" + os.path.splitext(os.path.basename(ruta))[0] + ".png")
        fig.savefig(salida, dpi=150, bbox_inches="tight")
        print(f"Grafica guardada: {salida}")
    if mostrar:
        plt.show()


def main():
    ap = argparse.ArgumentParser(description="Ajusta Torque2Voltage desde el ultimo ensayo !T2V y actualiza el firmware")
    ap.add_argument("archivo", nargs="?", help="CSV del ensayo (por defecto el torque2voltage_*.csv mas reciente)")
    ap.add_argument("--dry-run", action="store_true", help="No escribir; solo mostrar ajuste y cambios")
    ap.add_argument("--forzar", action="store_true", help="Escribir aunque fallen las comprobaciones de calidad")
    ap.add_argument("--sin-grafica", action="store_true", help="No mostrar la grafica del ajuste")
    ap.add_argument("--guardar", action="store_true", help="Guardar la grafica en telemetria/graficas")
    args = ap.parse_args()

    fw_antes = leer(FIRMWARE)
    v_alim = leer_parametro(fw_antes, "_plantVoltage")
    mgl = leer_parametro(fw_antes, "_mgl")
    k_old = leer_parametro(fw_antes, "_kTorque")
    v0_old = leer_parametro(fw_antes, "_vDeadZone")

    ruta = resolver_archivo(args.archivo)
    nombre_csv = os.path.basename(ruta)
    p = puntos_estacionarios(ruta, v_alim, mgl)
    cmd = comando_ensayo(p)

    print(f"\nEnsayo: {nombre_csv}   ({cmd}; mgl = {mgl} N·m, V_alim = {v_alim} V)\n")
    print(f"{'PWM %':>6} {'V':>6} {'t s':>5} {'theta °':>8} {'std °':>6} {'tau mN·m':>9} {'ajuste':>8}")
    u = p[p["usar"]]
    V, T = u["V"].to_numpy(), u["tau"].to_numpy()

    problemas = []
    activos = int((u["theta"] > 2.0).sum())   # escalones donde el motor ya levanta el pendulo
    if activos < MIN_PUNTOS_ACTIVOS:
        problemas.append(f"solo {activos} escalones por encima de la zona muerta (minimo {MIN_PUNTOS_ACTIVOS})")
        k, v0, rmse = k_old, v0_old, float("nan")
    else:
        k, v0, rmse = ajustar(V, T, k_old, v0_old, v_alim)

    for _, r in p.iterrows():
        res = (r.tau - lineal_dz(r.V, k, v0)) * 1e3
        marca = f"{res:+8.3f}" if r.usar else "  descart"
        print(f"{r.PWM:6.1f} {r.V:6.3f} {r.dur:5.1f} {r.theta:8.2f} {r.theta_std:6.2f} {r.tau * 1e3:9.3f} {marca}")
    print("  (ajuste = residuo medido - modelo en mN·m)")

    n_desc = int((~p["usar"]).sum())
    if n_desc:
        print(f"\n[i] {n_desc} escalon(es) descartado(s): theta > {THETA_MAX:g}° o std > {THETA_STD_MAX:g}° "
              "(no estaba en reposo).")
    if not np.isnan(rmse) and rmse > RMSE_MAX:
        problemas.append(f"RMSE = {rmse * 1e3:.2f} mN·m > {RMSE_MAX * 1e3:.2f} mN·m")
    if not (0.0 < v0 < 0.5 * v_alim):
        problemas.append(f"V_DZ = {v0:.3f} V fuera de rango razonable")

    tau_sat, tau_sat_old = k * (v_alim - v0), k_old * (v_alim - v0_old)
    print("\n" + "=" * 64)
    print("  tau = K_TORQUE * (V - V_DZ)        V = V_DZ + tau / K_TORQUE")
    print(f"  {'':12} {'anterior':>12} {'nuevo':>12} {'cambio':>9}")
    print(f"  {'K_TORQUE':12} {k_old:12.6f} {k:12.6f} {(k / k_old - 1) * 100:+8.1f} %   N·m/V")
    print(f"  {'V_DZ':12} {v0_old:12.4f} {v0:12.4f} {(v0 / v0_old - 1) * 100:+8.1f} %   V")
    print(f"  {'V_DZ % PWM':12} {v0_old / v_alim * 100:12.1f} {v0 / v_alim * 100:12.1f}")
    print(f"  {'TORQUE_SAT':12} {tau_sat_old * 1e3:12.2f} {tau_sat * 1e3:12.2f} "
          f"{(tau_sat / tau_sat_old - 1) * 100:+8.1f} %   mN·m (100 % PWM, extrapolado)")
    print(f"  RMSE del ajuste = {rmse * 1e3:.3f} mN·m   ({len(u)} escalones)")
    print("=" * 64)

    def mostrar_grafica(estado):
        # Al final, para que no bloquee la escritura: plt.show() espera a que se cierre la ventana
        if not args.sin_grafica or args.guardar:
            if args.sin_grafica:
                import matplotlib
                matplotlib.use("Agg")      # solo guardar, sin ventana
            graficar(p, k, v0, k_old, v0_old, v_alim, mgl, rmse, ruta, estado, args.guardar,
                     mostrar=not args.sin_grafica)

    if problemas:
        print("\n[!] El ensayo no pasa las comprobaciones:\n     - " + "\n     - ".join(problemas))
        if not args.forzar:
            print("    No se modifica nada. Repite el ensayo o usa --forzar si estas seguro.")
            mostrar_grafica("RECHAZADO (no se escribió el firmware): " + "; ".join(problemas))
            sys.exit(1)

    # ---- preparar todos los cambios antes de escribir nada ----
    cambios = {FIRMWARE: (fw_antes, cambios_firmware(fw_antes, k, v0, rmse, v_alim, nombre_csv, cmd))}
    for ruta_py, cambiar in cambios_python(k, v0):
        if not os.path.exists(ruta_py):
            print(f"[i] No existe {ruta_py}; se omite.")
            continue
        if ruta_py not in cambios:
            txt = leer(ruta_py)
            cambios[ruta_py] = (txt, txt)
        antes, actual = cambios[ruta_py]
        cambios[ruta_py] = (antes, cambiar(actual))

    print("\nCambios:")
    for ruta_mod, (antes, despues) in cambios.items():
        mostrar_diff(ruta_mod, antes, despues)

    if args.dry_run:
        print("\n--dry-run: no se ha escrito nada.")
        mostrar_grafica("--dry-run: coeficientes NO escritos en el firmware")
        return
    for ruta_mod, (antes, despues) in cambios.items():
        if antes != despues:
            escribir(ruta_mod, despues)
    print(f"\nActualizado {os.path.relpath(FIRMWARE, DIR_V7)} (y copias en python/).")
    print("Recompila y flashea mainSystem para que el cambio tenga efecto.")
    mostrar_grafica("Escrito en plantController.cpp — recompila y flashea")


if __name__ == "__main__":
    main()
