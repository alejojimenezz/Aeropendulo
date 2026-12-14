"""
Visualizador en tiempo real de los parametros del MRAC (C6 puro / C7 con modificacion sigma).

Corre en paralelo con visualizador.py: los dos siguen el mismo CSV que escribe communicate.py
(el unico que abre el puerto COM), asi que no compiten por el puerto.

Uso:
    1) python communicate.py
    2) python visualizador.py          (opcional, en otra terminal)
    3) python visualizador_mrac.py     (en otra terminal)
       Opciones:  python visualizador_mrac.py [archivo.csv] [--ventana 60] [--fps 20]
                  [--wm 2.5 --zm 0.9]   (si se cambio el modelo de referencia con M<wm>,<zm>)

Sin argumento toma el registro_datos_*.csv mas reciente de telemetria/registros y, si empieza
una captura nueva, cambia solo al archivo nuevo. Necesita firmware v9 con el paquete de 69 bytes
(columnas MRAC_kx1, MRAC_kx2, MRAC_kr, MRAC_mgl, Controlador). Fuera de C6/C7 el firmware
manda NaN y las curvas de parametros quedan cortadas.

Paneles (tiempo relativo: 0 = ultima muestra):
    1) Angulo, referencia y modelo de referencia θm [°]. θm no viene en la telemetria: se
       reconstruye aqui con el mismo Euler del firmware (xm'' = wm²(r - xm) - 2·zm·wm·xm'),
       arrancando en θ cada vez que se entra a C6/C7 (como resetMRACState).
    2) kx1 y kr [1/s²] con sus nominales -wm² y +wm² (punteados).
    3) kx2 [1/s] con su nominal -2·zm·wm.
    4) Gravedad estimada mgl + J·th [mN·m] con el nominal y la cota de la proyeccion (0..2·mgl).
La barra de estado muestra el controlador, los parametros, su desvio del nominal, el error
θ - θm y la pendiente de kx2 en la ventana (deriva; con C7 deberia quedar ~0).
"""
import argparse
import glob
import math
import os
import time

import numpy as np
import matplotlib.pyplot as plt

DIR_SCRIPT = os.path.dirname(os.path.abspath(__file__))
DIR_REGISTROS = os.path.normpath(os.path.join(DIR_SCRIPT, "..", "telemetria", "registros"))

MAX_PUNTOS_DIBUJO = 2000      # decimacion por serie
BYTES_POR_S = 250 * 260       # ~250 Hz x ~260 bytes por linea: al abrir solo se lee el final (la ventana)
SALTO_MAX_S = 2.0             # salto de timestamp mayor que esto = discontinuidad (reset del ESP32)

# Deben coincidir con el firmware (plantController.cpp / mainSystem.ino)
CTRL_MRAC, CTRL_MRAC_SIGMA = 6, 7
WM_DEFAULT, ZM_DEFAULT = 2.5, 0.9
MGL_NOMINAL = 0.0099          # N m (_ssModel.mgl); la proyeccion limita |J*th| <= mgl
NOMBRE_CTRL = {0: "C0 PID", 1: "C1 H∞ skst", 2: "C2 H∞ skst2", 3: "C3 H∞ retardo", 4: "C4 H∞ rápido",
               5: "C5 LQR", CTRL_MRAC: "C6 MRAC puro", CTRL_MRAC_SIGMA: "C7 MRAC σ"}

AZUL, NARANJA, AQUA, AMARILLO, VIOLETA = "#257de0", "#f47230", "#00b894", "#f2a600", "#6a4ce2"
GRIS = "#8a8a8a"

COLUMNAS = {
    "Timestamp_us": "ts", "Angulo_Grados": "ang", "Referencia": "ref",
    "MRAC_kx1": "kx1", "MRAC_kx2": "kx2", "MRAC_kr": "kr", "MRAC_mgl": "mgl", "Controlador": "ctrl",
}
LEIDAS = ["ang", "ref", "kx1", "kx2", "kr", "mgl", "ctrl"]
SERIES = ["t"] + LEIDAS + ["xm"]


class LectorCSV:
    """Sigue (tail) el CSV de communicate.py y guarda la ventana en arrays numpy."""

    def __init__(self, ruta_fija, ventana_s, wm, zm):
        self.ruta_fija = ruta_fija
        self.ventana = ventana_s
        self.wm, self.zm = wm, zm
        self.ruta = None
        self.f = None
        self.ultima_busqueda = 0.0
        self.tasa_hz = float("nan")
        self.faltan = []
        self._vaciar()

    def _vaciar(self):
        self.d = {k: np.empty(0) for k in SERIES}
        self.resto = b""
        self.ts_last = None
        self.t_acum = 0.0
        self.xm = self.xmd = None       # estado del modelo de referencia reconstruido [rad, rad/s]

    def _buscar_ruta(self):
        if self.ruta_fija:
            return self.ruta_fija if os.path.exists(self.ruta_fija) else None
        archivos = glob.glob(os.path.join(DIR_REGISTROS, "registro_datos_*.csv"))
        return max(archivos, key=os.path.getmtime) if archivos else None

    def _abrir(self, ruta):
        if self.f:
            self.f.close()
        self._vaciar()
        self.f = open(ruta, "rb")
        self.ruta = ruta
        cab = self.f.readline().decode(errors="ignore").strip().split(",")
        self.n_cols = len(cab)
        self.idx = {COLUMNAS[c]: i for i, c in enumerate(cab) if c in COLUMNAS}
        self.faltan = [c for c, k in COLUMNAS.items() if k not in self.idx]
        tam = os.path.getsize(ruta)
        bytes_iniciales = int(1.2 * self.ventana * BYTES_POR_S)
        if tam - self.f.tell() > bytes_iniciales:
            self.f.seek(tam - bytes_iniciales)
            self.f.readline()                    # descarta la linea parcial

    def actualizar(self):
        """Lee lo nuevo. Devuelve True si llegaron datos."""
        ahora = time.time()
        if ahora - self.ultima_busqueda > 1.0:
            self.ultima_busqueda = ahora
            ruta = self._buscar_ruta()
            if ruta and ruta != self.ruta:
                self._abrir(ruta)
        if not self.f:
            return False
        datos = self.f.read()
        if not datos:
            return False
        lineas = (self.resto + datos).split(b"\n")
        self.resto = lineas.pop()
        self._procesar(lineas)
        return True

    def _procesar(self, lineas):
        filas = [c for c in (ln.split(b",") for ln in lineas) if len(c) >= self.n_cols]
        if not filas:
            return
        n = len(filas)

        def col(clave):
            out = np.full(n, np.nan)
            i = self.idx.get(clave)
            if i is None:
                return out
            for j, c in enumerate(filas):
                try:
                    out[j] = float(c[i])
                except ValueError:
                    pass
            return out

        ts = col("ts")
        ok = np.isfinite(ts)
        if not ok.any():
            return
        ts = ts[ok].astype(np.int64)

        prev = self.ts_last if self.ts_last is not None else ts[0]
        dts = (np.diff(np.concatenate(([prev], ts))) & 0xFFFFFFFF) / 1e6
        dts[dts > SALTO_MAX_S] = 0.004
        t = self.t_acum + np.cumsum(dts)
        self.t_acum, self.ts_last = t[-1], ts[-1]

        nuevo = {"t": t}
        for clave in LEIDAS:
            nuevo[clave] = col(clave)[ok]
        for clave in ("ang", "ref"):            # rango continuo -90..270 (igual que el firmware)
            a = nuevo[clave]
            nuevo[clave] = np.where(a >= 270.0, a - 360.0, a)
        nuevo["xm"] = self._modelo_referencia(dts, nuevo)

        for k in SERIES:
            self.d[k] = np.concatenate((self.d[k], nuevo[k]))
        t_all = self.d["t"]
        i0 = np.searchsorted(t_all, t_all[-1] - self.ventana)
        if i0 > 0:
            for k in SERIES:
                self.d[k] = self.d[k][i0:]
        if len(self.d["t"]) > 50:
            self.tasa_hz = 1.0 / np.median(np.diff(self.d["t"][-200:]))

    def _modelo_referencia(self, dts, nuevo):
        """θm [°] con el Euler del firmware; NaN fuera de C6/C7 o con el control detenido
        (Referencia = nan), y reinicio en θ al volver a arrancar (como resetMRACState)."""
        wm2, c = self.wm * self.wm, 2.0 * self.zm * self.wm
        ang, ref, ctrl = nuevo["ang"], nuevo["ref"], nuevo["ctrl"]
        out = np.full(len(ang), np.nan)
        for j in range(len(ang)):
            if (ctrl[j] not in (CTRL_MRAC, CTRL_MRAC_SIGMA) or not np.isfinite(ang[j])
                    or not np.isfinite(ref[j])):
                self.xm = None
                continue
            if self.xm is None:
                self.xm, self.xmd = math.radians(ang[j]), 0.0
            out[j] = math.degrees(self.xm)
            r = math.radians(ref[j])
            dt = dts[j + 1] if j + 1 < len(dts) else 0.004
            xmdd = wm2 * (r - self.xm) - c * self.xmd
            self.xm += dt * self.xmd
            self.xmd += dt * xmdd
        return out

    def vacio(self):
        return len(self.d["t"]) == 0


class Visor:
    def __init__(self, lector, fps):
        self.L = lector
        self.fondo = None
        self.ultimo_ajuste = 0.0
        wm, zm = lector.wm, lector.zm
        self.nom = {"kx1": -wm * wm, "kr": wm * wm, "kx2": -2.0 * zm * wm, "mgl": MGL_NOMINAL}

        self.fig = plt.figure(figsize=(13, 9.5))
        self.fig.canvas.manager.set_window_title("MRAC: parámetros en tiempo real")
        gs = self.fig.add_gridspec(4, 1, height_ratios=[2.4, 2, 1.5, 1.5], hspace=0.12,
                                   left=0.07, right=0.985, top=0.93, bottom=0.06)
        self.ax_ang = self.fig.add_subplot(gs[0])
        self.ax_k = self.fig.add_subplot(gs[1], sharex=self.ax_ang)
        self.ax_kx2 = self.fig.add_subplot(gs[2], sharex=self.ax_ang)
        self.ax_mgl = self.fig.add_subplot(gs[3], sharex=self.ax_ang)
        self.ejes = (self.ax_ang, self.ax_k, self.ax_kx2, self.ax_mgl)

        a = dict(animated=True)
        self.l_ang, = self.ax_ang.plot([], [], color=AZUL, lw=1.6, label="θ", **a)
        self.l_ref, = self.ax_ang.plot([], [], "--", color=NARANJA, lw=1.3, label="Referencia", **a)
        self.l_xm, = self.ax_ang.plot([], [], color=AQUA, lw=1.3, label="θm (modelo de ref., reconstruido)", **a)
        self.l_kx1, = self.ax_k.plot([], [], color=AZUL, lw=1.5, label="kx1", **a)
        self.l_kr, = self.ax_k.plot([], [], color=NARANJA, lw=1.5, label="kr", **a)
        self.l_kx2, = self.ax_kx2.plot([], [], color=VIOLETA, lw=1.5, label="kx2", **a)
        self.l_mgl, = self.ax_mgl.plot([], [], color=AMARILLO, lw=1.5, label="mgl + J·th", **a)
        self.lineas = [self.l_ang, self.l_ref, self.l_xm, self.l_kx1, self.l_kr, self.l_kx2, self.l_mgl]

        self.txt_estado = self.ax_ang.text(0.0, 1.02, "", transform=self.ax_ang.transAxes, ha="left",
                                           va="bottom", family="monospace", fontsize=9.5, **a)
        self.txt_archivo = self.fig.text(0.985, 0.985, "", ha="right", va="top", fontsize=8, color="#666666")

        # Nominales (a los que tira la fuga σ de C7) y cota de la proyeccion de th
        estilo_nom = dict(lw=0.9, ls=":")
        self.ax_k.axhline(self.nom["kx1"], color=AZUL, **estilo_nom)
        self.ax_k.axhline(self.nom["kr"], color=NARANJA, **estilo_nom)
        self.ax_k.axhline(0, color=GRIS, lw=0.6)
        self.ax_kx2.axhline(self.nom["kx2"], color=VIOLETA, **estilo_nom)
        self.ax_mgl.axhline(MGL_NOMINAL * 1e3, color=AMARILLO, **estilo_nom)
        for y in (0.0, 2 * MGL_NOMINAL * 1e3):
            self.ax_mgl.axhline(y, color=GRIS, lw=0.9, ls=":")
        tr = dict(ha="right", va="bottom", fontsize=7.5, color="#666666")
        self.ax_k.text(0.995, self.nom["kr"], f"nominal +wm² = {self.nom['kr']:.2f} ",
                       transform=self.ax_k.get_yaxis_transform(), **tr)
        self.ax_k.text(0.995, self.nom["kx1"], f"nominal -wm² = {self.nom['kx1']:.2f} ",
                       transform=self.ax_k.get_yaxis_transform(), **tr)
        self.ax_kx2.text(0.995, self.nom["kx2"], f"nominal -2·zm·wm = {self.nom['kx2']:.2f} ",
                         transform=self.ax_kx2.get_yaxis_transform(), **tr)
        self.ax_mgl.text(0.995, MGL_NOMINAL * 1e3, f"nominal {MGL_NOMINAL * 1e3:.1f} ",
                         transform=self.ax_mgl.get_yaxis_transform(), **tr)

        self.ax_ang.set_ylabel("Ángulo [°]")
        self.ax_k.set_ylabel("kx1, kr [1/s²]")
        self.ax_kx2.set_ylabel("kx2 [1/s]")
        self.ax_mgl.set_ylabel("mgl est. [mN·m]")
        self.ax_mgl.set_xlabel("Tiempo [s]   (0 = ahora)")
        self.ax_ang.set_xlim(-self.L.ventana, 0.02 * self.L.ventana)
        self.ax_mgl.set_ylim(-0.1 * MGL_NOMINAL * 1e3, 2.1 * MGL_NOMINAL * 1e3)
        for ax in self.ejes:
            ax.grid(True, color="#e3e3e3", lw=0.6)
            ax.spines[["top", "right"]].set_visible(False)
        for ax in self.ejes[:-1]:
            plt.setp(ax.get_xticklabels(), visible=False)
        leyenda = dict(frameon=True, framealpha=0.85, facecolor="white", edgecolor="none", fontsize=8.5)
        self.ax_ang.legend(loc="upper left", ncol=3, **leyenda)
        self.ax_k.legend(loc="center left", ncol=2, **leyenda)

        self.fig.canvas.mpl_connect("draw_event", self._al_dibujar)
        self.timer = self.fig.canvas.new_timer(interval=int(1000 / fps))
        self.timer.add_callback(self._tick)
        self.timer.start()

    # --- blitting -----------------------------------------------------------------------
    def _al_dibujar(self, _evento):
        try:
            self.fondo = self.fig.canvas.copy_from_bbox(self.fig.bbox)
        except AttributeError:
            self.fondo = None
        self._pintar_animados()

    def _pintar_animados(self):
        for art in self.lineas + [self.txt_estado]:
            art.axes.draw_artist(art)

    def _tick(self):
        if not self.L.actualizar() or self.L.vacio():
            return
        self._actualizar_datos()
        ahora = time.time()
        if ahora - self.ultimo_ajuste > 0.5:
            self.ultimo_ajuste = ahora
            if self._ajustar_limites():
                self.fig.canvas.draw_idle()
                return
        canvas = self.fig.canvas
        if self.fondo is None:
            canvas.draw_idle()
            return
        canvas.restore_region(self.fondo)
        self._pintar_animados()
        canvas.blit(self.fig.bbox)
        canvas.flush_events()

    # --- datos --------------------------------------------------------------------------
    def _actualizar_datos(self):
        d = self.L.d
        t = d["t"]
        paso = max(1, len(t) // MAX_PUNTOS_DIBUJO)
        tr = t[::paso] - t[-1]
        for linea, clave, esc in ((self.l_ang, "ang", 1), (self.l_ref, "ref", 1), (self.l_xm, "xm", 1),
                                  (self.l_kx1, "kx1", 1), (self.l_kr, "kr", 1), (self.l_kx2, "kx2", 1),
                                  (self.l_mgl, "mgl", 1e3)):
            linea.set_data(tr, d[clave][::paso] * esc)

        def fmt(v, f, u=""):
            return "—" if not np.isfinite(v) else f"{v:{f}}{u}"

        ctrl = d["ctrl"][-1]
        nombre = NOMBRE_CTRL.get(int(ctrl), f"C{int(ctrl)}") if np.isfinite(ctrl) else "—"
        if self.L.faltan:
            self.txt_estado.set_text(f"El CSV no tiene {', '.join(self.L.faltan)}: hace falta el firmware v9 "
                                     f"(paquete de 69 bytes)")
            return
        if ctrl not in (CTRL_MRAC, CTRL_MRAC_SIGMA):
            self.txt_estado.set_text(f"{nombre}: el MRAC no está activo (C6 / C7 para ver los parámetros)   "
                                     f"{fmt(self.L.tasa_hz, '.0f', ' Hz')}")
            return

        def par(clave, f):
            v = d[clave][-1]
            dv = v - self.nom[clave]
            if clave == "mgl":
                return f"{fmt(v * 1e3, f)} ({fmt(dv * 1e3, '+.2f')})"
            return f"{fmt(v, f)} ({fmt(dv, '+.2f')})"

        e_m = d["ang"][-1] - d["xm"][-1]
        corriendo = "" if np.isfinite(d["ref"][-1]) else "   (control detenido: parámetros congelados)"
        self.txt_estado.set_text(
            f"{nombre}   kx1 {par('kx1', '.2f')}  kx2 {par('kx2', '.2f')}  kr {par('kr', '.2f')}  "
            f"mgl {par('mgl', '.2f')} mN·m\n"
            f"θ {fmt(d['ang'][-1], '.2f', '°')}   θ-θm {fmt(e_m, '+.2f', '°')}   "
            f"deriva kx2 {self._pendiente('kx2')}   {fmt(self.L.tasa_hz, '.0f', ' Hz')}{corriendo}")
        self.txt_archivo.set_text(os.path.basename(self.L.ruta or ""))

    def _pendiente(self, clave):
        """Pendiente (recta por minimos cuadrados) del parametro en la ventana, por minuto."""
        t, y = self.L.d["t"], self.L.d[clave]
        ok = np.isfinite(y)
        if ok.sum() < 100 or t[ok][-1] - t[ok][0] < 5.0:
            return "—"
        m = np.polyfit(t[ok], y[ok], 1)[0] * 60.0
        return f"{m:+.3f}/min"

    @staticmethod
    def _rango(series, minimo, margen=0.12):
        vals = np.concatenate([s[np.isfinite(s)] for s in series])
        if len(vals) == 0:
            return None
        lo, hi = float(vals.min()), float(vals.max())
        pad = max((hi - lo) * margen, minimo / 2)
        return lo - pad, hi + pad

    def _ajustar_limites(self):
        """Cambia los limites en y solo si los datos se salen o ocupan muy poco. True si cambio algo."""
        d = self.L.d
        cambios = False
        n = self.nom
        for ax, series, minimo in (
                (self.ax_ang, [d["ang"], d["ref"], d["xm"]], 4.0),
                (self.ax_k, [d["kx1"], d["kr"], np.array([n["kx1"], n["kr"]])], 1.0),
                (self.ax_kx2, [d["kx2"], np.array([n["kx2"]])], 0.5),
                (self.ax_mgl, [d["mgl"] * 1e3, np.array([0.0, 2 * MGL_NOMINAL * 1e3])], 1.0)):
            r = self._rango(series, minimo)
            if r is None:
                continue
            lo, hi = ax.get_ylim()
            dentro = r[0] >= lo and r[1] <= hi
            holgado = (r[1] - r[0]) < 0.4 * (hi - lo)
            if not dentro or holgado:
                ax.set_ylim(*r)
                cambios = True
        return cambios


def main():
    ap = argparse.ArgumentParser(description="Parámetros del MRAC en tiempo real (en paralelo con visualizador.py)")
    ap.add_argument("archivo", nargs="?", help="CSV a seguir (por defecto, el registro_datos_*.csv más reciente)")
    ap.add_argument("--ventana", type=float, default=60.0, help="segundos visibles (default 60)")
    ap.add_argument("--fps", type=float, default=20.0, help="cuadros por segundo (default 20)")
    ap.add_argument("--wm", type=float, default=WM_DEFAULT, help="wm del modelo de referencia (M<wm>,<zm>)")
    ap.add_argument("--zm", type=float, default=ZM_DEFAULT, help="zm del modelo de referencia (M<wm>,<zm>)")
    args = ap.parse_args()

    visor = Visor(LectorCSV(args.archivo, args.ventana, args.wm, args.zm), args.fps)
    plt.show()
    return visor


if __name__ == "__main__":
    main()
