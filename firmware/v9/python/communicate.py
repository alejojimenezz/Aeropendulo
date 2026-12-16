"""
Captura de telemetria + consola de comandos del aeropendulo (firmware v9).

Uso:
    python communicate.py            -> detecta los puertos y deja elegir
    python communicate.py COM5       -> usa ese puerto directamente
    python communicate.py --listar   -> solo lista los puertos y sale

Guarda:
    telemetria/registros/registro_datos_<fecha>.csv     (todo lo recibido)
    telemetria/experimentos/<tipo>_<nn>_<fecha>.csv     (uno por rampa / secuencia F)

Comandos locales (empiezan por '!', los resuelve el PC):
    !PRUEBAS [a1,..,an,t_ms] -> bateria de pruebas de controladores: eliges el controlador, calibras
                            el cero (Z) y corre la secuencia F (por defecto 50,30,70,40,80,120,90,50
                            con 10 s cada una), siempre SIN prefiltro (W0) para comparar los
                            controladores en igualdad; al terminar deja el prefiltro en automatico (W). Al terminar cada prueba su CSV queda cerrado en
                            telemetria/experimentos/pruebas_<fecha>/ y pregunta por el siguiente.
                            Despues:  python analisis/analizar_pruebas.py
    !T2V [paso,t_s,max]  -> ensayo de la curva Torque2Voltage: rampa de escalones de PWM (por
                            defecto 5 % cada 15 s hasta 55 %, = R5,15000,55). Se guarda como
                            torque2voltage_<nn>_<fecha>.csv; despues:
                            python analisis/actualizar_torque2voltage.py

Requiere: pyserial  (pip install pyserial  -- OJO: no el paquete 'serial')
"""
import argparse
import csv
import math
import os
import queue
import socket
import re
import struct
import sys
import threading
import time
from datetime import datetime

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    sys.exit("Falta pyserial. Instala con:  pip install pyserial\n"
             "(si tienes instalado el paquete 'serial', quitalo antes: pip uninstall serial)")

if not hasattr(serial, "Serial"):
    sys.exit("Esta instalado el paquete 'serial' en vez de 'pyserial'.\n"
             "Arreglalo con:  pip uninstall serial  &&  pip install pyserial")

BAUD_RATE = 460800
PUERTO_CMD = 8765   # puerto TCP local (127.0.0.1) para que otros scripts manden comandos (ensayo_simulado.py)

# ---------------------------------------------------------------------------
# Rutas
# ---------------------------------------------------------------------------
DIR_SCRIPT = os.path.dirname(os.path.abspath(__file__))
DIR_TELEMETRIA = os.path.normpath(os.path.join(DIR_SCRIPT, "..", "telemetria"))
DIR_REGISTROS = os.path.join(DIR_TELEMETRIA, "registros")
DIR_EXPERIMENTOS = os.path.join(DIR_TELEMETRIA, "experimentos")

# ---------------------------------------------------------------------------
# Protocolo (debe coincidir con SensorDataPacket en syncMenu.h)
# ---------------------------------------------------------------------------
HEADER = b"\xAA\xBB"
FOOTER = 0xCC
FORMATO_PAQUETE = "<I15fBBB"                     # timestamp, 15 floats, estado, controlador, footer
TAM_CUERPO = struct.calcsize(FORMATO_PAQUETE)    # 67 bytes (sin el header) -> paquete de 69

# Firmware v5..v8 y v9 sin parametros del MRAC: paquete de 52 bytes (las columnas MRAC y
# Controlador quedan vacias).
FORMATO_V5 = "<I11fBB"
TAM_CUERPO_V5 = struct.calcsize(FORMATO_V5)      # 50 bytes -> paquete de 52

# Firmware anterior (sin Tau_cmd / Tau_aplicado): paquete de 44 bytes. Se sigue aceptando y las
# columnas de torque quedan en NaN.
FORMATO_ANTIGUO = "<I9fBB"
TAM_CUERPO_ANTIGUO = struct.calcsize(FORMATO_ANTIGUO)   # 42 bytes -> paquete de 44
FORMATOS = (  # (nombre, formato, tamano del cuerpo)
    ("v9 (69 bytes, con parametros MRAC)", FORMATO_PAQUETE, TAM_CUERPO),
    ("v5 (52 bytes)", FORMATO_V5, TAM_CUERPO_V5),
    ("antiguo (44 bytes)", FORMATO_ANTIGUO, TAM_CUERPO_ANTIGUO),
)
TAM_CUERPO_MAX = max(f[2] for f in FORMATOS)

CABECERAS_CSV = [
    "Timestamp_us", "PWM_Porcentaje", "Angulo_Grados",
    "Acc_X", "Acc_Y", "Acc_Z",
    "Gyr_X", "Gyr_Y", "Gyr_Z", "Referencia", "Tau_cmd", "Tau_aplicado",
    "MRAC_kx1", "MRAC_kx2", "MRAC_kr", "MRAC_mgl", "Controlador", "Estado",
]
CABECERAS_EXP = ["Tiempo_s"] + CABECERAS_CSV[:-1]
NOMBRES_ESTADO = {1: "escalon", 2: "rampa", 3: "rampa_desc", 4: "rampa_ascdesc", 5: "secuencia"}
ESTADO_RAMPA = 2
ESTADO_SECUENCIA = 5

# Bateria de pruebas (!PRUEBAS). Numeracion de C<n> del firmware v9 (plantController.h)
CONTROLADORES = {
    0: ("PID", "pid"),
    1: ("H-inf skst", "hinf_skst"),
    2: ("H-inf skst2", "hinf_skst2"),
    3: ("H-inf retardo", "hinf_retardo"),
    4: ("H-inf rapido", "hinf_rapido"),
    5: ("LQR", "lqr"),
    6: ("MRAC", "mrac"),
    7: ("MRAC sigma", "mrac_sigma"),
}
PRUEBA_PERFIL = [50, 30, 70, 40, 80, 120, 90, 50]   # grados (el perfil de las simulaciones)
PRUEBA_T_MS = 10000                                 # ms por referencia

# Ensayo Torque2Voltage (comando local !T2V): rampa ascendente de escalones de PWM
ETIQUETA_T2V = "torque2voltage"
T2V_PASO = 5.0        # % PWM por escalon
T2V_T_ESCALON = 15.0  # s por escalon
T2V_MAX = 55.0        # % PWM del ultimo escalon

MENU = """
================================================
      MENU DE CONTROL (firmware v9)
================================================
 P xx[,yy]      -> Control: ir a xx grados (-55 a 180) con yy% PWM max (Ej: P90,50)
 C[n]           -> Controlador: C lista, C0 PID, C1 H-inf 'skst', C2 H-inf 'skst2', C3 H-inf 'retardo', C4 H-inf 'rapido', C5 LQR, C6 MRAC, C7 MRAC sigma
 M<wm>,<zm>     -> MRAC: modelo de referencia (Ej: M2.5,0.9)
 N<gx>,<gr>,<gth> -> MRAC: hiperparametros gamma (Ej: N10,10,50)
 Y<sigma>       -> MRAC: modificacion sigma de C7 (Ej: Y0.001). C6 <-> C7 conserva lo aprendido
 X              -> MRAC: olvidar lo aprendido (parametros nominales)
 L<k1>,<k2>     -> Ganancias del LQR en N m/rad y N m s/rad (Ej: L0.01581,0.005623)
 K kp,ki,kd     -> Cambiar ganancias PID      (Ej: K60,45,40)
 G              -> Ver controlador, ganancias y prefiltro actuales
 W[tau]         -> Prefiltro de referencia: W auto (PID: Kp/Ki, skst: sin, rapido: 0.5 s 2o orden, otros: 0.5 s), W0 apagado, W1.5 manual
 I              -> Tiempos del lazo (Ts, ejecucion, overruns, errores I2C del AS5600)
 F a1,..,an,t   -> SECUENCIA de referencias, t ms por ref. (Ej: F20,30,50,70,10,2000)
 R paso,t[,max] -> RAMPA ascendente           (Ej: R5,2000 o R5,2000,80)
 D paso,t[,max] -> RAMPA descendente          (Ej: D5,2000)
 T paso,t[,max] -> RAMPA sube y baja          (Ej: T5,2000)
 Hxx / Axx      -> MANUAL horario / antihorario xx%
 S / E          -> Stop suave / Paro de emergencia
 Z              -> Calibrar ceros de sensores
------------------------------------------------
 !PRUEBAS [a1,..,an,t_ms] -> Bateria de pruebas: eliges controlador, calibras el cero y corre
                   la secuencia (por defecto 50,30,70,40,80,120,90,50 x 10 s) sin prefiltro (W0).
                   S/E/q aborta la prueba.
                   Luego: analisis/analizar_pruebas.py
 !T2V [p,t,max] -> Ensayo Torque2Voltage: escalones de p% cada t s hasta max%
                   (por defecto 5,15,55). Luego: analisis/actualizar_torque2voltage.py
================================================
"""

# ---------------------------------------------------------------------------
# Seleccion de puerto
# ---------------------------------------------------------------------------
# VID USB de los conversores habituales en placas ESP32
VID_CONOCIDOS = {
    0x10C4: "CP210x",
    0x1A86: "CH340/CH9102",
    0x0403: "FTDI",
    0x303A: "Espressif USB nativo",
}


def es_probable_esp32(p):
    return p.vid in VID_CONOCIDOS


def listar_puertos():
    """Puertos ordenados: primero los que parecen un ESP32."""
    puertos = list(serial.tools.list_ports.comports())
    puertos.sort(key=lambda p: (not es_probable_esp32(p), p.device))
    return puertos


def describir(p):
    chip = VID_CONOCIDOS.get(p.vid)
    etiqueta = f"  <- probable ESP32 ({chip})" if chip else ""
    return f"{p.device:<8} {p.description}{etiqueta}"


def elegir_puerto(pedido=None):
    """
    - Si se pidio un puerto y existe, se usa.
    - Si hay exactamente un candidato ESP32 (o un solo puerto), se usa directamente.
    - Si no, menu interactivo (Enter = el primero, r = refrescar, q = salir).
    """
    while True:
        puertos = listar_puertos()
        nombres = [p.device for p in puertos]

        if pedido:
            if pedido.upper() in (n.upper() for n in nombres):
                return next(n for n in nombres if n.upper() == pedido.upper())
            print(f"[!] El puerto {pedido} no esta disponible.")
            pedido = None

        if not puertos:
            print("[!] No hay puertos serie. Revisa el cable USB (que sea de datos) y el ESP32.")
            r = input("    Enter para reintentar, q para salir: ").strip().lower()
            if r == "q":
                sys.exit(0)
            continue

        candidatos = [p for p in puertos if es_probable_esp32(p)]
        if len(candidatos) == 1:
            print(f"ESP32 detectado: {describir(candidatos[0])}")
            return candidatos[0].device
        if len(puertos) == 1:
            print(f"Unico puerto disponible: {describir(puertos[0])}")
            return puertos[0].device

        print("\nPuertos disponibles:")
        for i, p in enumerate(puertos, 1):
            print(f"  [{i}] {describir(p)}")
        r = input(f"Elige [1-{len(puertos)}] (Enter = 1, r = refrescar, q = salir): ").strip().lower()
        if r == "q":
            sys.exit(0)
        if r == "r":
            continue
        if r == "":
            return puertos[0].device
        if r.isdigit() and 1 <= int(r) <= len(puertos):
            return puertos[int(r) - 1].device
        if r.upper() in (n.upper() for n in nombres):
            return next(n for n in nombres if n.upper() == r.upper())
        print("[!] Opcion invalida.")


# ---------------------------------------------------------------------------
# Envio de comandos (hilo de teclado)
# ---------------------------------------------------------------------------
def comando_t2v(argumentos):
    """Argumentos de '!T2V[paso,t_s,max]' -> (comando 'R<paso>,<t_ms>,<max>', n escalones, duracion s),
    o None si son invalidos. Los que falten toman el valor por defecto."""
    valores = [T2V_PASO, T2V_T_ESCALON, T2V_MAX]
    texto = argumentos.replace(" ", "")
    if texto:
        try:
            partes = [float(x) for x in texto.split(",")]
        except ValueError:
            return None
        if len(partes) > 3:
            return None
        valores[:len(partes)] = partes
    paso, t_s, maximo = valores
    if not (0 < paso <= maximo <= 100 and t_s > 0):
        return None
    n = math.ceil(maximo / paso - 1e-4)          # igual que plantStatus::startRamp
    return f"R{paso:g},{round(t_s * 1000)},{maximo:g}", n, n * t_s


_LOCK_ENVIO = threading.Lock()


def enviar(esp32, comando, eco=True):
    """Manda un comando al ESP32 (los dos hilos que escriben comparten el lock)."""
    with _LOCK_ENVIO:
        esp32.write((comando + "\n").encode("ascii"))
    if eco:
        sys.stdout.write(f"\n> {comando}\n")
        sys.stdout.flush()


def perfil_pruebas(argumentos):
    """'!PRUEBAS[a1,..,an,t_ms]' -> (angulos, t_ms) o None si son invalidos."""
    texto = argumentos.replace(" ", "")
    if not texto:
        return list(PRUEBA_PERFIL), PRUEBA_T_MS
    try:
        partes = [float(x) for x in texto.split(",")]
    except ValueError:
        return None
    angulos, t_ms = partes[:-1], int(partes[-1])
    if not (1 <= len(angulos) <= 20 and t_ms > 0 and all(-55 <= a <= 180 for a in angulos)):
        return None
    return angulos, t_ms


class SesionPruebas(threading.Thread):
    """Bateria de pruebas de controladores (!PRUEBAS). Corre en su propio hilo; el hilo de teclado le
    pasa las respuestas mientras pregunta, y S / E / q abortan la prueba en curso.

    Por cada prueba:  elegir controlador -> S -> calibrar el cero (Z, con el pendulo colgando quieto)
    -> C<n> -> W0 (sin prefiltro: todos reciben el mismo escalon crudo) -> secuencia F. El firmware pone estado = 5 durante la secuencia y vuelve a 0 al terminar,
    asi que GrabadorExperimentos cierra el CSV solo; luego se manda S (el controlador seguia
    sosteniendo el ultimo angulo) y se pregunta por el siguiente controlador."""

    def __init__(self, esp32, exp, angulos, t_ms):
        super().__init__(daemon=True)
        self.esp32, self.exp = esp32, exp
        self.angulos, self.t_ms = angulos, t_ms
        self.duracion = len(angulos) * t_ms / 1000.0
        self.respuestas = queue.Queue()
        self.esperando = False
        self.abortada = False
        fecha = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        self.directorio = os.path.join(DIR_EXPERIMENTOS, f"pruebas_{fecha}")
        self.hechas = []

    # -- comunicacion con el usuario --
    def decir(self, texto):
        sys.stdout.write(f"\n[PRUEBAS] {texto}\n")
        sys.stdout.flush()

    def preguntar(self, texto):
        sys.stdout.write(f"\n[PRUEBAS] {texto}")
        sys.stdout.flush()
        self.esperando = True
        r = self.respuestas.get()
        self.esperando = False
        return r.strip()

    def abortar(self):
        self.abortada = True

    # -- flujo --
    def elegir(self, sugerido):
        lista = ", ".join(f"{n}={nombre}" for n, (nombre, _) in CONTROLADORES.items())
        while True:
            r = self.preguntar(f"Controlador [{lista}]\n          Enter = C{sugerido}, q = terminar: ")
            if r.lower() in ("q", "fin", "salir"):
                return None
            if r == "":
                return sugerido
            r = r.upper().lstrip("C")
            if r.isdigit() and int(r) in CONTROLADORES:
                return int(r)
            self.decir(f"'{r}' no es un controlador valido.")

    def calibrar(self):
        r = self.preguntar("Calibrar el cero: deja el pendulo COLGANDO QUIETO y presiona Enter "
                           "(s = saltar, q = terminar): ")
        if r.lower() == "q":
            return False
        if r.lower() == "s":
            self.decir("Sin calibrar (se usa el cero anterior).")
        else:
            enviar(self.esp32, "Z")
            time.sleep(0.5)
            self.decir("Cero calibrado.")
        return True

    def correr(self, n):
        nombre, etiqueta = CONTROLADORES[n]
        enviar(self.esp32, f"C{n}")
        time.sleep(0.3)
        enviar(self.esp32, "W0")                   # sin prefiltro: comparacion justa entre controladores
        time.sleep(0.3)
        self.exp.preparar(f"prueba_C{n}_{etiqueta}", ESTADO_SECUENCIA, self.directorio)
        self.exp.fin.clear()
        self.abortada = False
        anterior = self.exp.ultimo[0]
        seq = ",".join(f"{a:g}" for a in self.angulos)
        enviar(self.esp32, f"F{seq},{self.t_ms}")
        self.decir(f"Corriendo C{n} ({nombre}) sin prefiltro: {self.duracion:.0f} s. S, E o q la abortan.")

        t0 = time.time()
        while not self.exp.fin.wait(0.5):
            if self.abortada:
                break
            if time.time() - t0 > 5 and self.exp.archivo is None:
                self.decir("La secuencia no arranco (¿el ESP32 rechazo C/F?). Se salta esta prueba.")
                self.exp.preparar(None, None, None)
                return
            if time.time() - t0 > self.duracion + 30:
                self.decir("La secuencia no termino a tiempo; se detiene.")
                break
        enviar(self.esp32, "S")
        self.exp.fin.wait(2.0)                     # con S el estado vuelve a 0 y el CSV se cierra
        ruta, muestras = self.exp.ultimo
        if not ruta or ruta == anterior or not os.path.exists(ruta):
            self.decir("No se encontro el CSV de esta prueba.")
            return
        if self.abortada:
            nueva = ruta.replace(".csv", "_abortada.csv")
            os.replace(ruta, nueva)
            self.decir(f"Prueba C{n} abortada: {os.path.basename(nueva)} (el analisis la ignora)")
        else:
            self.hechas.append((n, ruta, muestras))
            self.decir(f"Prueba C{n} ({nombre}) lista: {os.path.basename(ruta)}, {muestras} muestras")

    def run(self):
        os.makedirs(self.directorio, exist_ok=True)
        seq = ",".join(f"{a:g}" for a in self.angulos)
        self.decir(f"Bateria de pruebas: referencias {seq} grados, {self.t_ms / 1000:g} s cada una "
                   f"({self.duracion:.0f} s por prueba).\n          CSV en {self.directorio}")
        sugerido = 0
        try:
            while True:
                n = self.elegir(sugerido)
                if n is None:
                    break
                enviar(self.esp32, "S")
                if not self.calibrar():
                    break
                self.correr(n)
                sugerido = (n + 1) % len(CONTROLADORES)
        except serial.SerialException as e:
            self.decir(f"Error de puerto: {e}")
        try:
            enviar(self.esp32, "S", eco=False)
            time.sleep(0.2)
            enviar(self.esp32, "W", eco=False)      # devuelve el prefiltro a automatico
        except serial.SerialException:
            pass
        self.decir("Fin de la bateria. Pruebas guardadas:")
        for n, ruta, muestras in self.hechas:
            sys.stdout.write(f"    C{n} {CONTROLADORES[n][0]:<14} {os.path.basename(ruta)} ({muestras} muestras)\n")
        if self.hechas:
            sys.stdout.write(f"  Analisis:  python analisis/analizar_pruebas.py \"{self.directorio}\"\n")
        elif not os.listdir(self.directorio):
            os.rmdir(self.directorio)
        sys.stdout.flush()


def comando_local(comando, exp, esp32):
    """Comandos que empiezan por '!': los resuelve el PC. Devuelve lo que hay que mandar al ESP32 o None."""
    if comando[1:8].upper() == "PRUEBAS":
        if exp.sesion is not None and exp.sesion.is_alive():
            sys.stdout.write("\n[!] Ya hay una bateria de pruebas en curso.\n")
            return None
        r = perfil_pruebas(comando[8:])
        if r is None:
            sys.stdout.write("\n[!] Uso: !PRUEBAS [a1,..,an,t_ms]   (Ej: !PRUEBAS  o  !PRUEBAS50,30,70,8000)\n")
            return None
        exp.sesion = SesionPruebas(esp32, exp, *r)
        exp.sesion.start()
        return None
    if comando[1:4].upper() == "T2V":
        r = comando_t2v(comando[4:])
        if r is None:
            sys.stdout.write("\n[!] Uso: !T2V [paso%,t_escalon_s,pwm_max%]   (Ej: !T2V  o  !T2V5,15,55)\n")
            return None
        cmd, n, dur = r
        exp.etiqueta_siguiente = ETIQUETA_T2V
        sys.stdout.write(
            f"\n[T2V] Ensayo Torque2Voltage: {n} escalones, {dur:.0f} s ({dur / 60:.1f} min) -> {cmd}\n"
            "      Deja el pendulo quieto y sin tocar hasta que termine.\n")
        return cmd
    sys.stdout.write(f"\n[!] Comando local desconocido: {comando}   (disponibles: !PRUEBAS, !T2V)\n")
    return None


def enviar_comandos(esp32, exp):
    while True:
        try:
            comando = input().strip()
        except (EOFError, KeyboardInterrupt):
            break
        sesion = exp.sesion
        if sesion is not None and sesion.is_alive():
            if sesion.esperando:                  # la bateria de pruebas esta preguntando algo
                sesion.respuestas.put(comando)
                continue
            if comando.upper() in ("S", "E", "Q"):
                sesion.abortar()                  # aborta la prueba en curso (y frena el motor)
                if comando.upper() == "Q":
                    comando = "S"
        if despachar(comando, esp32, exp):
            sys.stdout.write(f"\033[A\r> Comando enviado: {comando.upper()}" + " " * 20 + "\n")
            sys.stdout.flush()


def despachar(comando, esp32, exp):
    """Resuelve un comando ('!' locales incluidos) y lo manda al ESP32. True si se envio algo."""
    if not comando:
        return False
    if comando.startswith("!"):
        comando = comando_local(comando, exp, esp32)
        if comando is None:
            return False
    try:
        with _LOCK_ENVIO:
            esp32.write((comando + "\n").encode("ascii"))
    except (serial.SerialException, UnicodeEncodeError) as e:
        sys.stdout.write(f"\n[!] No se pudo enviar '{comando}': {e}\n")
        return False
    return True


# ---------------------------------------------------------------------------
# Puerto de comandos local (TCP en 127.0.0.1): otros scripts (ensayo_simulado.py) mandan comandos
# mientras communicate.py tiene el puerto serie. Una linea por comando, una linea de respuesta:
#   <comando>        -> se manda como si se escribiera en el teclado  -> "OK" / "ERROR ..."
#   ?ULTIMO          -> ruta y muestras del ultimo CSV de experimento cerrado -> "<ruta>|<muestras>"
#   ?GRABANDO        -> "1" si hay un CSV de experimento abierto, "0" si no
# ---------------------------------------------------------------------------
def servidor_comandos(esp32, exp, puerto):
    try:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", puerto))
        srv.listen(2)
    except OSError as e:
        sys.stdout.write(f"\n[!] No se pudo abrir el puerto de comandos {puerto}: {e}\n")
        return
    sys.stdout.write(f"[CMD] Puerto de comandos local: 127.0.0.1:{puerto}\n")
    while True:
        con, _ = srv.accept()
        threading.Thread(target=_atender, args=(con, esp32, exp), daemon=True).start()


def _atender(con, esp32, exp):
    with con, con.makefile("rw", encoding="utf-8", newline="\n") as f:
        for linea in f:
            cmd = linea.strip()
            if cmd.upper() == "?ULTIMO":
                ruta, n = exp.ultimo
                resp = f"{ruta or ''}|{n}"
            elif cmd.upper() == "?GRABANDO":
                resp = "1" if exp.archivo is not None else "0"
            elif exp.sesion is not None and exp.sesion.is_alive():
                resp = "ERROR hay una bateria !PRUEBAS en curso"
            elif despachar(cmd, esp32, exp):
                sys.stdout.write(f"\n> [script] {cmd}\n")
                sys.stdout.flush()
                resp = "OK"
            else:
                resp = "ERROR no enviado"
            f.write(resp + "\n")
            f.flush()


# ---------------------------------------------------------------------------
# CSV por experimento (sincronizado con el campo 'estado' del firmware)
# ---------------------------------------------------------------------------
class GrabadorExperimentos:
    def __init__(self, directorio):
        self.directorio = directorio
        self.archivo = None
        self.escritor = None
        self.estado = 0
        self.ts_inicio = 0
        self.nombre = ""
        self.etiqueta = ""
        self.muestras = 0
        self.contador = 0
        self.etiqueta_siguiente = None   # la pone un comando local (!T2V) para nombrar la proxima rampa
        self.siguiente = None            # (etiqueta, estado, directorio) del proximo CSV (!PRUEBAS)
        self.fin = threading.Event()     # se activa cada vez que se cierra un CSV
        self.ultimo = (None, 0)          # (ruta, muestras) del ultimo CSV cerrado
        self.sesion = None               # SesionPruebas en curso (!PRUEBAS)

    def preparar(self, etiqueta, estado, directorio):
        """El proximo CSV con este estado se llama <etiqueta>_<nn>_<fecha>.csv y va en directorio."""
        self.siguiente = (etiqueta, estado, directorio) if etiqueta else None

    def procesar(self, estado, timestamp, fila):
        # Cambio de tipo de perfil (p. ej. rampa -> secuencia sin pasar por 0): nuevo archivo
        if self.archivo is not None and estado != self.estado:
            self.cerrar()
        if estado != 0 and self.archivo is None:
            self._abrir(estado, timestamp)
        if self.archivo is not None:
            t_rel = ((timestamp - self.ts_inicio) & 0xFFFFFFFF) / 1e6   # tolera overflow de micros()
            self.escritor.writerow([f"{t_rel:.6f}"] + fila)
            self.muestras += 1

    def _abrir(self, estado, timestamp):
        self.contador += 1
        fecha = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        etiqueta = NOMBRES_ESTADO.get(estado, f"perfil{estado}")
        directorio = self.directorio
        if self.etiqueta_siguiente and estado == ESTADO_RAMPA:
            etiqueta = self.etiqueta_siguiente
        self.etiqueta_siguiente = None
        if self.siguiente is not None and self.siguiente[1] == estado:
            etiqueta, _, directorio = self.siguiente
            directorio = directorio or self.directorio
        self.siguiente = None
        self.etiqueta = etiqueta
        self.nombre = os.path.join(directorio, f"{etiqueta}_{self.contador:02d}_{fecha}.csv")
        self.archivo = open(self.nombre, mode="w", newline="")
        self.escritor = csv.writer(self.archivo)
        self.escritor.writerow(CABECERAS_EXP)
        self.ts_inicio = timestamp
        self.estado = estado
        self.muestras = 0
        sys.stdout.write(f"\n[EXP] Inicio de {etiqueta} -> {os.path.basename(self.nombre)}\n")

    def cerrar(self):
        if self.archivo is not None:
            self.archivo.close()
            sys.stdout.write(f"\n[EXP] Fin. {self.muestras} muestras en {os.path.basename(self.nombre)}\n")
            if self.etiqueta == ETIQUETA_T2V:
                sys.stdout.write("[T2V] Ahora:  python analisis/actualizar_torque2voltage.py"
                                 "   (--dry-run para ver el ajuste sin tocar el firmware)\n")
            self.ultimo = (self.nombre, self.muestras)
            self.fin.set()
        self.archivo = None
        self.escritor = None
        self.estado = 0


# ---------------------------------------------------------------------------
# Lector de tramas: separa paquetes binarios del texto que imprime el ESP32
# ---------------------------------------------------------------------------
class LectorTramas:
    def __init__(self, puerto_serie):
        self.ser = puerto_serie
        self.buf = bytearray()
        self.texto = bytearray()
        self.corruptas = 0         # headers falsos (resincronizaciones)
        self.basura = 0            # trozos de paquetes rotos descartados en vez de imprimirlos
        self.formato = None        # formato fijado tras verlo confirmado (footer + header siguiente)

    def _texto(self, datos):
        """Acumula bytes fuera de trama; imprime las lineas ASCII completas como [ESP32].

        El firmware solo imprime ASCII. Los bytes fuera de trama que no lo son vienen de paquetes
        rotos (ruido del motor en la linea serie): un byte binario descarta lo acumulado y la linea
        solo se imprime si parece texto. Lo descartado se cuenta en self.basura."""
        for b in datos:
            if b == 0x0A:
                linea = self.texto.decode("ascii", errors="ignore").strip()
                if linea:
                    if self._parece_texto(linea):
                        sys.stdout.write(f"\n[ESP32] {linea}\n")
                    else:
                        self.basura += 1
                self.texto.clear()
            elif 0x20 <= b < 0x7F:
                self.texto.append(b)
                if len(self.texto) > 200:
                    self.texto.clear()
            elif b not in (0x0D, 0x09):
                if self.texto:
                    self.basura += 1
                self.texto.clear()

    @staticmethod
    def _parece_texto(linea):
        """Mensajes del firmware: tienen espacios, alguna palabra de 4+ letras y casi solo
        letras, digitos y puntuacion comun. Los trozos de paquetes rotos casi nunca cumplen las tres."""
        if len(linea) < 6 or " " not in linea or not re.search(r"[A-Za-z]{4}", linea):
            return False
        normales = sum(c.isalnum() or c in " .,:;=()'-_/%+|<>!?[]*#\"" for c in linea)
        return normales / len(linea) >= 0.85

    def _detectar(self):
        """Busca un formato cuyo footer cae en su sitio Y al que le sigue otro header.
        Devuelve el formato, None si no hay ninguno, o 'esperar' si faltan bytes para decidir."""
        if len(self.buf) < 2 + TAM_CUERPO_MAX + 2:
            return "esperar"
        for fmt in FORMATOS:
            n = 2 + fmt[2]
            if self.buf[n - 1] == FOOTER and self.buf[n:n + 2] == HEADER:
                return fmt
        return None

    def _normalizar(self, fmt, datos):
        """Tupla comun: (ts, pwm, ang, ax, ay, az, gx, gy, gz, ref, tau_cmd, tau_ap,
        kx1, kx2, kr, mgl_est, estado, controlador, footer). Lo que el formato no trae va en NaN."""
        nan = float("nan")
        if fmt[1] == FORMATO_ANTIGUO:
            return datos[:10] + (nan, nan) + (nan,) * 4 + (datos[10], nan, datos[11])
        if fmt[1] == FORMATO_V5:
            return datos[:12] + (nan,) * 4 + (datos[12], nan, datos[13])
        return datos

    def paquetes(self):
        """Generador de tuplas desempaquetadas (formato v9, v5 o antiguo, detectado solo)."""
        while True:
            n = self.ser.in_waiting
            self.buf += self.ser.read(n if n else 1)
            while True:
                i = self.buf.find(HEADER)
                if i < 0:
                    # Conserva el ultimo byte por si es el inicio de un header partido
                    corte = len(self.buf) - 1 if self.buf.endswith(HEADER[:1]) else len(self.buf)
                    self._texto(self.buf[:corte])
                    del self.buf[:corte]
                    break
                if i > 0:
                    self._texto(self.buf[:i])
                    del self.buf[:i]

                fmt = None
                if self.formato is not None:
                    # Formato ya fijado: basta con el footer (detras puede venir texto del ESP32)
                    n = 2 + self.formato[2]
                    if len(self.buf) < n:
                        break
                    if self.buf[n - 1] == FOOTER:
                        fmt = self.formato
                if fmt is None:
                    fmt = self._detectar()
                    if fmt == "esperar":
                        break
                    if fmt is not None and fmt is not self.formato:
                        self.formato = fmt
                        aviso = ""
                        if fmt[1] == FORMATO_ANTIGUO:
                            aviso = (" -> el ESP32 tiene firmware ANTERIOR: Tau_cmd y Tau_aplicado quedan"
                                     " vacios. Flashea firmware/v6/mainSystem.")
                        sys.stdout.write(f"\n[i] Paquetes de telemetria: formato {fmt[0]}{aviso}\n")

                if fmt is None:
                    # Header falso: avanza un byte y resincroniza
                    self.corruptas += 1
                    del self.buf[:1]
                    continue
                n = 2 + fmt[2]
                datos = struct.unpack(fmt[1], self.buf[2:n])
                del self.buf[:n]
                yield self._normalizar(fmt, datos)


# ---------------------------------------------------------------------------
# Principal
# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="Telemetria y comandos del aeropendulo")
    ap.add_argument("puerto", nargs="?", help="Puerto serie (ej. COM5). Si se omite, se detecta.")
    ap.add_argument("--baud", type=int, default=BAUD_RATE, help=f"Baudios (default {BAUD_RATE})")
    ap.add_argument("--listar", action="store_true", help="Solo listar los puertos y salir")
    ap.add_argument("--puerto-cmd", type=int, default=PUERTO_CMD,
                    help=f"Puerto TCP local para comandos de otros scripts (default {PUERTO_CMD}, 0 = desactivado)")
    args = ap.parse_args()

    if args.listar:
        puertos = listar_puertos()
        if not puertos:
            print("No hay puertos serie.")
        for p in puertos:
            print(describir(p))
        return

    os.makedirs(DIR_REGISTROS, exist_ok=True)
    os.makedirs(DIR_EXPERIMENTOS, exist_ok=True)

    puerto = elegir_puerto(args.puerto)

    fecha_hora = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    nombre_archivo = os.path.join(DIR_REGISTROS, f"registro_datos_{fecha_hora}.csv")

    exp = GrabadorExperimentos(DIR_EXPERIMENTOS)
    paquetes_recibidos = 0
    tiempo_inicio = None
    esp32 = None

    try:
        esp32 = serial.Serial(puerto, args.baud, timeout=0.1)
        time.sleep(0.5)
        print(f"Conectado a {puerto} a {args.baud} baudios.")

        with open(nombre_archivo, mode="w", newline="") as archivo_csv:
            escritor = csv.writer(archivo_csv)
            escritor.writerow(CABECERAS_CSV)

            print(f"\n[!] Guardando telemetria en:\n    -> {nombre_archivo}")
            print("Presiona Ctrl+C para detener y guardar de forma segura.")
            print(MENU)

            threading.Thread(target=enviar_comandos, args=(esp32, exp), daemon=True).start()
            if args.puerto_cmd:
                threading.Thread(target=servidor_comandos, args=(esp32, exp, args.puerto_cmd),
                                 daemon=True).start()

            lector = LectorTramas(esp32)
            tiempo_inicio = time.time()

            for datos in lector.paquetes():
                (timestamp, pwm, angulo, ax, ay, az, gx, gy, gz, ref, tau_cmd, tau_ap,
                 kx1, kx2, kr, mgl_est, estado, ctrl, _) = datos
                fila = [timestamp, pwm, angulo, ax, ay, az, gx, gy, gz, ref, tau_cmd, tau_ap,
                        kx1, kx2, kr, mgl_est, ctrl]
                escritor.writerow(fila + [estado])
                paquetes_recibidos += 1
                if paquetes_recibidos % 50 == 0:
                    archivo_csv.flush()   # permite al visualizador leer casi en tiempo real

                exp.procesar(estado, timestamp, fila)

                if paquetes_recibidos % 200 == 0 and not (exp.sesion and exp.sesion.esperando):
                    sys.stdout.write(
                        f"\r [Grabando...] Ang: {angulo:6.2f}° | GyroZ: {gz:6.2f} rad/s | "
                        f"PWM: {pwm:5.1f}% | "
                        + ("" if math.isnan(kx2) else f"kx2: {kx2:6.2f} | ")
                        + f"Muestras: {paquetes_recibidos} | Rotas: {lector.basura}   ")
                    sys.stdout.flush()

    except KeyboardInterrupt:
        print("\n\nGrabacion detenida por el usuario.")
    except serial.SerialException as e:
        print(f"\nError de puerto serial: {e}")
        print("¿El puerto esta abierto en otro programa (Monitor Serie del IDE, otra terminal)?")
    finally:
        exp.cerrar()
        if esp32 is not None and esp32.is_open:
            esp32.close()
        if tiempo_inicio is None:
            print("\nNo se inicio la captura; no se genero registro.")
            if os.path.exists(nombre_archivo) and os.path.getsize(nombre_archivo) < 200:
                os.remove(nombre_archivo)
        else:
            tiempo_total = time.time() - tiempo_inicio
            frecuencia = paquetes_recibidos / tiempo_total if tiempo_total > 0 else 0
            print("\n" + "=" * 40)
            print(" RESUMEN DE CAPTURA")
            print("=" * 40)
            print(f" Archivo: {nombre_archivo}")
            print(f" Total de muestras: {paquetes_recibidos}")
            print(f" Frecuencia promedio: {frecuencia:.2f} Hz")
            print("=" * 40)
        os._exit(0)   # termina tambien el hilo de input() bloqueado


if __name__ == "__main__":
    main()
