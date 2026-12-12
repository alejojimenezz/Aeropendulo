"""
Captura de telemetria + consola de comandos del aeropendulo (firmware v6).

Uso:
    python communicate.py            -> detecta los puertos y deja elegir
    python communicate.py COM5       -> usa ese puerto directamente
    python communicate.py --listar   -> solo lista los puertos y sale

Guarda:
    telemetria/registros/registro_datos_<fecha>.csv     (todo lo recibido)
    telemetria/experimentos/<tipo>_<nn>_<fecha>.csv     (uno por rampa / secuencia F)

Comandos locales (empiezan por '!', los resuelve el PC):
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

BAUD_RATE = 921600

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
FORMATO_PAQUETE = "<I11fBB"                      # timestamp, 11 floats, estado, footer
TAM_CUERPO = struct.calcsize(FORMATO_PAQUETE)    # 50 bytes (sin el header) -> paquete de 52

# Firmware anterior (sin Tau_cmd / Tau_aplicado): paquete de 44 bytes. Se sigue aceptando y las
# columnas de torque quedan en NaN.
FORMATO_ANTIGUO = "<I9fBB"
TAM_CUERPO_ANTIGUO = struct.calcsize(FORMATO_ANTIGUO)   # 42 bytes -> paquete de 44
FORMATOS = (  # (nombre, formato, tamano del cuerpo)
    ("v5 (52 bytes)", FORMATO_PAQUETE, TAM_CUERPO),
    ("antiguo (44 bytes)", FORMATO_ANTIGUO, TAM_CUERPO_ANTIGUO),
)
TAM_CUERPO_MAX = max(f[2] for f in FORMATOS)

CABECERAS_CSV = [
    "Timestamp_us", "PWM_Porcentaje", "Angulo_Grados",
    "Acc_X", "Acc_Y", "Acc_Z",
    "Gyr_X", "Gyr_Y", "Gyr_Z", "Referencia", "Tau_cmd", "Tau_aplicado", "Estado",
]
CABECERAS_EXP = ["Tiempo_s"] + CABECERAS_CSV[:-1]
NOMBRES_ESTADO = {1: "escalon", 2: "rampa", 3: "rampa_desc", 4: "rampa_ascdesc", 5: "secuencia"}
ESTADO_RAMPA = 2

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
 C[n]           -> Controlador: C lista, C0 PID, C1 H-inf 'skst', C2 H-inf 'dido', C3 H-inf 'retardo', C4 H-inf 'rapido', C5 LQR, C6 MRAC
 M<wm>,<zm>     -> MRAC: modelo de referencia (Ej: M2.5,0.9)
 N<gx>,<gr>,<gth> -> MRAC: hiperparametros gamma (Ej: N10,10,50)
 X              -> MRAC: olvidar lo aprendido (parametros nominales)
 L<k1>,<k2>     -> Ganancias del LQR en N m/rad y N m s/rad (Ej: L0.02865,0.005017)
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


def comando_local(comando, exp):
    """Comandos que empiezan por '!': los resuelve el PC. Devuelve lo que hay que mandar al ESP32 o None."""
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
    sys.stdout.write(f"\n[!] Comando local desconocido: {comando}   (disponibles: !T2V)\n")
    return None


def enviar_comandos(esp32, exp):
    while True:
        try:
            comando = input().strip()
        except (EOFError, KeyboardInterrupt):
            break
        if not comando:
            continue
        if comando.startswith("!"):
            comando = comando_local(comando, exp)
            if comando is None:
                continue
        try:
            esp32.write((comando + "\n").encode("ascii"))
        except (serial.SerialException, UnicodeEncodeError) as e:
            sys.stdout.write(f"\n[!] No se pudo enviar '{comando}': {e}\n")
            continue
        sys.stdout.write(f"\033[A\r> Comando enviado: {comando.upper()}" + " " * 20 + "\n")
        sys.stdout.flush()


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
        if self.etiqueta_siguiente and estado == ESTADO_RAMPA:
            etiqueta = self.etiqueta_siguiente
        self.etiqueta_siguiente = None
        self.etiqueta = etiqueta
        self.nombre = os.path.join(self.directorio, f"{etiqueta}_{self.contador:02d}_{fecha}.csv")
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
        """Tupla comun: (ts, pwm, ang, ax, ay, az, gx, gy, gz, ref, tau_cmd, tau_ap, estado, footer)."""
        if fmt[1] == FORMATO_ANTIGUO:
            nan = float("nan")
            return datos[:10] + (nan, nan) + datos[10:]
        return datos

    def paquetes(self):
        """Generador de tuplas desempaquetadas (formato v5 o antiguo, detectado solo)."""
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

            lector = LectorTramas(esp32)
            tiempo_inicio = time.time()

            for datos in lector.paquetes():
                timestamp, pwm, angulo, ax, ay, az, gx, gy, gz, ref, tau_cmd, tau_ap, estado, _ = datos
                fila = [timestamp, pwm, angulo, ax, ay, az, gx, gy, gz, ref, tau_cmd, tau_ap]
                escritor.writerow(fila + [estado])
                paquetes_recibidos += 1
                if paquetes_recibidos % 50 == 0:
                    archivo_csv.flush()   # permite al visualizador leer casi en tiempo real

                exp.procesar(estado, timestamp, fila)

                if paquetes_recibidos % 200 == 0:
                    sys.stdout.write(
                        f"\r [Grabando...] Ang: {angulo:6.2f}° | GyroZ: {gz:6.2f} rad/s | "
                        f"PWM: {pwm:5.1f}% | Muestras: {paquetes_recibidos} | Rotas: {lector.basura}   ")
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
