"""
Fuentes de datos intercambiables, todas con la misma forma:

  - brazo:      el Braccio por USB (montaje real: el brazo hace de puente Bluetooth)
  - robot:      el robot directamente (su HC-05 emparejado con el PC, o por cable)
  - simulador:  brazo + robot simulados, sin hardware

Las dos tienen la misma forma:
    arrancar()            empieza a recibir líneas (se entregan al callback)
    enviar(texto)         manda texto al robot
    cerrar()
    descripcion()         dict para mostrar en la interfaz
"""

from __future__ import annotations

import threading
from typing import Callable, Optional

from simulador import BrazoSimulado

AlRecibir = Callable[[str], None]
AlEstado = Callable[[str, str], None]   # (estado, detalle)


def listar_puertos() -> list[dict]:
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    puertos = []
    for p in list_ports.comports():
        texto = " ".join(filter(None, [p.description, p.hwid]))
        puertos.append({
            "dispositivo": p.device,
            "descripcion": p.description or p.device,
            "bluetooth": "bluetooth" in texto.lower() or "bthenum" in texto.lower(),
        })
    return puertos


class TransporteSerie:
    def __init__(self, rol: str, puerto: str, baudios: int, al_recibir: AlRecibir,
                 al_estado: AlEstado, reiniciar_placa: bool = False) -> None:
        self.tipo = rol                  # "brazo" o "robot"
        self.reiniciar_placa = reiniciar_placa
        self.puerto = puerto
        self.baudios = baudios
        self.al_recibir = al_recibir
        self.al_estado = al_estado
        self._ser = None
        self._parar = threading.Event()
        self._hilo = threading.Thread(target=self._bucle, name=f"serie-{puerto}", daemon=True)
        self._lock = threading.Lock()
        self.estado = "conectando"
        self.detalle = ""

    def _cambiar(self, estado: str, detalle: str = "") -> None:
        self.estado, self.detalle = estado, detalle
        self.al_estado(estado, detalle)

    def arrancar(self) -> None:
        self._hilo.start()

    def _abrir(self, serial):
        ser = serial.Serial()
        ser.port, ser.baudrate, ser.timeout = self.puerto, self.baudios, 0.2
        if not self.reiniciar_placa:
            # Abrir el puerto con DTR activo reinicia el Arduino del brazo
            # (y vuelve a pedir la calibración). Así se evita.
            ser.dtr = False
            ser.rts = False
        try:
            ser.open()
        except (OSError, serial.SerialException) as e:
            if "ioctl" not in str(e).lower() and "errno 25" not in str(e).lower():
                raise
            ser = serial.Serial(self.puerto, self.baudios, timeout=0.2)   # puertos sin DTR
        return ser

    def _bucle(self) -> None:
        import serial  # pyserial
        while not self._parar.is_set():
            try:
                self._cambiar("conectando", f"Abriendo {self.puerto}")
                ser = self._abrir(serial)
                with ser:
                    self._ser = ser
                    self._cambiar("conectado", f"{self.puerto}, {self.baudios} baudios")
                    pendiente = b""
                    while not self._parar.is_set():
                        datos = ser.read(256)
                        if not datos:
                            continue
                        pendiente += datos
                        while b"\n" in pendiente:
                            linea, pendiente = pendiente.split(b"\n", 1)
                            texto = linea.decode("utf-8", errors="replace").strip("\r ")
                            if texto:
                                self.al_recibir(texto)
            except Exception as e:  # puerto ocupado, BT desconectado, etc.
                self._ser = None
                if self._parar.is_set():
                    break
                msg = str(e)
                if "could not open port" in msg and ("No such file" in msg or "FileNotFoundError" in msg
                                                     or "cannot find" in msg.lower()):
                    msg = (f"No se encuentra {self.puerto}. Comprueba el cable o que el Bluetooth "
                           f"está emparejado. Reintentando...")
                elif "PermissionError" in msg or "Access is denied" in msg or "Acceso denegado" in msg:
                    msg = (f"{self.puerto} está ocupado. Cierra el Monitor Serie de Arduino "
                           f"u otro programa que lo use.")
                self._cambiar("error", msg)
                self._parar.wait(2.0)   # reintento automático
        self._ser = None
        self._cambiar("desconectado", "")

    def enviar(self, texto: str) -> bool:
        with self._lock:
            if not self._ser:
                return False
            self._ser.write(texto.encode("ascii"))
            self._ser.flush()
            return True

    def cerrar(self) -> None:
        self._parar.set()

    def descripcion(self) -> dict:
        return {"tipo": self.tipo, "puerto": self.puerto, "baudios": self.baudios,
                "estado": self.estado, "detalle": self.detalle}


class TransporteSimulado:
    tipo = "simulador"

    def __init__(self, al_recibir: AlRecibir, al_estado: AlEstado,
                 semilla: Optional[int] = None, velocidad: float = 1.0, atajos: int = 0,
                 calibrar: bool = True) -> None:
        self.al_recibir = al_recibir
        self.al_estado = al_estado
        self.robot = BrazoSimulado(al_recibir, semilla=semilla, velocidad=velocidad,
                                   atajos=atajos, calibrar=calibrar)
        self.estado = "conectado"
        self.detalle = f"Laberinto n.º {self.robot.semilla}"

    def arrancar(self) -> None:
        self.robot.arrancar()
        self.al_estado(self.estado, self.detalle)

    def enviar(self, texto: str) -> bool:
        self.robot.escribir(texto)
        return True

    def cerrar(self) -> None:
        self.robot.apagar()

    def descripcion(self) -> dict:
        return {"tipo": self.tipo, "semilla": self.robot.semilla, "velocidad": self.robot.velocidad,
                "atajos": self.robot.atajos, "color": self.robot.color_siguiente,
                "estado": self.estado, "detalle": self.detalle}
