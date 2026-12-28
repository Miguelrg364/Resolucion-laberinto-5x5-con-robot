"""
Protocolo del montaje real:

    PC  <--USB 9600-->  Brazo Braccio (brazo_maestro)  <--Bluetooth 9600-->  Robot (laberinto.ino)

Robot -> Brazo (Bluetooth), formato que ya entiende procesarMensajeRobot():
    x,y,m       el robot está en la casilla x,y; m = mapa[x][y] del robot
                (bits: N=1, E=2, S=4, O=8, visitada=16)
    FIN         ha llegado a la meta (empieza a volver a [0,0])
    CASA        (propuesto) ha vuelto a [0,0]

Brazo -> Robot (Bluetooth):
    x,y         señal de inicio: coordenadas de la meta según el color leído

Brazo -> PC (USB): el brazo imprime texto para personas. El visor entiende:
    BT>x,y,m / BT>FIN / BT>CASA     eco de lo recibido del robot (2 líneas a añadir al brazo)
    BT<x,y                           eco de la señal de inicio enviada (ídem)
    Coordenadas 'x,y' enviadas ...   señal de inicio (texto actual, sin tocar el brazo)
    ...alcanzado la meta!            FIN (texto actual)
    SE HA DETECTADO EL COLOR ...     pregunta S/N del brazo
    ... pulse ENTER ...              calibración del sensor de color
y también acepta las líneas del robot tal cual (x,y,m / FIN / CASA) por si el PC
se conecta directamente al Bluetooth del robot o por cable.
"""

from __future__ import annotations

import re

TAM = 5
NORTE, ESTE, SUR, OESTE = 0, 1, 2, 3
MASCARA = (1, 2, 4, 8)
VISITADA = 16
NOMBRE_DIR = ("N", "E", "S", "O")

# Mismos colores y metas que brazo_maestro.ino (COORD_ROJO, COORD_NEGRO, COORD_BLANCO)
METAS_COLOR = {"ROJO": (0, 4), "NEGRO": (4, 0), "BLANCO": (4, 4)}

_RE_CASILLA = re.compile(r"^(\d)\s*,\s*(\d)\s*,\s*(\d{1,2})$")
_RE_META = re.compile(r"^(\d)\s*,\s*(\d)$")
_RE_COORD_ENVIADAS = re.compile(r"Coordenadas\s*'(\d)\s*,\s*(\d)'\s*enviadas", re.I)
_RE_COLOR = re.compile(r"DETECTADO EL COLOR\s+(\w+)", re.I)
_RE_CALIBRA = re.compile(r"Coloque el objeto\s+(\w+)", re.I)
_RE_TABLERO = re.compile(r"^[+|=]")


def _en_tablero(x: int, y: int) -> bool:
    return 0 <= x < TAM and 0 <= y < TAM


def _mensaje_robot(msg: str) -> dict | None:
    msg = msg.strip()
    up = msg.upper()
    if up == "FIN":
        return {"tipo": "meta_alcanzada"}
    if up == "CASA":
        return {"tipo": "en_inicio"}
    m = _RE_CASILLA.match(msg)
    if m:
        x, y, v = int(m[1]), int(m[2]), int(m[3])
        if _en_tablero(x, y) and v <= 31:
            return {"tipo": "casilla", "x": x, "y": y, "mascara": v}
    return None


def interpretar(linea: str) -> dict:
    """Convierte una línea recibida por el puerto en un evento. Nunca falla."""
    s = linea.strip()
    if not s:
        return {"tipo": "vacio"}

    if s.startswith("BT>"):
        ev = _mensaje_robot(s[3:])
        return ev or {"tipo": "robot_desconocido", "texto": s[3:].strip()}

    if s.startswith("BT<"):
        m = _RE_META.match(s[3:].strip())
        if m and _en_tablero(int(m[1]), int(m[2])):
            return {"tipo": "senal_inicio", "meta": [int(m[1]), int(m[2])], "eco": True}
        return {"tipo": "texto"}

    ev = _mensaje_robot(s)
    if ev:
        return ev

    m = _RE_COORD_ENVIADAS.search(s)
    if m and _en_tablero(int(m[1]), int(m[2])):
        return {"tipo": "senal_inicio", "meta": [int(m[1]), int(m[2])], "eco": False}

    if "alcanzado la meta" in s.lower():
        return {"tipo": "meta_alcanzada", "texto_brazo": True}

    m = _RE_COLOR.search(s)
    if m:
        color = m[1].upper()
        return {"tipo": "pregunta_color", "color": color,
                "meta": list(METAS_COLOR[color]) if color in METAS_COLOR else None}

    m = _RE_CALIBRA.search(s)
    if m:
        return {"tipo": "calibracion", "color": m[1].upper()}

    if "CALIBRACIÓN FINALIZADA" in s.upper() or "CALIBRACION FINALIZADA" in s.upper():
        return {"tipo": "calibracion_fin"}

    if s.lower().startswith("escriba un comando"):
        return {"tipo": "brazo_listo"}

    if "Comando no reconocido" in s or "Respuesta no válida" in s:
        return {"tipo": "brazo_error", "texto": s}

    if _RE_TABLERO.match(s):
        return {"tipo": "tablero_ascii"}

    return {"tipo": "texto"}


def describir(ev: dict) -> str:
    t = ev.get("tipo")
    if t == "casilla":
        m = ev["mascara"]
        paredes = "".join(NOMBRE_DIR[d] for d in range(4) if m & MASCARA[d]) or "ninguna"
        estado = "explorada" if m & VISITADA else "llegando"
        return f"robot en ({ev['x']},{ev['y']}), {estado}, paredes {paredes}"
    if t == "meta_alcanzada":
        return "el robot ha llegado a la meta"
    if t == "en_inicio":
        return "el robot ha vuelto a (0,0)"
    if t == "senal_inicio":
        return f"señal de inicio enviada al robot: meta ({ev['meta'][0]},{ev['meta'][1]})"
    if t == "pregunta_color":
        return f"el brazo ha leído {ev['color'].lower()} y pide confirmación"
    if t == "calibracion":
        return f"calibración: coloca el objeto {ev['color'].lower()} y pulsa Enter"
    if t == "calibracion_fin":
        return "calibración del sensor terminada"
    if t == "brazo_listo":
        return "brazo listo para recibir comandos"
    if t == "robot_desconocido":
        return "mensaje del robot no reconocido"
    return ""


def orden_inicio(x: int, y: int) -> str:
    """Cadena que espera esperarComandoBluetooth() del robot: 'x,y\\n'."""
    if not _en_tablero(x, y):
        raise ValueError(f"La meta ({x},{y}) está fuera del tablero 5x5")
    return f"{x},{y}\n"


class LectorTablero:
    """Reconstruye el tablero ASCII que imprime imprimirLaberinto() del brazo.
    Permite seguir al robot aunque el brazo no tenga las líneas de eco BT>."""

    CABECERA = "=== ESTADO DEL LABERINTO ==="

    def __init__(self) -> None:
        self._lineas: list[str] | None = None

    def alimentar(self, linea: str) -> dict | None:
        s = linea.rstrip("\r\n")
        if s.strip() == self.CABECERA:
            self._lineas = []
            return None
        if self._lineas is None:
            return None
        if s.strip().startswith("====="):
            lineas, self._lineas = self._lineas, None
            return self._interpretar(lineas)
        self._lineas.append(s)
        if len(self._lineas) > 20:
            self._lineas = None
        return None

    @staticmethod
    def _interpretar(lineas: list[str]) -> dict | None:
        # lineas[0] = borde superior; luego fila de casillas + separador, de y=4 a y=0
        if len(lineas) < 1 + 2 * TAM:
            return None
        pos = None
        este = [[False] * TAM for _ in range(TAM)]
        sur = [[False] * TAM for _ in range(TAM)]
        ocultas = [[False] * TAM for _ in range(TAM)]
        for i in range(TAM):
            y = TAM - 1 - i
            fila = lineas[1 + 2 * i].ljust(1 + 4 * TAM)
            sep = lineas[2 + 2 * i].ljust(1 + 4 * TAM)
            for x in range(TAM):
                celda = fila[1 + 4 * x: 4 + 4 * x]
                if "R" in celda:
                    pos = (x, y)
                ocultas[x][y] = "X" in celda
                este[x][y] = fila[4 + 4 * x] == "|"
                if y > 0:
                    sur[x][y] = sep[1 + 4 * x: 4 + 4 * x] == "---"
        if pos is None:
            return None
        return {"tipo": "tablero", "x": pos[0], "y": pos[1], "este": este, "sur": sur,
                "ocultas": ocultas}
