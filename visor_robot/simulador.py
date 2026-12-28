"""
Robot simulado: réplica en Python de laberinto.ino (con la telemetría añadida) y del brazo
Braccio (brazo_maestro.ino) que hace de puente Bluetooth con el PC.

Sirve para probar la interfaz y la señal de inicio sin el robot. Recibe la misma
cadena 'x,y\\n' que el robot real y emite la telemetría propuesta
("x,y,mapa" al llegar a cada casilla y tras escanearla, "FIN" y "CASA").

La lógica (máquina de estados, exploración con prioridad a casillas nuevas,
flood fill solo por zona descubierta, hitos de llegada) está copiada del
firmware, incluidas sus peculiaridades, para que lo que veas aquí sea lo que
hará el robot.
"""

from __future__ import annotations

import queue
import random
import threading
from typing import Callable, Optional

from protocolo import MASCARA, NORTE, ESTE, SUR, OESTE, TAM, VISITADA

DX = (0, 1, 0, -1)
DY = (1, 0, -1, 0)
OPUESTA = (SUR, OESTE, NORTE, ESTE)

# Tiempos aproximados del robot real, en segundos (a velocidad 1x)
T_ESCANEO = 1.25      # 3 x (servo 350 ms + medida) + vuelta a 90º
T_AVANCE = 1.3        # de cruce a cruce siguiendo la línea
T_GIRO_90 = 0.75
T_GIRO_180 = 1.3
T_PITIDOS = 0.6
T_PAUSA_META = 1.0
PASOS_MAX = 150       # protección: si la exploración no acaba, se aborta


def generar_laberinto(semilla: Optional[int] = None, atajos: int = 0) -> list[list[int]]:
    """Laberinto perfecto 5x5 (backtracking recursivo). Devuelve mapa[x][y] con
    bits de pared N,E,S,O. 'atajos' abre paredes extra para crear bucles."""
    rnd = random.Random(semilla)
    paredes = [[15] * TAM for _ in range(TAM)]
    visto = [[False] * TAM for _ in range(TAM)]
    pila = [(0, 0)]
    visto[0][0] = True
    while pila:
        x, y = pila[-1]
        vecinos = [(d, x + DX[d], y + DY[d]) for d in range(4)
                   if 0 <= x + DX[d] < TAM and 0 <= y + DY[d] < TAM
                   and not visto[x + DX[d]][y + DY[d]]]
        if not vecinos:
            pila.pop()
            continue
        d, nx, ny = rnd.choice(vecinos)
        paredes[x][y] &= ~MASCARA[d]
        paredes[nx][ny] &= ~MASCARA[OPUESTA[d]]
        visto[nx][ny] = True
        pila.append((nx, ny))
    for _ in range(atajos):
        x, y, d = rnd.randrange(TAM), rnd.randrange(TAM), rnd.randrange(4)
        nx, ny = x + DX[d], y + DY[d]
        if 0 <= nx < TAM and 0 <= ny < TAM:
            paredes[x][y] &= ~MASCARA[d]
            paredes[nx][ny] &= ~MASCARA[OPUESTA[d]]
    return paredes


class _Apagado(Exception):
    pass


class RobotSimulado:
    """Se comporta como un puerto serie: write() para enviarle órdenes y un
    callback 'emitir(linea)' por cada línea que el robot manda."""

    def __init__(self, emitir: Callable[[str], None], semilla: Optional[int] = None,
                 velocidad: float = 1.0, atajos: int = 0) -> None:
        self.emitir = emitir
        self.semilla = semilla if semilla is not None else random.randrange(10000)
        self.atajos = atajos
        self.real = generar_laberinto(self.semilla, atajos)
        self.velocidad = max(0.1, velocidad)
        self._ordenes: "queue.Queue[str]" = queue.Queue()
        self._apagar = threading.Event()
        self._hilo = threading.Thread(target=self._ejecutar, name="robot-simulado", daemon=True)

    # ------------------------------------------------------------ interfaz
    def arrancar(self) -> None:
        self._hilo.start()

    def escribir(self, datos: str) -> None:
        for linea in datos.splitlines():
            self._ordenes.put(linea)

    def apagar(self) -> None:
        self._apagar.set()
        self._ordenes.put("")

    # ---------------------------------------------------------- utilidades
    def _esperar(self, segundos: float) -> None:
        if self._apagar.wait(segundos / self.velocidad):
            raise _Apagado()

    def _tx(self, *campos) -> None:
        self.emitir(",".join(str(c) for c in campos))

    # ------------------------------------------------- réplica del firmware
    def _reset_memoria(self) -> None:
        self.mapa = [[0] * TAM for _ in range(TAM)]
        self.dist = [[0] * TAM for _ in range(TAM)]
        self.posX = self.posY = 0
        self.orientacion = NORTE
        self.metaX = self.metaY = 0
        self.estado = 0
        for i in range(TAM):
            self.mapa[i][TAM - 1] |= MASCARA[NORTE]
            self.mapa[i][0] |= MASCARA[SUR]
            self.mapa[TAM - 1][i] |= MASCARA[ESTE]
            self.mapa[0][i] |= MASCARA[OESTE]
        self.mapa[0][0] &= ~MASCARA[NORTE]
        self.mapa[0][0] &= ~MASCARA[ESTE]

    def _hay_pared(self, x, y, d) -> bool:
        if d == NORTE and y == TAM - 1: return True
        if d == SUR and y == 0: return True
        if d == ESTE and x == TAM - 1: return True
        if d == OESTE and x == 0: return True
        if not (0 <= x < TAM and 0 <= y < TAM): return True
        return bool(self.mapa[x][y] & MASCARA[d])

    def _visitada(self, x, y) -> bool:
        return bool(self.mapa[x][y] & VISITADA)

    def _visitada_dir(self, d) -> bool:
        ax, ay = self.posX + DX[d], self.posY + DY[d]
        if not (0 <= ax < TAM and 0 <= ay < TAM):
            return True
        return self._visitada(ax, ay)

    def _guardar_pared(self, x, y, d) -> None:
        self.mapa[x][y] |= MASCARA[d]
        vx, vy = x + DX[d], y + DY[d]
        if 0 <= vx < TAM and 0 <= vy < TAM:
            self.mapa[vx][vy] |= MASCARA[OPUESTA[d]]

    def _pared_real(self, d) -> bool:
        """Lo que mediría el ultrasonido: hay pared física (o el borde)."""
        x, y = self.posX, self.posY
        nx, ny = x + DX[d], y + DY[d]
        if not (0 <= nx < TAM and 0 <= ny < TAM):
            return True
        return bool(self.real[x][y] & MASCARA[d])

    def _escanear_y_mapear(self) -> None:
        o = self.orientacion
        self._esperar(T_ESCANEO)
        for d in ((o + 1) % 4, o, (o + 3) % 4):   # derecha, frente, izquierda
            if self._pared_real(d):
                self._guardar_pared(self.posX, self.posY, d)

    def _marcar_y_enviar(self) -> None:
        self.mapa[self.posX][self.posY] |= VISITADA
        self._tx_casilla()

    def _tx_casilla(self) -> None:
        # Telemetría propuesta para laberinto.ino: "x,y,mapa[x][y]"
        self._tx(self.posX, self.posY, self.mapa[self.posX][self.posY])

    def _girar(self, grados: int) -> None:
        if grados == 90:
            self.orientacion = (self.orientacion + 1) % 4
            self._esperar(T_GIRO_90)
        elif grados == -90:
            self.orientacion = (self.orientacion + 3) % 4
            self._esperar(T_GIRO_90)
        elif grados == 180:
            self.orientacion = (self.orientacion + 2) % 4
            self._esperar(T_GIRO_180)

    def _avanzar_hasta_cruce(self) -> None:
        self._esperar(T_AVANCE)
        nx = self.posX + DX[self.orientacion]
        ny = self.posY + DY[self.orientacion]
        if not (0 <= nx < TAM and 0 <= ny < TAM) or (self.real[self.posX][self.posY] & MASCARA[self.orientacion]):
            # El robot real chocaría: en el simulador se avisa y no se mueve
            self._tx(f"CHOQUE {self.posX} {self.posY}")
            return
        self.posX, self.posY = nx, ny

    def _flood_fill(self, destX, destY) -> None:
        d = [[255] * TAM for _ in range(TAM)]
        d[destX][destY] = 0
        cambios = True
        while cambios:
            cambios = False
            for x in range(TAM):
                for y in range(TAM):
                    if d[x][y] == 255:
                        continue
                    for dr in range(4):
                        nx, ny = x + DX[dr], y + DY[dr]
                        if self._hay_pared(x, y, dr) or not (0 <= nx < TAM and 0 <= ny < TAM):
                            continue
                        if (self._visitada(nx, ny) or (nx == 0 and ny == 0)) and d[nx][ny] == 255:
                            d[nx][ny] = d[x][y] + 1
                            cambios = True
        self.dist = d

    def _decision_exploracion(self) -> None:
        o = self.orientacion
        der, fr, izq = (o + 1) % 4, o, (o + 3) % 4
        der_l = not self._hay_pared(self.posX, self.posY, der)
        fr_l = not self._hay_pared(self.posX, self.posY, fr)
        izq_l = not self._hay_pared(self.posX, self.posY, izq)
        if der_l and not self._visitada_dir(der): self._girar(90)
        elif fr_l and not self._visitada_dir(fr): pass
        elif izq_l and not self._visitada_dir(izq): self._girar(-90)
        elif der_l: self._girar(90)
        elif fr_l: pass
        elif izq_l: self._girar(-90)
        else: self._girar(180)

    def _decision_flood_fill(self) -> None:
        o = self.orientacion
        actual = self.dist[self.posX][self.posY]

        def baja(d):
            nx, ny = self.posX + DX[d], self.posY + DY[d]
            return (not self._hay_pared(self.posX, self.posY, d)
                    and 0 <= nx < TAM and 0 <= ny < TAM
                    and self.dist[nx][ny] == actual - 1)

        if baja(o): pass
        elif baja((o + 1) % 4): self._girar(90)
        elif baja((o + 3) % 4): self._girar(-90)
        else: self._girar(180)

    def _esperar_orden(self) -> None:
        try:
            linea = self._ordenes.get(timeout=0.2)
        except queue.Empty:
            return
        if self._apagar.is_set():
            raise _Apagado()
        b = linea.strip()
        if len(b) < 3 or b[1] != "," or not b[0].isdigit() or not b[2].isdigit():
            return
        x, y = int(b[0]), int(b[2])
        if not (0 <= x < TAM and 0 <= y < TAM):
            return
        self.metaX, self.metaY = x, y
        if (x, y) == (self.posX, self.posY):
            self._esperar(T_PITIDOS)
            return
        self._flood_fill(x, y)
        self._esperar(T_PITIDOS)
        self.estado = 3 if self.dist[self.posX][self.posY] < 255 else 1
        self.pasos = 0

    def _hitos(self) -> None:
        if self.estado in (1, 3) and (self.posX, self.posY) == (self.metaX, self.metaY):
            if not self._visitada(self.posX, self.posY):
                self._escanear_y_mapear()
                self._marcar_y_enviar()
            self._tx("FIN")
            self._esperar(T_PITIDOS + T_PAUSA_META)
            self._flood_fill(0, 0)
            self.estado = 2
        elif self.estado == 2 and (self.posX, self.posY) == (0, 0):
            self._esperar(0.3)
            if self.orientacion == ESTE: self._girar(-90)
            elif self.orientacion == SUR: self._girar(180)
            elif self.orientacion == OESTE: self._girar(90)
            self._esperar(T_PITIDOS)
            self.estado = 0
            self._tx("CASA")

    def _ejecutar(self) -> None:
        try:
            self._reset_memoria()
            self._esperar(0.4)
            while not self._apagar.is_set():
                if self.estado == 0:
                    self._esperar_orden()
                    continue
                if self.estado == 1 and not self._visitada(self.posX, self.posY):
                    self._escanear_y_mapear()
                    self._marcar_y_enviar()
                if self.estado == 1:
                    self._decision_exploracion()
                else:
                    self._decision_flood_fill()
                self._avanzar_hasta_cruce()
                self._tx_casilla()
                self._hitos()
                self.pasos += 1
                if self.estado != 0 and self.pasos > PASOS_MAX:
                    self._tx("ABORTADO")
                    self.estado = 0
                self._esperar(0.2)
        except _Apagado:
            pass


# ============================================================================
#  Brazo Braccio simulado (brazo_maestro.ino): puente entre el PC y el robot
# ============================================================================
COLORES = {"ROJO": "0,4", "NEGRO": "4,0", "BLANCO": "4,4"}   # COORD_* del brazo
LECTURAS = {"ROJO": (52, 140, 118), "NEGRO": (190, 205, 160), "BLANCO": (28, 30, 24),
            "NINGUNO": (99, 99, 99)}


class BrazoSimulado:
    """Imita lo que el brazo imprime por USB y cómo responde a los comandos del
    Monitor Serie. Incluye las 2 líneas de eco propuestas (BT> y BT<) y el
    mensaje CASA; con eco=False se comporta como el brazo actual sin tocar."""

    def __init__(self, emitir: Callable[[str], None], semilla: Optional[int] = None,
                 velocidad: float = 1.0, atajos: int = 0, calibrar: bool = True,
                 eco: bool = True) -> None:
        self.emitir = emitir
        self.eco = eco
        self.calibrar = calibrar
        self.color_siguiente: Optional[str] = None     # None = aleatorio
        self.robot = RobotSimulado(self._desde_robot, semilla=semilla,
                                   velocidad=velocidad, atajos=atajos)
        self._ordenes: "queue.Queue[str]" = queue.Queue()
        self._apagar = threading.Event()
        self._lock = threading.Lock()
        self._rnd = random.Random()
        self.mapa_visual = [[0] * TAM for _ in range(TAM)]
        self.pos = (0, 0)
        self._hilo = threading.Thread(target=self._ejecutar, name="brazo-simulado", daemon=True)

    # mismo interfaz que RobotSimulado
    @property
    def semilla(self): return self.robot.semilla
    @property
    def real(self): return self.robot.real
    @property
    def atajos(self): return self.robot.atajos
    @property
    def velocidad(self): return self.robot.velocidad
    @velocidad.setter
    def velocidad(self, v): self.robot.velocidad = max(0.1, v)

    def arrancar(self) -> None:
        self.robot.arrancar()
        self._hilo.start()

    def escribir(self, datos: str) -> None:
        lineas = datos.split("\n")
        if datos.endswith("\n"):
            lineas = lineas[:-1]
        for linea in lineas:
            self._ordenes.put(linea)

    def apagar(self) -> None:
        self._apagar.set()
        self._ordenes.put("")
        self.robot.apagar()

    # --------------------------------------------------------- utilidades
    def _print(self, texto: str = "") -> None:
        with self._lock:
            for linea in texto.split("\n"):
                self.emitir(linea)

    def _esperar(self, s: float) -> None:
        if self._apagar.wait(s / max(1.0, self.robot.velocidad)):
            raise _Apagado()

    def _leer(self) -> str:
        while True:
            try:
                linea = self._ordenes.get(timeout=0.2)
            except queue.Empty:
                continue
            finally:
                if self._apagar.is_set():
                    raise _Apagado()
            return linea

    # ------------------------------------------------- recepción Bluetooth
    def _desde_robot(self, msg: str) -> None:
        if self.eco:
            self._print("BT>" + msg)
        if msg == "FIN":
            self._print("[BT RECIBIDO] ¡El robot ha alcanzado la meta!")
            self._imprimir_laberinto()
            return
        if msg == "CASA" and self.eco:
            self._print("[BT RECIBIDO] El robot ha vuelto a la casilla de inicio")
            return
        partes = msg.split(",")
        if len(partes) == 3 and all(p.isdigit() for p in partes):
            x, y, d = (int(p) for p in partes)
            if 0 <= x < TAM and 0 <= y < TAM:
                self._actualizar(x, y, d)
                self._imprimir_laberinto()
                return
        self._print("[BT ERROR] El mensaje recibido no se ajusta al formato esperado: ")
        self._print(msg)

    def _actualizar(self, x, y, datos) -> None:
        self.pos = (x, y)
        self.mapa_visual[x][y] |= (datos | VISITADA)
        mv = self.mapa_visual
        if datos & MASCARA[NORTE] and y < TAM - 1: mv[x][y + 1] |= MASCARA[SUR]
        if datos & MASCARA[ESTE] and x < TAM - 1: mv[x + 1][y] |= MASCARA[OESTE]
        if datos & MASCARA[SUR] and y > 0: mv[x][y - 1] |= MASCARA[NORTE]
        if datos & MASCARA[OESTE] and x > 0: mv[x - 1][y] |= MASCARA[ESTE]

    def _visible(self, x, y) -> bool:
        mv = self.mapa_visual
        if mv[x][y] & VISITADA: return True
        if y < TAM - 1 and mv[x][y + 1] & VISITADA and not mv[x][y + 1] & MASCARA[SUR]: return True
        if y > 0 and mv[x][y - 1] & VISITADA and not mv[x][y - 1] & MASCARA[NORTE]: return True
        if x < TAM - 1 and mv[x + 1][y] & VISITADA and not mv[x + 1][y] & MASCARA[OESTE]: return True
        if x > 0 and mv[x - 1][y] & VISITADA and not mv[x - 1][y] & MASCARA[ESTE]: return True
        return False

    def _imprimir_laberinto(self) -> None:
        out = ["", "=== ESTADO DEL LABERINTO ===", "+---+---+---+---+---+"]
        for y in range(TAM - 1, -1, -1):
            fila = "|"
            for x in range(TAM):
                fila += " R " if (x, y) == self.pos else ("   " if self._visible(x, y) else " X ")
                fila += "|" if x == TAM - 1 or self.mapa_visual[x][y] & MASCARA[ESTE] else " "
            out.append(fila)
            if y == 0:
                out.append("+---+---+---+---+---+")
            else:
                out.append("+" + "".join(("---" if self.mapa_visual[x][y] & MASCARA[SUR] else "   ") + "+"
                                         for x in range(TAM)))
        out.append("============================")
        self._print("\n".join(out))

    # ------------------------------------------------------ bucle del brazo
    def _calibrar(self) -> None:
        self._print("--- ASISTENTE DE CALIBRACIÓN DE COLORES ---")
        for i, c in enumerate(("ROJO", "NEGRO", "BLANCO"), 1):
            self._print(f"{i}. Coloque el objeto {c} frente al sensor y pulse ENTER...")
            self._leer()
            self._esperar(0.2)
            self._print(f"-> ¡{c.capitalize()} calibrado!")
        self._print("--- CALIBRACIÓN FINALIZADA ---\n")

    def _ejecutar(self) -> None:
        try:
            self._esperar(0.5)
            if self.calibrar:
                self._calibrar()
            self._print("Escriba un comando (B1, B2, B3, TOLVA, COGER, SOLTAR):")
            penultimo = ultimo = ""
            while True:
                cmd = self._leer().strip().upper()
                if cmd:
                    self._print(f"Comando recibido: [{cmd}]")
                valido = True
                if cmd in ("B1", "B2", "B3", "TOLVA"):
                    self._esperar(1.2)
                    xy = {"B1": (-137, 125), "B2": (-164, 61), "B3": (-185, -10), "TOLVA": (-118, -36)}[cmd]
                    self._print(f"Posicionado en ({xy[0]:.2f},{xy[1]:.2f})")
                    self._print("Valores motores: 152,64,118,40,45,73")
                elif cmd in ("COGER", "SOLTAR"):
                    self._print("Bajando para coger..." if cmd == "COGER" else "Bajando hombro para soltar...")
                    self._esperar(2.4)
                elif cmd:
                    self._print("Comando no reconocido. Use: B1, B2, B3, TOLVA, COGER, SOLTAR")
                    valido = False
                else:
                    valido = False
                if not valido:
                    continue
                penultimo, ultimo = ultimo, cmd
                if penultimo == "TOLVA" and ultimo == "SOLTAR":
                    self._secuencia_color()
                    penultimo = ultimo = ""
        except _Apagado:
            pass

    def _secuencia_color(self) -> None:
        while True:
            self._print("Secuencia detectada (TOLVA -> SOLTAR). Escaneando color...")
            self._esperar(0.3)
            color = self.color_siguiente or self._rnd.choice(list(COLORES))
            r, g, b = LECTURAS.get(color, (99, 99, 99))
            self._print(f"Lectura actual -> R:{r} G:{g} B:{b}")
            self._print(f"SE HA DETECTADO EL COLOR {color}, ¿DESEAS ENVIAR LA ORDEN? (S/N)")
            resp = self._leer().strip().upper()
            if resp == "S":
                coords = COLORES.get(color)
                if coords:
                    if self.eco:
                        self._print("BT<" + coords)
                    self.robot.escribir(coords + "\r\n")
                    self._print(f"Coordenadas '{coords}' enviadas por Bluetooth. "
                                f"Esperando telemetría del robot...")
                    return
                self._print("Color no reconocido. Re-escaneando...")
            elif resp == "N":
                self._print("Orden rechazada. Re-escaneando...")
            else:
                self._print("Respuesta no válida. Por favor introduce 'S' o 'N'.")
