"""
API de alto nivel: estado del laberinto tal y como lo conoce el robot.

Recibe los eventos de protocolo.interpretar() y mantiene:
  - posición del robot y orientación (deducida de cada movimiento)
  - hito de la misión: esperando, mision, meta, regresando, en_inicio
  - lo que pide el brazo (calibración, confirmación del color)
  - paredes conocidas, casillas exploradas (visitadas y escaneadas)
    y casillas descubiertas (accesibles pero aún sin pisar)
  - recorrido de ida y de vuelta
  - camino de vuelta a [0,0], calculado con la MISMA lógica que el firmware
    (calcularFloodFill + ejecutarDecisionFloodFill), así que coincide con la
    ruta que va a hacer el robot, incluidos los desempates.

No sabe nada de puertos serie ni de web: se puede usar desde un script, un test
o cualquier otra interfaz.
"""

from __future__ import annotations

import time
from typing import Optional

from protocolo import MASCARA, NORTE, ESTE, SUR, OESTE, TAM, VISITADA  # noqa: F401

DX = (0, 1, 0, -1)
DY = (1, 0, -1, 0)
OPUESTA = (SUR, OESTE, NORTE, ESTE)

Casilla = tuple[int, int]


def _dentro(x: int, y: int) -> bool:
    return 0 <= x < TAM and 0 <= y < TAM


class Laberinto:
    def __init__(self) -> None:
        self.reiniciar()

    # ------------------------------------------------------------------ estado
    def reiniciar(self) -> None:
        """Equivale a encender el robot: memoria vacía, en [0,0] mirando al norte."""
        self.paredes = [[0] * TAM for _ in range(TAM)]    # bits N,E,S,O de pared
        self.conocidas = [[0] * TAM for _ in range(TAM)]  # bits de lados ya medidos
        self.visitadas: set[Casilla] = set()
        self.x, self.y, self.o = 0, 0, NORTE
        self.robot_visto = False
        self.eco_visto = False           # el brazo reenvía con BT> (si no, se lee su tablero)
        self.meta: Optional[Casilla] = None
        self.meta_pendiente: Optional[Casilla] = None
        self.hito = "esperando"          # esperando | mision | meta | regresando | en_inicio
        self.recorrido: list[Casilla] = []
        self.regreso: list[Casilla] = []
        self.camino_vuelta: Optional[list[Casilla]] = None
        self.mision = 0
        self.pasos = 0
        self.t_inicio: Optional[float] = None
        self.t_fin: Optional[float] = None
        self.brazo = {"pregunta": None, "calibrando": None, "listo": False}
        self._borde_virtual()

    def _borde_virtual(self) -> None:
        for i in range(TAM):
            self._marcar_pared(i, TAM - 1, NORTE)
            self._marcar_pared(i, 0, SUR)
            self._marcar_pared(TAM - 1, i, ESTE)
            self._marcar_pared(0, i, OESTE)

    def _marcar_pared(self, x: int, y: int, d: int) -> None:
        self.paredes[x][y] |= MASCARA[d]
        self.conocidas[x][y] |= MASCARA[d]

    def hay_pared(self, x: int, y: int, d: int) -> bool:
        """Réplica de hayPared() del firmware."""
        if d == NORTE and y == TAM - 1:
            return True
        if d == SUR and y == 0:
            return True
        if d == ESTE and x == TAM - 1:
            return True
        if d == OESTE and x == 0:
            return True
        if not _dentro(x, y):
            return True
        return bool(self.paredes[x][y] & MASCARA[d])

    # --------------------------------------------------------------- eventos
    def _empezar_mision(self, meta: Optional[Casilla]) -> None:
        self.meta = meta
        self.meta_pendiente = None
        self.hito = "mision"
        self.mision += 1
        self.recorrido = [(self.x, self.y)]
        self.regreso = []
        self.camino_vuelta = None
        self.pasos = 0
        self.t_inicio, self.t_fin = time.time(), None
        self.brazo["pregunta"] = None

    def aplicar(self, ev: dict) -> list[str]:
        """Aplica un evento. Devuelve 'novedades' para avisos en la interfaz."""
        t = ev.get("tipo")
        nov: list[str] = []

        if t == "senal_inicio":
            meta = tuple(ev["meta"])
            duplicada = self.hito == "mision" and self.meta == meta and self.pasos == 0
            if not duplicada:
                self._empezar_mision(meta)
                nov.append("senal_inicio")

        elif t == "casilla":
            x, y, m = ev["x"], ev["y"], ev["mascara"]
            self.eco_visto = True
            nov += self._mover(x, y)
            # paredes que manda el robot (incluye espejos y bordes de su memoria)
            for d in range(4):
                if m & MASCARA[d]:
                    self._marcar_pared(x, y, d)
                    nx, ny = x + DX[d], y + DY[d]
                    if _dentro(nx, ny):
                        self._marcar_pared(nx, ny, OPUESTA[d])
            if m & VISITADA:
                # casilla escaneada: sus 4 lados son conocidos
                for d in range(4):
                    self.conocidas[x][y] |= MASCARA[d]
                    nx, ny = x + DX[d], y + DY[d]
                    if _dentro(nx, ny):
                        self.conocidas[nx][ny] |= MASCARA[OPUESTA[d]]
                if (x, y) not in self.visitadas:
                    self.visitadas.add((x, y))
                    nov.append("casilla_explorada")
            nov += self._comprobar_casa()

        elif t == "tablero" and not self.eco_visto:
            # Brazo sin eco BT>: se usa el tablero ASCII que imprime
            x, y = ev["x"], ev["y"]
            nov += self._mover(x, y)
            for cx in range(TAM):
                for cy in range(TAM):
                    if ev["este"][cx][cy] and cx < TAM - 1:
                        self._marcar_pared(cx, cy, ESTE)
                        self._marcar_pared(cx + 1, cy, OESTE)
                    if ev["sur"][cx][cy]:
                        self._marcar_pared(cx, cy, SUR)
                        self._marcar_pared(cx, cy - 1, NORTE)
            if (x, y) not in self.visitadas:
                self.visitadas.add((x, y))
                nov.append("casilla_explorada")
            nov += self._comprobar_casa()

        elif t == "meta_alcanzada":
            if self.hito not in ("meta", "regresando", "en_inicio"):
                if self.hito == "esperando":
                    self._empezar_mision(None)
                self.meta = (self.x, self.y)   # el robot manda FIN estando en la meta
                self.hito = "meta"
                self.visitadas.add(self.meta)
                self.camino_vuelta = self.ruta_del_robot(self.meta, self.o, (0, 0))
                self.regreso = [self.meta]
                nov.append("meta_alcanzada")

        elif t == "en_inicio":
            if self.hito in ("meta", "regresando"):
                self.x, self.y = 0, 0
                if self.regreso and self.regreso[-1] != (0, 0):
                    self.regreso.append((0, 0))
                self._llegar_a_casa()
                nov.append("en_inicio")

        elif t == "pregunta_color":
            self.brazo["pregunta"] = {"color": ev["color"], "meta": ev["meta"]}
            self.brazo["calibrando"] = None
            nov.append("pregunta_color")

        elif t == "calibracion":
            self.brazo["calibrando"] = ev["color"]
            nov.append("calibracion")

        elif t in ("calibracion_fin", "brazo_listo"):
            self.brazo["calibrando"] = None
            self.brazo["listo"] = True

        return nov

    def _mover(self, x: int, y: int) -> list[str]:
        nov: list[str] = []
        self.robot_visto = True
        if (x, y) == (self.x, self.y):
            return nov
        for d in range(4):
            if (self.x + DX[d], self.y + DY[d]) == (x, y):
                self.o = d          # orientación deducida del movimiento
                break
        if self.hito in ("esperando", "en_inicio"):
            self._empezar_mision(None)   # telemetría sin haber visto la señal
            nov.append("mision_sin_senal")
        if self.hito == "meta":
            self.hito = "regresando"
        self.x, self.y = x, y
        self.pasos += 1
        tramo = self.regreso if self.hito == "regresando" else self.recorrido
        if not tramo or tramo[-1] != (x, y):
            tramo.append((x, y))
        return nov

    def _comprobar_casa(self) -> list[str]:
        if self.hito == "regresando" and (self.x, self.y) == (0, 0):
            self._llegar_a_casa()
            return ["en_inicio"]
        return []

    def _llegar_a_casa(self) -> None:
        self.hito = "en_inicio"
        self.o = NORTE                 # el firmware se realinea al norte
        self.t_fin = time.time()

    # ---------------------------------------------------- réplica del firmware
    def flood_fill(self, destino: Casilla) -> list[list[int]]:
        """Réplica de calcularFloodFill(): solo se propaga por casillas visitadas."""
        dist = [[255] * TAM for _ in range(TAM)]
        dx, dy = destino
        dist[dx][dy] = 0
        cambios = True
        while cambios:
            cambios = False
            for x in range(TAM):
                for y in range(TAM):
                    if dist[x][y] == 255:
                        continue
                    for d in range(4):
                        nx, ny = x + DX[d], y + DY[d]
                        if self.hay_pared(x, y, d) or not _dentro(nx, ny):
                            continue
                        if ((nx, ny) in self.visitadas or (nx, ny) == (0, 0)) and dist[nx][ny] == 255:
                            dist[nx][ny] = dist[x][y] + 1
                            cambios = True
        return dist

    def ruta_del_robot(self, origen: Casilla, orientacion: int, destino: Casilla) -> Optional[list[Casilla]]:
        """Simula ejecutarDecisionFloodFill() paso a paso: prioridad frente,
        derecha, izquierda y, si nada encaja, media vuelta."""
        dist = self.flood_fill(destino)
        x, y = origen
        o = orientacion
        if dist[x][y] == 255:
            return None
        ruta = [(x, y)]
        for _ in range(TAM * TAM * 2):
            if (x, y) == destino:
                return ruta
            actual = dist[x][y]
            elegida = None
            for d in (o, (o + 1) % 4, (o + 3) % 4):
                nx, ny = x + DX[d], y + DY[d]
                if not self.hay_pared(x, y, d) and _dentro(nx, ny) and dist[nx][ny] == actual - 1:
                    elegida = d
                    break
            o = elegida if elegida is not None else (o + 2) % 4
            x, y = x + DX[o], y + DY[o]
            if not _dentro(x, y):
                return None
            ruta.append((x, y))
        return None

    # ------------------------------------------------------------- consultas
    def descubiertas(self) -> list[Casilla]:
        """Casillas no pisadas a las que se sabe que se puede llegar."""
        res = set()
        for (x, y) in self.visitadas:
            for d in range(4):
                nx, ny = x + DX[d], y + DY[d]
                if (_dentro(nx, ny) and (nx, ny) not in self.visitadas
                        and not self.hay_pared(x, y, d)):
                    res.add((nx, ny))
        return sorted(res)

    def instantanea(self) -> dict:
        ahora = time.time()
        if self.t_inicio is None:
            transcurrido = 0.0
        else:
            transcurrido = (self.t_fin or ahora) - self.t_inicio
        return {
            "tam": TAM,
            "robot": {"x": self.x, "y": self.y, "o": self.o, "visto": self.robot_visto},
            "hito": self.hito,
            "meta": list(self.meta) if self.meta else None,
            "meta_pendiente": list(self.meta_pendiente) if self.meta_pendiente else None,
            "paredes": self.paredes,
            "conocidas": self.conocidas,
            "visitadas": sorted([list(c) for c in self.visitadas]),
            "descubiertas": [list(c) for c in self.descubiertas()],
            "recorrido": [list(c) for c in self.recorrido],
            "regreso": [list(c) for c in self.regreso],
            "camino_vuelta": [list(c) for c in self.camino_vuelta] if self.camino_vuelta else None,
            "mision": self.mision,
            "pasos": self.pasos,
            "segundos": round(transcurrido, 1),
            "cronometro_activo": self.t_inicio is not None and self.t_fin is None,
            "brazo": self.brazo,
        }
