"""
Visor del robot de laberinto 5x5: servidor local.

    python app.py                         brazo + robot simulados (sin hardware)
    python app.py --brazo COM5            montaje real: Braccio por USB (puente Bluetooth)
    python app.py --robot COM7            robot directo (su HC-05 emparejado con el PC)
    python app.py --velocidad 3           simulador a 3x

Abre http://localhost:8000. La señal de inicio sale del brazo (TOLVA, SOLTAR,
lee el color y confirmas con S); en modo robot directo la manda el propio visor.

API (por si otra parte del proyecto la quiere usar):
    GET  /api/estado                 estado completo del laberinto y del robot
    POST /api/linea   {"texto":"S"}   manda una línea al brazo o al robot ("" = Enter)
    POST /api/inicio  {"x":2,"y":3}   señal de inicio directa (solo modo robot)
    POST /api/vista/reiniciar        borra el mapa de la interfaz
    GET  /api/puertos                puertos serie disponibles
    POST /api/conexion               {"modo":"brazo"|"robot"|"simulador","puerto":"COM5"}
    GET  /api/sim/laberinto          laberinto real del simulador
    POST /api/sim/nuevo              {"semilla":12,"atajos":0}
    POST /api/sim/velocidad          {"factor":2}
    POST /api/sim/color              {"color":"ROJO"|"NEGRO"|"BLANCO"|"NINGUNO"|null}
    WS   /ws                         eventos en tiempo real
"""

from __future__ import annotations

import argparse
import asyncio
from contextlib import asynccontextmanager
import os
import sys
import threading
import time
import webbrowser
from collections import deque
from pathlib import Path
from typing import Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect   # noqa: E402
from fastapi.responses import FileResponse                                    # noqa: E402
from fastapi.staticfiles import StaticFiles                                   # noqa: E402
from pydantic import BaseModel, Field                                         # noqa: E402

from laberinto import Laberinto                                               # noqa: E402
from protocolo import LectorTablero, describir, interpretar, orden_inicio, TAM  # noqa: E402
from transportes import TransporteSerie, TransporteSimulado, listar_puertos   # noqa: E402

ESTATICOS = Path(__file__).resolve().parent / "static"


# --------------------------------------------------------------------- núcleo
class Centro:
    """Une transporte, estado del laberinto y clientes WebSocket."""

    def __init__(self) -> None:
        self.laberinto = Laberinto()
        self.lector_tablero = LectorTablero()
        self.transporte = None
        self.generacion = 0
        self.registro: deque = deque(maxlen=400)
        self._id = 0
        self.clientes: set[WebSocket] = set()
        self.loop: Optional[asyncio.AbstractEventLoop] = None
        self.config = {"modo": "simulador", "puerto": None, "baudios": 9600,
                       "semilla": None, "velocidad": 1.0, "atajos": 0}

    # -------------------------------------------------------- transporte
    def conectar(self, modo: str, puerto: Optional[str] = None, baudios: Optional[int] = None,
                 semilla: Optional[int] = None, velocidad: Optional[float] = None,
                 atajos: Optional[int] = None, calibrar: bool = True) -> None:
        if self.transporte:
            self.transporte.cerrar()
        self.generacion += 1
        gen = self.generacion
        self.laberinto.reiniciar()
        self.lector_tablero = LectorTablero()

        def al_recibir(linea: str) -> None:
            if self.loop:
                self.loop.call_soon_threadsafe(self._recibido, gen, linea)

        def al_estado(estado: str, detalle: str) -> None:
            if self.loop:
                self.loop.call_soon_threadsafe(self._estado_conexion, gen, estado, detalle)

        if modo in ("brazo", "robot"):
            if not puerto:
                raise ValueError("Falta el puerto serie (por ejemplo COM5)")
            self.config.update(modo=modo, puerto=puerto, baudios=baudios or self.config["baudios"])
            self.transporte = TransporteSerie(modo, puerto, self.config["baudios"], al_recibir, al_estado)
            quien = "el brazo" if modo == "brazo" else "el robot"
            self._apuntar("sis", f"Conectando con {quien} en {puerto}")
        else:
            if velocidad is not None:
                self.config["velocidad"] = velocidad
            if atajos is not None:
                self.config["atajos"] = atajos
            self.config.update(modo="simulador", semilla=semilla)
            self.transporte = TransporteSimulado(al_recibir, al_estado, semilla=semilla,
                                                 velocidad=self.config["velocidad"],
                                                 atajos=self.config["atajos"], calibrar=calibrar)
            self._apuntar("sis", f"Brazo y robot simulados, laberinto n.º {self.transporte.robot.semilla}")
        self.transporte.arrancar()
        self._difundir(novedades=["conexion"])

    def enviar(self, texto: str) -> bool:
        ok = bool(self.transporte and self.transporte.enviar(texto))
        visible = texto.strip() or "⏎ (Enter)"
        self._apuntar("tx" if ok else "sis", visible if ok else
                      f"No se pudo enviar '{visible}': no hay conexión")
        self._difundir()
        return ok

    # ------------------------------------------------------------ eventos
    def _recibido(self, gen: int, linea: str) -> None:
        if gen != self.generacion:
            return
        ev = interpretar(linea)
        novedades = self.laberinto.aplicar(ev)
        self._apuntar("rx", linea, describir(ev), ev.get("tipo"))
        tablero = self.lector_tablero.alimentar(linea)
        if tablero:
            novedades += self.laberinto.aplicar(tablero)
        self._difundir(novedades=novedades)

    def _estado_conexion(self, gen: int, estado: str, detalle: str) -> None:
        if gen != self.generacion:
            return
        if estado == "error" and detalle != getattr(self, "_ultimo_error", None):
            self._apuntar("sis", detalle)      # cada error distinto, una sola vez
        self._ultimo_error = detalle if estado == "error" else None
        self._difundir(novedades=["conexion"])

    def _apuntar(self, dir_: str, linea: str, desc: str = "", tipo: str = "") -> None:
        self._id += 1
        self._ultima = {"id": self._id, "t": time.time(), "dir": dir_, "linea": linea,
                        "desc": desc, "tipo": tipo}
        self.registro.append(self._ultima)
        self._pendientes = getattr(self, "_pendientes", [])
        self._pendientes.append(self._ultima)

    def conexion(self) -> dict:
        d = self.transporte.descripcion() if self.transporte else {"tipo": "ninguno", "estado": "desconectado"}
        return d

    def mensaje(self, novedades=None, completo=False) -> dict:
        m = {"tipo": "actualizacion", "estado": self.laberinto.instantanea(),
             "conexion": self.conexion(), "novedades": novedades or []}
        if completo:
            m["registro"] = list(self.registro)
        else:
            m["registro_nuevo"] = getattr(self, "_pendientes", [])
        return m

    def _difundir(self, novedades=None) -> None:
        msg = self.mensaje(novedades)
        self._pendientes = []
        for ws in list(self.clientes):
            asyncio.ensure_future(self._mandar(ws, msg))

    async def _mandar(self, ws: WebSocket, msg: dict) -> None:
        try:
            await ws.send_json(msg)
        except Exception:
            self.clientes.discard(ws)


centro = Centro()


@asynccontextmanager
async def ciclo_de_vida(app_: FastAPI):
    centro.loop = asyncio.get_running_loop()
    centro.conectar(**app_.state.inicial)
    yield
    if centro.transporte:
        centro.transporte.cerrar()


app = FastAPI(title="Visor robot laberinto 5x5", lifespan=ciclo_de_vida)
app.state.inicial = {"modo": "simulador"}


# ------------------------------------------------------------------- modelos
class Meta(BaseModel):
    x: int = Field(ge=0, le=TAM - 1)
    y: int = Field(ge=0, le=TAM - 1)
    forzar: bool = False


class Linea(BaseModel):
    texto: str = Field(default="", max_length=40)


class Conexion(BaseModel):
    modo: str
    puerto: Optional[str] = None
    baudios: Optional[int] = None
    semilla: Optional[int] = None


class NuevoSim(BaseModel):
    semilla: Optional[int] = None
    atajos: int = Field(default=0, ge=0, le=12)


class Velocidad(BaseModel):
    factor: float = Field(ge=0.25, le=20)


class ColorSim(BaseModel):
    color: Optional[str] = None


# --------------------------------------------------------------------- rutas
@app.get("/")
async def index():
    return FileResponse(ESTATICOS / "index.html")


@app.get("/api/estado")
async def estado():
    return centro.mensaje(completo=True)


@app.post("/api/inicio")
async def inicio(meta: Meta):
    lab = centro.laberinto
    if centro.config["modo"] != "robot":
        raise HTTPException(409, "Con el brazo conectado, la señal de inicio la envía el brazo: "
                                 "TOLVA, SOLTAR y confirma el color con S.")
    if lab.hito in ("mision", "meta", "regresando") and not meta.forzar:
        raise HTTPException(409, "El robot está en plena misión. Espera a que vuelva a (0,0).")
    if centro.conexion().get("estado") != "conectado":
        raise HTTPException(503, "El robot no está conectado. Revisa la conexión.")
    if (meta.x, meta.y) == (lab.x, lab.y):
        raise HTTPException(422, f"El robot ya está en ({meta.x},{meta.y}). Elige otra casilla.")
    lab.meta_pendiente = (meta.x, meta.y)
    centro.enviar(orden_inicio(meta.x, meta.y))
    return {"enviado": f"{meta.x},{meta.y}"}


@app.post("/api/linea")
async def linea(l: Linea):
    texto = l.texto.strip()
    if centro.config["modo"] == "robot" and len(texto) == 3 and texto[1] == ",":
        centro.laberinto.meta_pendiente = (int(texto[0]), int(texto[2])) if texto[0].isdigit() and texto[2].isdigit() else None
    ok = centro.enviar(texto + "\n")
    if not ok:
        raise HTTPException(503, "No hay conexión con el brazo ni con el robot.")
    return {"enviado": texto}


@app.post("/api/vista/reiniciar")
async def reiniciar_vista():
    centro.laberinto.reiniciar()
    centro._apuntar("sis", "Vista reiniciada")
    centro._difundir(novedades=["reinicio"])
    return {"ok": True}


@app.get("/api/puertos")
async def puertos():
    return {"puertos": listar_puertos()}


@app.post("/api/conexion")
async def conexion(c: Conexion):
    try:
        centro.conectar(c.modo, puerto=c.puerto, baudios=c.baudios, semilla=c.semilla)
    except ValueError as e:
        raise HTTPException(422, str(e))
    return centro.conexion()


@app.get("/api/sim/laberinto")
async def sim_laberinto():
    t = centro.transporte
    if not isinstance(t, TransporteSimulado):
        raise HTTPException(404, "Solo disponible con el robot simulado")
    return {"paredes": t.robot.real, "semilla": t.robot.semilla}


@app.post("/api/sim/nuevo")
async def sim_nuevo(n: NuevoSim):
    centro.conectar("simulador", semilla=n.semilla, atajos=n.atajos, calibrar=False)
    return centro.conexion()


@app.post("/api/sim/color")
async def sim_color(c: ColorSim):
    t = centro.transporte
    if not isinstance(t, TransporteSimulado):
        raise HTTPException(404, "Solo disponible con el simulador")
    color = c.color.upper() if c.color else None
    if color not in (None, "ROJO", "NEGRO", "BLANCO", "NINGUNO"):
        raise HTTPException(422, "Color no válido")
    t.robot.color_siguiente = color
    centro._difundir(novedades=["conexion"])
    return {"color": color}


@app.post("/api/sim/velocidad")
async def sim_velocidad(v: Velocidad):
    t = centro.transporte
    if not isinstance(t, TransporteSimulado):
        raise HTTPException(404, "Solo disponible con el robot simulado")
    t.robot.velocidad = v.factor
    centro.config["velocidad"] = v.factor
    centro._difundir(novedades=["conexion"])
    return {"factor": v.factor}


@app.websocket("/ws")
async def ws(websocket: WebSocket):
    await websocket.accept()
    centro.clientes.add(websocket)
    await websocket.send_json(centro.mensaje(novedades=["inicial"], completo=True))
    try:
        while True:
            await websocket.receive_text()   # mantenemos viva la conexión
    except WebSocketDisconnect:
        pass
    finally:
        centro.clientes.discard(websocket)


app.mount("/static", StaticFiles(directory=ESTATICOS), name="static")


# ----------------------------------------------------------------------- CLI
def main() -> None:
    p = argparse.ArgumentParser(description="Visor en tiempo real del robot de laberinto 5x5")
    p.add_argument("--brazo", metavar="PUERTO", help="Puerto USB del brazo Braccio (COM5, /dev/ttyACM0...)")
    p.add_argument("--robot", metavar="PUERTO", help="Puerto Bluetooth del robot si va directo al PC")
    p.add_argument("--baudios", type=int, default=9600)
    p.add_argument("--semilla", type=int, help="Laberinto concreto del simulador")
    p.add_argument("--atajos", type=int, default=0, help="Paredes extra abiertas en el simulador (bucles)")
    p.add_argument("--velocidad", type=float, default=1.0, help="Velocidad del simulador (1 = real)")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--http", type=int, default=8000, help="Puerto web (por defecto 8000)")
    p.add_argument("--no-abrir", action="store_true", help="No abrir el navegador")
    a = p.parse_args()

    if a.brazo:
        app.state.inicial = {"modo": "brazo", "puerto": a.brazo, "baudios": a.baudios}
        modo = f"brazo por USB en {a.brazo}"
    elif a.robot:
        app.state.inicial = {"modo": "robot", "puerto": a.robot, "baudios": a.baudios}
        modo = f"robot directo en {a.robot}"
    else:
        modo = "simulador (brazo + robot)"
        centro.config.update(velocidad=a.velocidad, atajos=a.atajos)
        app.state.inicial = {"modo": "simulador", "semilla": a.semilla}

    url = f"http://localhost:{a.http}"
    print(f"\n  Visor del robot en {url}")
    print("  Modo:", modo)
    print("  Ctrl+C para salir\n")
    if not a.no_abrir and not os.environ.get("VISOR_NO_ABRIR"):
        threading.Timer(1.2, lambda: webbrowser.open(url)).start()

    import uvicorn
    uvicorn.run(app, host=a.host, port=a.http, log_level="warning")


if __name__ == "__main__":
    main()
