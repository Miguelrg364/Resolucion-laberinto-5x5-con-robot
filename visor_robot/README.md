# Visor del laberinto 5×5

App local que enseña en tiempo real dónde está el robot, qué casillas ha explorado y descubierto y, al llegar a la meta, el camino directo de vuelta a (0,0).

```
PC (visor, localhost:8000)  ←USB→  Brazo Braccio  ←Bluetooth→  Robot (ATtiny816)
```

## Arrancar

```bash
pip install -r requirements.txt
python app.py                  # brazo y robot simulados, sin hardware
python app.py --brazo COM5     # montaje real: el brazo conectado por USB
python app.py --robot COM7     # robot emparejado directamente con el PC por Bluetooth
```

En Windows también puedes hacer doble clic en `iniciar.bat`. Se abre `http://localhost:8000`; desde la barra superior se puede cambiar entre simulador, brazo y robot sin reiniciar.

Opciones útiles: `--velocidad 3` (simulador más rápido), `--semilla 12` (laberinto concreto), `--atajos 3` (laberinto con bucles), `--http 8080` (otro puerto web).

## Probar la señal de inicio

1. Arranca con `python app.py`. El brazo simulado pide calibrar el sensor como el real: pulsa **Pulsar Enter** tres veces.
2. En **Señal de inicio** pulsa **TOLVA** y después **SOLTAR**. El brazo lee un color (puedes fijarlo en la barra del simulador).
3. Pulsa **Enviar meta al robot** (equivale a responder `S`). El brazo manda `x,y` al robot y el visor pasa a «Buscando la meta».

Con el brazo real, el flujo es el mismo: la app hace de Monitor Serie (cierra el del IDE de Arduino, que bloquea el puerto).

## Lo que hay que cargar en las placas

| Placa | Archivo | Cambio |
|---|---|---|
| Robot | `firmware/laberinto_telemetria/laberinto_telemetria.ino` | Envía `x,y,mapa` al llegar a cada casilla y al escanearla, `FIN` en la meta y `CASA` al volver. Es el formato que ya entiende el brazo. |
| Brazo | `firmware/brazo_maestro_eco/brazo_maestro_eco.ino` | 3 líneas: eco `BT>` de lo que llega del robot, eco `BT<` de la señal de inicio y el mensaje `CASA`. **Opcional**: sin él, el visor lee el tablero de texto que ya imprime el brazo. |

## Estructura

| Archivo | Qué hace |
|---|---|
| `app.py` | Servidor FastAPI: API REST + WebSocket `/ws` |
| `laberinto.py` | API de alto nivel: estado del mapa, exploradas/descubiertas y camino de vuelta (misma lógica que el flood fill del robot) |
| `protocolo.py` | Traduce las líneas del brazo y del robot a eventos |
| `transportes.py` | Puerto serie (brazo o robot) y simulador, intercambiables |
| `simulador.py` | Réplica de `laberinto.ino` y del brazo para probar sin hardware |
| `static/index.html` | Interfaz |

## Problemas típicos

| Síntoma | Solución |
|---|---|
| «COMx está ocupado» | Cierra el Monitor Serie de Arduino o cualquier otro programa que use el puerto. |
| No aparece el puerto | Conecta el cable o empareja el HC-05 y pulsa ↻ junto al selector. |
| El brazo vuelve a pedir calibración al conectar | El visor abre el puerto sin reiniciar la placa, pero algunos adaptadores lo reinician igualmente. Calibra desde el aviso de la interfaz. |
| El robot no se mueve en el visor | Comprueba que el robot lleva `laberinto_telemetria.ino`; en el Monitor serie del visor deben llegar líneas `x,y,m`. |
