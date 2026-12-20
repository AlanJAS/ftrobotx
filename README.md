# ftrobotx — ROBO TX Controller en Python puro

*Proyecto no oficial: no está relacionado con fischertechnik GmbH.*

Controla el **fischertechnik ROBO TX Controller** (firmware 1.30) directamente desde Python, sin `umFish50.dll`, `tx.dll` ni `ftMscLib.dll`.

Incluye `FishFaTXPy.py`, una clase `FishFace` con los mismos métodos que `FishFaTX.py`. Pasar un programa existente suele ser cambiar una línea.

| | Antes (`FishFaTX.py` + DLL) | Ahora (`ftrobotx`) |
|---|---|---|
| Sistema | Solo Windows | Windows, Linux, macOS |
| Python | 32 bits | 32 o 64 bits, 3.8 o posterior |
| Dependencias | `umFish50.dll` + `ftMscLib.dll` | `pyserial` |
| Firmware del TX | 1.18 (umFish50) | 1.30 |

## Instalación

```
python -m pip install ftrobotx
```

Instala también `pyserial`, la única dependencia. Para instalar desde el código fuente, en la carpeta del proyecto: `python -m pip install .`

## Requisitos

- Python 3.8 o posterior.
- **Windows:** el controlador USB del TX (`ROBO_TX_Controller.inf`, incluido en los paquetes de fischertechnik). Solo asocia el TX con el controlador serie que ya trae Windows; el TX aparece como un puerto COM.
- **Linux y macOS:** no hace falta instalar nada. El TX aparece como `/dev/ttyACM0` o `/dev/cu.usbmodem…`. En Linux, tu usuario tiene que pertenecer al grupo `dialout`.

## Primera prueba con el TX

1. Conecta el TX por USB y enciéndelo.
2. Ejecuta:

   ```
   ftrobotx
   ```

   Debería mostrar el nombre del TX, el firmware (`V 1.30`) y las extensiones conectadas. Si no encuentra el TX, indica el puerto: `ftrobotx COM5`. (Si el comando no se encuentra, usa `python -m ftrobotx`.)
3. Para ver las entradas y los contadores en vivo durante 10 segundos:

   ```
   ftrobotx --watch 10
   ```

   Pulsa un pulsador conectado a I1..I8 y el valor debería pasar a 1.
4. Si algo falla, guarda el registro de la conversación con el TX y envíalo:

   ```
   ftrobotx --trace > registro.txt 2>&1
   ```

Después prueba los ejemplos de la carpeta `examples` (sin nada conectado a los motores la primera vez).

## Pasar un programa de FishFaTX.py

Cambia

```python
from FishFaTX import *
```

por

```python
from FishFaTXPy import *
```

Con el paquete instalado no hace falta copiar nada. Sin instalarlo, copia `FishFaTXPy.py` y la carpeta `ftrobotx` junto a tu programa. `OpenController` acepta lo mismo que antes y más:

```python
ft = FishFace()
ft.OpenController(5)                       # COM5 (Windows)
ft.OpenController("/dev/ttyACM0")          # Linux
ft.OpenController()                        # buscar el TX por USB
ft.OpenController("tcp://localhost:6543")  # simulador
```

### Qué cambia respecto a FishFaTX.py

| Tema | FishFaTX.py + umFish50 | FishFaTXPy |
|---|---|---|
| Error al conectar | No se detectaba (comparación con signo) y el `raise` era de Python 2 | Lanza `FishFaceException` |
| `SetLamp(…, Ein)` | Daba 1/512 de potencia (lámpara casi apagada) | Potencia completa; parámetro opcional `Level` (0..512) |
| Usar una entrada de dos formas (p. ej. `GetInput` y luego `GetVoltage` en I1) | El segundo valor salía mal | Se reconfigura y espera a que el TX confirme |
| `StartMotor` con distancia | El PC contaba los pulsos cada 5 ms (podía pasarse) | El TX detiene el motor justo en la cuenta; el PC vigila por si acaso |
| Python de 64 bits, Linux, macOS | No | Sí |
| `WaitForMotors` | No devolvía nada | Devuelve 0, o -1 si se pulsó ESC |

### Métodos de FishFace

Los números de controlador van de 0 (maestro) a 8 (extensiones). Entradas, salidas, motores y contadores se numeran desde 1, como antes.

| Método | Qué hace |
|---|---|
| `OpenController(ComNr=None)` / `CloseController()` | Conectar y desconectar (al cerrar se detienen motores y salidas) |
| `SetMotor(ctr, M, Dir, Speed=512)` | Motor M1..M4; `Dir` 1 o 2 (0 = parar), `Speed` 0..512 |
| `StartMotor(ctr, M, Dir, Speed, Pulsos)` | Motor que se detiene tras `Pulsos` en C(M) (máx. 32767) |
| `StartRobMotor(…)` | Igual; con `Dir` 1 también se detiene al cerrarse el final de carrera I(M) |
| `StartMotorSync(ctr, M, Dir, M2, Dir2, Speed, Pulsos)` | Dos motores sincronizados por el TX (de `tx.dll`) |
| `IsMotorReady` / `AreMotorsReady` / `WaitForMotor` / `WaitForMotors` | Saber o esperar cuándo terminan |
| `SetLamp(ctr, O, Ein/Aus, Level=512)` | Salida O1..O8 independiente |
| `GetInput(ctr, n)` | I1..I8 como pulsador (0/1); n = 9..12 son las entradas de contador C1..C4 |
| `GetAnalog` / `GetVoltage` / `GetDistance` / `GetTrack` | Resistencia (Ω), tensión (mV), ultrasonido (cm), sensor de pista (1 = oscuro) |
| `GetCounter` / `ClearCounter` | Leer y poner a cero C1..C4 |
| `I2cRead(dir, reg)` / `I2cWrite(dir, dato, reg)` | Dispositivos I²C en EXT2 (de `tx.dll`) |
| `GetInfo()` / `GetExtensions()` | Nombre, firmware, extensiones conectadas |
| `Pause`, `Finish`, `WaitForInput`, `WaitForHigh`, `WaitForLow` | Como en FishFaTX.py |
| `StopAll()` | Detiene todo |

Constantes: `Ein`, `Aus`, `Links` (= 1), `Rechts` (= 2) y, como nombres neutros, `CW` (= 1) y `CCW` (= 2).

**ESC** detiene todos los motores en Windows, igual que `umFish50`. En Linux y macOS no hay detección global de teclas: usa `ftrobotx.request_escape()` o Ctrl+C. Al salir del programa, aunque sea por un error, los motores se detienen.

## Uso directo de TXController

Para quien prefiera una interfaz más directa (índices desde 0):

```python
from ftrobotx import TXController, UNI_SWITCH, UNI_VOLTAGE

with TXController() as tx:
    print(tx.info.device_name, tx.info.firmware_str)
    tx.start_motor(0, 0, 1, 512, 144)       # controlador 0, M1, sentido 1, 144 pulsos
    while not tx.motor_ready(0, 0):
        pass
    print(tx.read_uni(0, 2, UNI_VOLTAGE))   # tensión en I3
```

## Simulador

Sirve para probar programas sin el TX:

```
ftrobotx-sim --port 6543 --extensions 1
```

y en otra consola:

```
python examples/motor_pulsos.py tcp://localhost:6543
```

Desde Python, `ftrobotx.simulator.SimulatedTX` permite cerrar pulsadores (`set_switch`), fijar tensiones o distancias, provocar pérdidas de mensajes o reinicios del TX.

## Pruebas

En la carpeta del proyecto:

```
python -m pip install -e ".[test]"
python -m pytest
```

## De dónde sale el protocolo

- **`ROBO_TX_FW.h`** (paquete "C-Compiler RoboTXC" de fischertechnik): estructuras de datos del firmware 1.30. Su encabezado permite usarlo y modificarlo sin obligaciones de licencia.
- **Proyectos fx1-arduino-parser y ROBO-Pro-for-ftDuino** (Creative Commons Compartir Igual 3.0): se consultaron como referencia, sin copiar su código.

## Limitaciones conocidas

- Solo el protocolo del **firmware 1.30**. `ftrobotx` avisa si el TX tiene otro.
- **Bluetooth:** el TX aparece como un puerto COM y debería funcionar igual, pero no está probado.
- **Extensiones:** están implementadas como en `ftMscLib`, pero no se probaron con equipos reales.
- **Sentido de giro:** el sentido 1 activa la salida M+ y el 2 la M−, igual que `umFish50`. `ftMscLib` llama "CW" (horario) al 1, mientras que `FishFaTX.py` lo llama `Links`. El giro real depende de cómo esté conectado el motor.
- `GetInput(ctr, 9..12)` pone el contador en modo invertido (pulsado = 1), como hacía `umFish50`.
- **No implementado:** mensajes en la pantalla del TX, mensajes Bluetooth entre TX, subir o arrancar programas, actualizar el firmware y leer el número de serie.

## Licencia

MIT (ver `LICENSE`).
