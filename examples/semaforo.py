# Semáforo con tres lámparas en las salidas de motor:
#   M1 = rojo, M2 = amarillo, M3 = verde
# Termina tras 3 ciclos, al pulsar ESC (Windows) o al cerrar el pulsador I1.
#
#   python semaforo.py            (busca el TX por USB)
#   python semaforo.py COM5
#   python semaforo.py tcp://localhost:6543     (simulador)

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from FishFaTXPy import FishFace  # noqa: E402

ROJO, AMARILLO, VERDE = 1, 2, 3

ft = FishFace()
ft.OpenController(sys.argv[1] if len(sys.argv) > 1 else None)
try:
    for ciclo in range(3):
        ft.SetMotor(0, ROJO, ft.Links)
        ft.Pause(2000)
        ft.SetMotor(0, AMARILLO, ft.Links)
        ft.Pause(800)
        ft.SetMotor(0, ROJO, ft.Aus)
        ft.SetMotor(0, AMARILLO, ft.Aus)
        ft.SetMotor(0, VERDE, ft.Links)
        ft.Pause(2000)
        ft.SetMotor(0, VERDE, ft.Aus)
        ft.SetMotor(0, AMARILLO, ft.Links)
        ft.Pause(800)
        ft.SetMotor(0, AMARILLO, ft.Aus)
        if ft.Finish(0, 1):
            break
finally:
    ft.CloseController()
