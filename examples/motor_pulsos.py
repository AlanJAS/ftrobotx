# Motor con encoder en M1 y su contador en C1.
# Da VUELTAS vueltas hacia un lado y vuelve. El TX detiene el motor solo.
#
#   python motor_pulsos.py [puerto]

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from FishFaTXPy import FishFace  # noqa: E402

PULSOS_POR_VUELTA = 72      # ajusta este valor a tu motor
VUELTAS = 3

ft = FishFace()
ft.OpenController(sys.argv[1] if len(sys.argv) > 1 else None)
try:
    pulsos = PULSOS_POR_VUELTA * VUELTAS
    ft.StartMotor(0, 1, ft.Links, 512, pulsos)
    if ft.WaitForMotor(0, 1) == 0:
        print("Ida terminada, contador C1 =", ft.GetCounter(0, 1))
        ft.StartMotor(0, 1, ft.Rechts, 300, pulsos)
        ft.WaitForMotor(0, 1)
        print("Vuelta terminada, contador C1 =", ft.GetCounter(0, 1))
    else:
        print("Interrumpido con ESC")
finally:
    ft.CloseController()
