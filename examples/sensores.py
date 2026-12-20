# Lee varios sensores cada medio segundo durante 5 segundos:
#   I1 pulsador, I2 resistencia (NTC o fotorresistencia), I3 tensión,
#   I4 sensor de ultrasonido, I5 sensor de pista
#
#   python sensores.py [puerto]

import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from FishFaTXPy import FishFace  # noqa: E402

ft = FishFace()
ft.OpenController(sys.argv[1] if len(sys.argv) > 1 else None)
try:
    fin = time.monotonic() + 5
    while time.monotonic() < fin and not ft.Finish():
        print("I1=%d  I2=%4d Ohm  I3=%5d mV  I4=%4d cm  I5=%s"
              % (ft.GetInput(0, 1), ft.GetAnalog(0, 2), ft.GetVoltage(0, 3),
                 ft.GetDistance(0, 4), "pista" if ft.GetTrack(0, 5) else "claro"))
        ft.Pause(500)
finally:
    ft.CloseController()
