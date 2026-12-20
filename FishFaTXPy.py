# ------------------------------------------------------------------------------
#
# FishFaTXPy.py  -  reemplazo en Python puro de FishFaTX.py (Ulrich Müller, 2010)
#
# Misma clase FishFace y mismos métodos, pero sin umFish50.dll ni ftMscLib.dll:
# habla directamente con el ROBO TX Controller (firmware 1.30) por el puerto
# serie USB o Bluetooth. Funciona en Windows, Linux y macOS, con Python 3.8+
# de 32 o 64 bits. Se instala con:  python -m pip install ftrobotx
#
# Para pasar un programa existente basta con cambiar
#       from FishFaTX import *
# por
#       from FishFaTXPy import *
#
# ------------------------------------------------------------------------------

import time

from ftrobotx import __version__
from ftrobotx import protocol as P
from ftrobotx.controller import TXController, TXError, escape_pressed

__all__ = ["FishFace", "FishFaceException"]


class FishFaceException(IOError):
    'Allgemeiner FishFace Fehler / error general de FishFace'


class FishFace(object):

    iOpen = -1                 # -1 = sin conexión, 0 = conectado
    PollInterval = 12          # ms entre consultas en las esperas

    # ---- constantes simbólicas (las de FishFaTX.py) ----------------------
    Fehler = 0xE0000001        # se conserva por compatibilidad; los errores lanzan excepción
    Ein = 1
    Aus = 0
    Links = 1                  # sentido 1: salida M+ (ftMscLib lo llama CW)
    Rechts = 2                 # sentido 2: salida M- (ftMscLib lo llama CCW)

    # ---- nombres neutros adicionales -------------------------------------
    CW = 1
    CCW = 2
    Stop = 0

    ESCAPE = 27

    def __init__(self, verbose=True, esc_stop=True):
        self.iOpen = -1
        self.verbose = verbose
        self.esc_stop = esc_stop
        self._tx = None

    # --- conexión ----------------------------------------------------------

    def OpenController(self, ComNr=None, timeout=5.0):
        """Conecta con el TX.

        ComNr: número de COM (Windows), nombre del puerto ('COM5', '/dev/ttyACM0'),
        'tcp://localhost:6543' para el simulador, o None para buscarlo por USB.
        """
        if self._tx is not None:
            self.CloseController()
        tx = TXController(ComNr, esc_stop=self.esc_stop)
        try:
            tx.open(timeout=timeout)
        except Exception as e:
            self.iOpen = -1
            raise FishFaceException('ControllerProblem.Open: %s' % e)
        self._tx = tx
        self.iOpen = 0
        if self.verbose:
            info = tx.info
            port = tx._transport.name if tx._transport is not None else ComNr
            print("OpenController : %s  (%s, firmware %s)"
                  % (port, info.device_name if info else "?", info.firmware_str if info else "?"))
        return 0

    def CloseController(self):
        "Cerrar la conexión (detiene motores y salidas)"
        if self._tx is not None:
            self._tx.close()
            self._tx = None
        self.iOpen = -1

    def __enter__(self):
        if self._tx is None:
            self.OpenController()
        return self

    def __exit__(self, *exc):
        self.CloseController()

    def _c(self):
        if self._tx is None:
            raise FishFaceException('ControllerProblem.NotOpen: llama primero a OpenController')
        return self._tx

    def _call(self, fn, *args):
        try:
            return fn(*args)
        except TXError as e:
            raise FishFaceException(str(e))

    # --- contadores --------------------------------------------------------

    def ClearCounter(self, ctrID, InputNr):
        "Poner a cero el contador C(InputNr)"
        _check_range('contador', InputNr, 4)
        self._call(self._c().reset_counter, ctrID, InputNr - 1)

    def GetCounter(self, ctrID, InputNr):
        "Leer el contador C(InputNr)"
        _check_range('contador', InputNr, 4)
        return self._call(self._c().read_counter, ctrID, InputNr - 1)

    # --- entradas ----------------------------------------------------------

    def GetInput(self, ctrID, InputNr):
        "Estado 0/1 de I1..I8 (pulsador) o, con 9..12, de las entradas de contador C1..C4"
        _check_range('entrada', InputNr, 12)
        c = self._c()
        if InputNr <= 8:
            v = self._call(c.read_uni, ctrID, InputNr - 1, P.UNI_SWITCH)
            return 1 if v else 0
        # como umFish50: la entrada de contador se configura invertida (pulsado = 1)
        return self._call(c.read_counter_level, ctrID, InputNr - 9, True)

    def GetAnalog(self, ctrID, AnalogNr):
        "Resistencia en I(AnalogNr), 0..5000 Ohm (5000 = fuera de rango)"
        _check_range('entrada', AnalogNr, 8)
        return self._call(self._c().read_uni, ctrID, AnalogNr - 1, P.UNI_RESISTANCE)

    def GetVoltage(self, ctrID, VoltNr):
        "Tensión en I(VoltNr), 0..10000 mV"
        _check_range('entrada', VoltNr, 8)
        return self._call(self._c().read_uni, ctrID, VoltNr - 1, P.UNI_VOLTAGE)

    def GetDistance(self, ctrID, InputNr):
        "Distancia del sensor de ultrasonido en I(InputNr), en cm (4096 = sin sensor)"
        _check_range('entrada', InputNr, 8)
        return self._call(self._c().read_uni, ctrID, InputNr - 1, P.UNI_ULTRASONIC)

    def GetTrack(self, ctrID, InputNr):
        "Sensor de pista en I(InputNr): 1 = oscuro (pista negra), 0 = claro (como umFish50)"
        _check_range('entrada', InputNr, 8)
        v = self._call(self._c().read_uni, ctrID, InputNr - 1, P.UNI_VOLTAGE_DIGITAL)
        return 1 if v <= 0 else 0

    # --- salidas -----------------------------------------------------------

    def SetLamp(self, ctrID, LampNr, OnOff, Level=512):
        """Salida O(LampNr).

        OnOff = Ein/Aus (1/0) enciende con potencia Level (512 = máxima).
        Un valor mayor que 1 se toma directamente como potencia 0..512, como en tx.dll.
        """
        _check_range('salida', LampNr, 8)
        duty = (Level if OnOff else 0) if OnOff in (0, 1, True, False) else OnOff
        self._call(self._c().set_pwm, ctrID, LampNr - 1, duty)

    def SetMotor(self, ctrID, MotorNr, Direction, Speed=512):
        "Motor M(MotorNr): Direction 1 o 2 (0 = parar), Speed 0..512"
        _check_range('motor', MotorNr, 4)
        self._call(self._c().set_motor_dir, ctrID, MotorNr - 1, Direction, Speed)

    def StartMotor(self, ctrID, MotorNr, Direction, Speed, ICount):
        "Arranca M(MotorNr) y lo detiene tras ICount pulsos en C(MotorNr)"
        _check_range('motor', MotorNr, 4)
        self._call(self._c().start_motor, ctrID, MotorNr - 1, Direction, Speed, ICount, False)

    def StartRobMotor(self, ctrID, MotorNr, Direction, Speed, ICount):
        """Como StartMotor; con Direction 1 además se detiene al cerrarse el final de
        carrera I(MotorNr)"""
        _check_range('motor', MotorNr, 4)
        self._call(self._c().start_motor, ctrID, MotorNr - 1, Direction, Speed, ICount, True)

    def StartMotorSync(self, ctrID, MotorNr, Direction, SlaveNr, SlaveDirection, Speed, ICount):
        "Dos motores sincronizados por el TX durante ICount pulsos (como txStartMotorSync de tx.dll)"
        _check_range('motor', MotorNr, 4)
        _check_range('motor', SlaveNr, 4)
        self._call(self._c().start_motor_sync, ctrID, MotorNr - 1, Direction, SlaveNr - 1,
                   SlaveDirection, Speed, ICount)

    def IsMotorReady(self, ctrID, MotorNr):
        "-1 mientras el motor sigue con su orden, 0 cuando terminó"
        _check_range('motor', MotorNr, 4)
        return 0 if self._call(self._c().motor_ready, ctrID, MotorNr - 1) else -1

    def AreMotorsReady(self, ctrID, MotorNrs):
        "True si todos los motores de la lista terminaron"
        return all(self.IsMotorReady(ctrID, m) == 0 for m in MotorNrs)

    def StopAll(self):
        "Detener todos los motores y salidas de todos los controladores"
        self._call(self._c().stop_all)

    # --- I2C (conector EXT2) ----------------------------------------------

    I2C_DEFAULT = P.I2C_ADDR_8 | P.I2C_DATA_8 | P.I2C_ERR_RETRY10

    def I2cRead(self, DevAddr, Offset=0, Flags=I2C_DEFAULT):
        "Lee 8 o 16 bits del dispositivo I2C DevAddr (7 bits), registro Offset"
        return self._call(self._c().i2c, False, DevAddr, Offset, 0, Flags)

    def I2cWrite(self, DevAddr, Data, Offset=0, Flags=I2C_DEFAULT):
        "Escribe 8 o 16 bits en el dispositivo I2C DevAddr, registro Offset"
        return self._call(self._c().i2c, True, DevAddr, Offset, Data, Flags)

    # --- información -------------------------------------------------------

    def GetInfo(self, ctrID=0):
        "Nombre, firmware y hardware del controlador"
        c = self._c()
        info = c.info if ctrID == 0 else c.ext_info(ctrID)
        if info is None:
            raise FishFaceException('no hay información del controlador %d' % ctrID)
        return {"name": info.device_name, "firmware": info.firmware_str,
                "hardware": info.hardware_str, "bluetooth": info.bt_addr,
                "ta_version": info.ta_version_str}

    def GetExtensions(self):
        "Lista de extensiones conectadas (1..8)"
        return [i + 1 for i, on in enumerate(self._c().ext_online) if on]

    def Version(self):
        "Versión de la biblioteca"
        return __version__

    # --- esperas -----------------------------------------------------------

    def Finish(self, ctrID=0, InputNr=0):
        "Detectar deseo de terminar (ESC o entrada InputNr cerrada)"
        if escape_pressed():
            return 1
        if InputNr > 0 and self.GetInput(ctrID, InputNr):
            return 1
        return 0

    def Pause(self, mSek):
        "Detener el programa mSek milisegundos (se interrumpe con ESC)"
        end = time.monotonic() + mSek / 1000.0
        while time.monotonic() < end:
            if escape_pressed():
                return
            time.sleep(min(self.PollInterval / 1000.0, max(0.0, end - time.monotonic())))

    def WaitForInput(self, ctrID, InputNr, OnOff=1):
        "Esperar a que la entrada InputNr valga OnOff"
        while not (self.GetInput(ctrID, InputNr) == OnOff):
            time.sleep(self.PollInterval / 1000.0)
            if escape_pressed():
                return

    def WaitForHigh(self, ctrID, InputNr):
        "Esperar un paso 0 -> 1 en InputNr"
        self.WaitForInput(ctrID, InputNr, 0)
        self.WaitForInput(ctrID, InputNr, 1)

    def WaitForLow(self, ctrID, InputNr):
        "Esperar un paso 1 -> 0 en InputNr"
        self.WaitForInput(ctrID, InputNr, 1)
        self.WaitForInput(ctrID, InputNr, 0)

    def WaitForMotor(self, ctrID, MotorNr):
        "Esperar a que el motor termine su orden. Devuelve 0, o -1 si se pulsó ESC"
        while self.IsMotorReady(ctrID, MotorNr) < 0:
            if escape_pressed():
                return -1
            time.sleep(self.PollInterval / 1000.0)
        return 0

    def WaitForMotors(self, ctrID, MotorNrs):
        "Esperar a que terminen todos los motores. Devuelve 0, o -1 si se pulsó ESC"
        while not self.AreMotorsReady(ctrID, MotorNrs):
            if escape_pressed():
                return -1
            time.sleep(self.PollInterval / 1000.0)
        return 0


def _check_range(what, n, top):
    if not isinstance(n, int) or not 1 <= n <= top:
        raise FishFaceException('%s fuera de rango: %r (válido 1..%d)' % (what, n, top))
