"""
Protocolo serie "Fish.X1" del fischertechnik ROBO TX Controller (firmware 1.30).

Este módulo solo arma y lee mensajes; no abre puertos ni mantiene estado.

Formato de cada mensaje (todos los campos en little-endian salvo donde se indica):

    0   0x02                STX
    1   0x55
    2   longitud (2 bytes, BIG-endian) = 20 + longitud de los datos
    4   origen   (4 bytes)  el PC envía 2
    8   destino  (4 bytes)  el PC envía 1
    12  ticket   (2 bytes)  número de petición; 0 en peticiones I2C
    14  sesión   (2 bytes)  la asigna el TX al conectar
    16  comando  (4 bytes)  las respuestas usan comando + 100
    20  bloques  (2 bytes + 2 bytes a cero) cantidad de bloques de datos
    24  datos
    ..  suma de control (2 bytes, BIG-endian): complemento a dos de la suma
        de los bytes desde la longitud hasta el final de los datos
    ..  0x03                ETX

Las estructuras de datos son la versión compacta (la que viaja por el cable)
de las del archivo ROBO_TX_FW.h de fischertechnik.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import Iterator, List, Sequence

# --------------------------------------------------------------------------
# Constantes generales
# --------------------------------------------------------------------------

STX = 0x02
MAGIC = 0x55
ETX = 0x03

HEADER_LEN = 20          # bytes entre el campo de longitud y los datos
MAX_FRAME_DATA = 1024    # el mensaje más largo (info de 9 controladores) ocupa 612

ADDR_PC = 2              # "origen" que usa ftMscLib
ADDR_TX = 1              # "destino" que usa ftMscLib

CMD_CONNECT = 1
CMD_IO = 2
CMD_CONFIG = 5
CMD_INFO = 6
CMD_STATE = 7
CMD_I2C_READ = 19
CMD_I2C_WRITE = 20
REPLY_OFFSET = 100

BAUDRATE = 38400

N_CNT = 4                # contadores rápidos C1..C4
N_PWM = 8                # salidas O1..O8
N_MOTOR = 4              # motores M1..M4
N_UNI = 8                # entradas universales I1..I8
N_TA = 9                 # maestro + 8 extensiones
N_EXT = 8

DUTY_MAX = 512

# Modos de las entradas universales (byte compacto: modo | 0x80 si es digital)
MODE_U = 0               # tensión 0..10 V (mV)
MODE_R = 1               # resistencia 0..5 kOhm (Ohm)
MODE_ULTRASONIC = 3      # sensor de ultrasonido (cm)
DIGITAL = 0x80

UNI_VOLTAGE = MODE_U                     # 0x00
UNI_RESISTANCE = MODE_R                  # 0x01
UNI_ULTRASONIC = MODE_ULTRASONIC         # 0x03
UNI_VOLTAGE_DIGITAL = MODE_U | DIGITAL   # 0x80 (sensor de pista)
UNI_SWITCH = MODE_R | DIGITAL            # 0x81 (pulsador, fototransistor...)

# Rangos y valores fuera de rango que devuelve el firmware
R_MIN = 10               # Ohm
R_OVR = 5000             # Ohm
U_OVR = 10000            # mV
ULTRASONIC_OVR = 1024    # cm
NO_ULTRASONIC = 4096     # sensor no presente

# Identificadores USB del ROBO TX (archivo ROBO_TX_Controller.inf)
USB_IDS = ((0x146A, 0x1000), (0x221D, 0x1000))

# Opciones I2C (manual de ftMscLib, sección 7)
I2C_ADDR_NONE = 0x00
I2C_ADDR_8 = 0x01
I2C_ADDR_16_MSB = 0x02
I2C_ADDR_16_LSB = 0x03
I2C_DATA_8 = 0x04
I2C_DATA_16_MSB = 0x08
I2C_DATA_16_LSB = 0x0C
I2C_KEEP_OPEN = 0x10
I2C_ERR_ABORT = 0x00
I2C_ERR_RETRY10 = 0x20
I2C_ERR_RETRY_FOREVER = 0x40
I2C_FAST = 0x80

I2C_SUCCESS = 0
I2C_READ_ERROR = 1
I2C_WRITE_ERROR = 2


def checksum(data: bytes) -> int:
    """Complemento a dos (16 bits) de la suma de los bytes."""
    return (-sum(data)) & 0xFFFF


# --------------------------------------------------------------------------
# Mensajes
# --------------------------------------------------------------------------

@dataclass
class Frame:
    cmd: int
    tid: int = 0
    sid: int = 0
    items: int = 0
    payload: bytes = b""
    src: int = ADDR_PC
    dst: int = ADDR_TX

    def encode(self) -> bytes:
        body = struct.pack("<IIHHIHH", self.src, self.dst, self.tid & 0xFFFF,
                           self.sid & 0xFFFF, self.cmd, self.items & 0xFFFF, 0)
        body += self.payload
        length = struct.pack(">H", len(body))
        cs = checksum(length + body)
        return bytes((STX, MAGIC)) + length + body + struct.pack(">H", cs) + bytes((ETX,))

    def blocks(self, size: int) -> List[bytes]:
        """Divide los datos en `items` bloques de `size` bytes (los incompletos se descartan)."""
        out = []
        for k in range(self.items):
            chunk = self.payload[k * size:(k + 1) * size]
            if len(chunk) == size:
                out.append(chunk)
        return out


def encode_frame(cmd: int, tid: int, sid: int, items: int = 0, payload: bytes = b"",
                 src: int = ADDR_PC, dst: int = ADDR_TX) -> bytes:
    return Frame(cmd, tid, sid, items, payload, src, dst).encode()


class FrameParser:
    """Reconstruye mensajes a partir de un flujo de bytes.

    Ignora cualquier texto o basura entre mensajes (por ejemplo el texto de la
    consola del TX) y se resincroniza si un mensaje llega corrupto.
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self.bad_frames = 0

    def reset(self) -> None:
        """Descarta lo pendiente (por ejemplo tras esperar en vano una respuesta)."""
        self._buf.clear()

    def feed(self, data: bytes) -> Iterator[Frame]:
        self._buf += data
        buf = self._buf
        while True:
            start = buf.find(bytes((STX, MAGIC)))
            if start < 0:
                # conservar un posible 0x02 al final
                if buf and buf[-1] == STX:
                    del buf[:-1]
                else:
                    buf.clear()
                return
            if start:
                del buf[:start]
            if len(buf) < 4:
                return
            length = struct.unpack_from(">H", buf, 2)[0]
            if length < HEADER_LEN or length > HEADER_LEN + MAX_FRAME_DATA:
                self.bad_frames += 1
                del buf[:1]
                continue
            total = 4 + length + 3
            if len(buf) < total:
                return
            raw = bytes(buf[:total])
            cs = struct.unpack_from(">H", raw, 4 + length)[0]
            if raw[-1] != ETX or checksum(raw[2:4 + length]) != cs:
                self.bad_frames += 1
                del buf[:1]
                continue
            del buf[:total]
            src, dst, tid, sid, cmd, items = struct.unpack_from("<IIHHIH", raw, 4)
            yield Frame(cmd=cmd, tid=tid, sid=sid, items=items,
                        payload=raw[24:4 + length], src=src, dst=dst)


# --------------------------------------------------------------------------
# Estructuras compactas
# --------------------------------------------------------------------------

OUTPUT_FMT = "<4H4B8h4H4H"      # 44 bytes
INPUT_FMT = "<8h4B4hhh4H4H"     # 48 bytes
CONFIG_FMT = "<4B8B4B32x"       # 48 bytes
I2C_REQ_FMT = "<BBHI"           # 8 bytes
TA_ID_FMT = "<I"

OUTPUT_LEN = struct.calcsize(OUTPUT_FMT)
INPUT_LEN = struct.calcsize(INPUT_FMT)
CONFIG_LEN = struct.calcsize(CONFIG_FMT)
INFO_LEN = 64
STATE_LEN = 24
assert (OUTPUT_LEN, INPUT_LEN, CONFIG_LEN) == (44, 48, 48)


@dataclass
class Output:
    """Salidas que el PC envía al TX (TA_OUTPUT)."""
    cnt_reset_cmd_id: List[int] = field(default_factory=lambda: [0] * N_CNT)
    master: List[int] = field(default_factory=lambda: [0] * N_MOTOR)
    duty: List[int] = field(default_factory=lambda: [0] * N_PWM)
    distance: List[int] = field(default_factory=lambda: [0] * N_MOTOR)
    motor_ex_cmd_id: List[int] = field(default_factory=lambda: [0] * N_MOTOR)

    def pack(self) -> bytes:
        return struct.pack(OUTPUT_FMT,
                           *[v & 0xFFFF for v in self.cnt_reset_cmd_id],
                           *[v & 0xFF for v in self.master],
                           *[max(-DUTY_MAX, min(DUTY_MAX, int(v))) for v in self.duty],
                           *[v & 0xFFFF for v in self.distance],
                           *[v & 0xFFFF for v in self.motor_ex_cmd_id])

    @classmethod
    def unpack(cls, data: bytes) -> "Output":
        v = struct.unpack(OUTPUT_FMT, data[:OUTPUT_LEN])
        return cls(list(v[0:4]), list(v[4:8]), list(v[8:16]), list(v[16:20]), list(v[20:24]))

    def copy(self) -> "Output":
        return Output(list(self.cnt_reset_cmd_id), list(self.master), list(self.duty),
                      list(self.distance), list(self.motor_ex_cmd_id))


@dataclass
class Input:
    """Entradas que el TX devuelve (versión compacta de TA_INPUT)."""
    uni: List[int] = field(default_factory=lambda: [0] * N_UNI)
    cnt_in: List[int] = field(default_factory=lambda: [0] * N_CNT)
    counter: List[int] = field(default_factory=lambda: [0] * N_CNT)
    button_left: int = 0
    button_right: int = 0
    cnt_reset_done: List[int] = field(default_factory=lambda: [0] * N_CNT)
    motor_ex_done: List[int] = field(default_factory=lambda: [0] * N_MOTOR)

    def pack(self) -> bytes:
        return struct.pack(INPUT_FMT, *[int(v) for v in self.uni],
                           *[1 if v else 0 for v in self.cnt_in],
                           *[_s16(v) for v in self.counter],
                           int(self.button_left), int(self.button_right),
                           *[v & 0xFFFF for v in self.cnt_reset_done],
                           *[v & 0xFFFF for v in self.motor_ex_done])

    @classmethod
    def unpack(cls, data: bytes) -> "Input":
        v = struct.unpack(INPUT_FMT, data[:INPUT_LEN])
        return cls(list(v[0:8]), list(v[8:12]), list(v[12:16]), v[16], v[17],
                   list(v[18:22]), list(v[22:26]))


@dataclass
class Config:
    """Configuración de un controlador (versión compacta de TA_CONFIG)."""
    motor: List[bool] = field(default_factory=lambda: [True] * N_MOTOR)
    uni: List[int] = field(default_factory=lambda: [UNI_SWITCH] * N_UNI)
    cnt: List[int] = field(default_factory=lambda: [0] * N_CNT)

    def pack(self) -> bytes:
        return struct.pack(CONFIG_FMT, *[1 if m else 0 for m in self.motor],
                           *[u & 0xFF for u in self.uni], *[c & 0xFF for c in self.cnt])

    @classmethod
    def unpack(cls, data: bytes) -> "Config":
        v = struct.unpack(CONFIG_FMT, data[:CONFIG_LEN])
        return cls([bool(x) for x in v[0:4]], list(v[4:12]), list(v[12:16]))

    def copy(self) -> "Config":
        return Config(list(self.motor), list(self.uni), list(self.cnt))


@dataclass
class Version:
    a: int = 0
    b: int = 0
    c: int = 0
    d: int = 0

    @classmethod
    def unpack(cls, data: bytes) -> "Version":
        return cls(*data[:4])

    def pack(self) -> bytes:
        return bytes((self.a, self.b, self.c, self.d))


@dataclass
class Info:
    """Información del controlador (TA_INFO, 64 bytes)."""
    device_name: str = ""
    bt_addr: str = ""
    ta_array_start_addr: int = 0
    pgm_area_start_addr: int = 0
    pgm_area_size: int = 0
    hardware: Version = field(default_factory=Version)
    firmware: Version = field(default_factory=Version)
    ta_version: Version = field(default_factory=Version)

    @property
    def firmware_str(self) -> str:
        return "V %d.%02d" % (self.firmware.c, self.firmware.d)

    @property
    def firmware_tuple(self):
        return (self.firmware.c, self.firmware.d)

    @property
    def hardware_str(self) -> str:
        a = self.hardware.a
        return chr(a) if 32 < a < 127 else str(a)

    @property
    def ta_version_str(self) -> str:
        return "V %d.%02d" % (self.ta_version.c, self.ta_version.d)

    @classmethod
    def unpack(cls, data: bytes) -> "Info":
        data = bytes(data[:INFO_LEN]).ljust(INFO_LEN, b"\0")
        name = data[0:17].split(b"\0")[0].decode("latin1")
        bt = data[17:35].split(b"\0")[0].decode("latin1")
        ta_addr, pgm_start, pgm_size = struct.unpack_from("<III", data, 36)
        return cls(name, bt, ta_addr, pgm_start, pgm_size,
                   Version.unpack(data[48:52]), Version.unpack(data[52:56]),
                   Version.unpack(data[56:60]))

    def pack(self) -> bytes:
        out = bytearray(INFO_LEN)
        n = self.device_name.encode("latin1")[:16]
        out[0:len(n)] = n
        b = self.bt_addr.encode("latin1")[:17]
        out[17:17 + len(b)] = b
        struct.pack_into("<III", out, 36, self.ta_array_start_addr,
                         self.pgm_area_start_addr, self.pgm_area_size)
        out[48:52] = self.hardware.pack()
        out[52:56] = self.firmware.pack()
        out[56:60] = self.ta_version.pack()
        return bytes(out)


@dataclass
class State:
    """Parte útil del estado compacto: qué extensiones están conectadas."""
    ext_online: List[bool] = field(default_factory=lambda: [False] * N_EXT)

    @classmethod
    def unpack(cls, data: bytes) -> "State":
        raw = bytes(data[:N_EXT]).ljust(N_EXT, b"\0")
        return cls([b == 1 for b in raw])

    def pack(self) -> bytes:
        return (bytes(1 if x else 0 for x in self.ext_online) + bytes(STATE_LEN - N_EXT))


# --------------------------------------------------------------------------
# Constructores de peticiones
# --------------------------------------------------------------------------

def ta_block(ta_id: int, data: bytes) -> bytes:
    return struct.pack(TA_ID_FMT, ta_id) + data


def io_payload(outputs: Sequence[tuple]) -> bytes:
    """outputs: secuencia de (ta_id, Output)."""
    return b"".join(ta_block(t, o.pack()) for t, o in outputs)


def config_payload(configs: Sequence[tuple]) -> bytes:
    """configs: secuencia de (ta_id, Config)."""
    return b"".join(ta_block(t, c.pack()) for t, c in configs)


def i2c_payload(addr: int, flags: int, data: int = 0, offset: int = 0) -> bytes:
    return struct.pack(I2C_REQ_FMT, addr & 0x7F, flags & 0xFF, data & 0xFFFF, offset & 0xFFFFFFFF)


def parse_ta_blocks(frame: Frame, size: int):
    """Devuelve [(ta_id, bytes)] de una respuesta con bloques de tamaño fijo."""
    out = []
    for blk in frame.blocks(4 + size):
        out.append((struct.unpack_from(TA_ID_FMT, blk)[0], blk[4:]))
    return out


def parse_i2c_reply(frame: Frame):
    """Devuelve (valor, estado) de una respuesta I2C."""
    p = frame.payload.ljust(4, b"\0")
    return struct.unpack_from("<HH", p)


def _s16(v: int) -> int:
    v = int(v) & 0xFFFF
    return v - 0x10000 if v >= 0x8000 else v
