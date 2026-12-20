"""
Controlador del ROBO TX: sesión, intercambio periódico de datos y funciones de alto nivel.

Uso básico:

    from ftrobotx import TXController
    with TXController() as tx:            # busca el TX por USB
        tx.set_motor(0, 0, 512, 0)        # controlador 0, motor M1, sentido 1
        print(tx.read_uni(0, 0, UNI_SWITCH))

Todos los índices de este módulo empiezan en 0 (M1 = 0, I1 = 0...).
La clase FishFace de FishFaTXPy.py ofrece la interfaz de FishFaTX.py con índices desde 1.
"""

from __future__ import annotations

import atexit
import logging
import struct
import sys
import threading
import time
import weakref
from dataclasses import dataclass
from typing import Callable, List, Optional

from . import protocol as P
from .transport import TransportError, open_transport

log = logging.getLogger("ftrobotx")
trace_log = logging.getLogger("ftrobotx.trace")


class TXError(IOError):
    """Error de comunicación o de uso del ROBO TX."""


# --------------------------------------------------------------------------
# Tecla ESC (parada de emergencia, igual que umFish50.dll)
# --------------------------------------------------------------------------

_escape_flag = threading.Event()


def request_escape() -> None:
    """Simula la tecla ESC (útil fuera de Windows o desde otra parte del programa)."""
    _escape_flag.set()


def clear_escape() -> None:
    _escape_flag.clear()


def escape_pressed() -> bool:
    """True si ESC está pulsada (Windows) o si se llamó a request_escape()."""
    if _escape_flag.is_set():
        return True
    if sys.platform.startswith("win"):
        try:
            import ctypes
            return bool(ctypes.windll.user32.GetAsyncKeyState(0x1B) & 0x8000)
        except Exception:
            return False
    return False


# --------------------------------------------------------------------------
# Estado por controlador (área de transferencia)
# --------------------------------------------------------------------------

@dataclass
class _MotorJob:
    target: int            # pulsos (0 = sin límite)
    hw: bool               # distancia controlada por el TX
    rob: bool              # parar también con el final de carrera I(motor)
    seq: int               # número de intercambio en que se creó
    done: bool = False


class _TA:
    def __init__(self, ta_id: int) -> None:
        self.id = ta_id
        self.output = P.Output()
        self.config = P.Config()
        self.config_version = 1
        self.config_acked = 0
        self.config_ack_time = 0.0
        self.input: Optional[P.Input] = None
        self.input_seq = 0
        self.input_cfg = -1
        self.input_time = 0.0
        self.io_seq = 0
        self.info: Optional[P.Info] = None
        self.online = ta_id == 0
        self.jobs: List[Optional[_MotorJob]] = [None] * P.N_MOTOR

    def reset_ids(self) -> None:
        o = self.output
        o.cnt_reset_cmd_id = [0] * P.N_CNT
        o.motor_ex_cmd_id = [0] * P.N_MOTOR

    def stop_motor(self, m: int) -> None:
        o = self.output
        o.duty[2 * m] = 0
        o.duty[2 * m + 1] = 0
        o.distance[m] = 0
        o.master[m] = 0
        job = self.jobs[m]
        if job:
            job.done = True
        self.jobs[m] = None

    def stop_all(self) -> None:
        for m in range(P.N_MOTOR):
            self.stop_motor(m)
        self.output.duty = [0] * P.N_PWM


# --------------------------------------------------------------------------
# Controlador
# --------------------------------------------------------------------------

_open_controllers: "weakref.WeakSet[TXController]" = weakref.WeakSet()


@atexit.register
def _close_all_at_exit() -> None:
    for c in list(_open_controllers):
        try:
            c.close()
        except Exception:
            pass


class TXController:
    IO_PERIOD = 0.010         # el TX actualiza su área de transferencia cada 10 ms
    REPLY_TIMEOUT = 0.2       # igual que ftMscLib
    I2C_TIMEOUT = 1.0
    STATE_PERIOD = 1.0        # cada cuánto se pregunta qué extensiones hay
    MAX_TIMEOUTS = 10         # respuestas perdidas seguidas antes de reconectar
    SETTLE = {P.UNI_ULTRASONIC: 0.30}
    SETTLE_DEFAULT = 0.10     # umFish50 esperaba 99 ms tras configurar una entrada

    def __init__(self, port=None, *, transport=None, esc_stop: bool = True,
                 use_hw_distance: bool = True, trace: bool = False) -> None:
        self.port = port
        self.trace = trace
        self._transport = transport
        self.esc_stop = esc_stop
        self.use_hw_distance = use_hw_distance
        self._ta = [_TA(i) for i in range(P.N_TA)]
        self._lock = threading.RLock()
        self._cond = threading.Condition(self._lock)
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._parser = P.FrameParser()
        self._tid = 0
        self._sid = 0
        self._session_ok = False
        self._sessions = 0
        self._session_resets = 0
        self._timeouts = 0
        self._error: Optional[BaseException] = None
        self._last_io = 0.0
        self._last_state = 0.0
        self._i2c_queue: List[dict] = []
        self.cycle = 0
        self.escape_seen = False
        self.stats = {"sent": 0, "replies": 0, "timeouts": 0, "reconnects": 0}

    # ------------------------------------------------------------ apertura

    def open(self, timeout: float = 5.0) -> "TXController":
        if self._thread is not None:
            return self
        if self._transport is None:
            self._transport = open_transport(self.port)
        self._transport.reset_input_buffer()
        self._stop.clear()
        self._error = None
        self._thread = threading.Thread(target=self._run, name="ftrobotx-io", daemon=True)
        self._thread.start()
        _open_controllers.add(self)
        try:
            self._wait(lambda: self._session_ok and self._ta[0].input is not None
                       and self._ta[0].input_cfg == self._ta[0].config_version,
                       timeout, "la conexión con el ROBO TX")
        except Exception:
            self.close(stop_outputs=False)
            raise
        return self

    def close(self, stop_outputs: bool = True) -> None:
        if self._thread is None:
            if self._transport is not None:
                self._transport.close()
                self._transport = None
            return
        if stop_outputs and self._session_ok and self._error is None:
            with self._lock:
                for ta in self._ta:
                    ta.stop_all()
            try:
                self.wait_cycles(2, timeout=0.5)
            except TXError:
                pass
        self._stop.set()
        self._thread.join(timeout=2)
        self._thread = None
        if self._transport is not None:
            self._transport.close()
            self._transport = None
        self._session_ok = False
        _open_controllers.discard(self)
        with self._cond:
            self._cond.notify_all()

    def __enter__(self) -> "TXController":
        return self.open()

    def __exit__(self, *exc) -> None:
        self.close()

    @property
    def connected(self) -> bool:
        return self._thread is not None and self._session_ok and self._error is None

    @property
    def info(self) -> Optional[P.Info]:
        return self._ta[0].info

    def ext_info(self, ta: int) -> Optional[P.Info]:
        return self._ta[ta].info

    @property
    def ext_online(self) -> List[bool]:
        return [t.online for t in self._ta[1:]]

    # ------------------------------------------------------------ espera

    def _check(self) -> None:
        if self._error is not None:
            raise TXError("se perdió la comunicación con el ROBO TX: %s" % self._error)
        if self._thread is None:
            raise TXError("el controlador no está abierto (llama a open/OpenController)")

    def _wait(self, pred: Callable[[], bool], timeout: float, what: str) -> None:
        deadline = time.monotonic() + timeout
        with self._cond:
            while True:
                if self._error is not None:
                    raise TXError("se perdió la comunicación con el ROBO TX: %s" % self._error)
                if pred():
                    return
                left = deadline - time.monotonic()
                if left <= 0 or self._thread is None:
                    raise TXError("tiempo agotado esperando %s" % what)
                self._cond.wait(min(left, 0.05))

    def wait_cycles(self, n: int = 1, timeout: float = 1.0) -> None:
        with self._lock:
            target = self.cycle + n
        self._wait(lambda: self.cycle >= target, timeout, "el intercambio de datos")

    def _ta_checked(self, ta: int) -> _TA:
        self._check()
        if not 0 <= ta < P.N_TA:
            raise TXError("número de controlador fuera de rango: %d (0 = maestro, 1..8 = extensiones)" % ta)
        t = self._ta[ta]
        if not t.online:
            raise TXError("la extensión %d no está conectada" % ta)
        return t

    # ------------------------------------------------------------ configuración

    def _bump_config(self, t: _TA) -> None:
        t.config_version += 1
        self._cond.notify_all()

    def set_uni_mode(self, ta: int, idx: int, mode: int) -> bool:
        with self._lock:
            t = self._ta_checked(ta)
            if t.config.uni[idx] == mode:
                return False
            t.config.uni[idx] = mode
            self._bump_config(t)
            return True

    def set_counter_mode(self, ta: int, idx: int, inverted: bool) -> bool:
        with self._lock:
            t = self._ta_checked(ta)
            v = 1 if inverted else 0
            if t.config.cnt[idx] == v:
                return False
            t.config.cnt[idx] = v
            self._bump_config(t)
            return True

    def set_motor_mode(self, ta: int, m: int, motor: bool) -> bool:
        with self._lock:
            t = self._ta_checked(ta)
            if t.config.motor[m] == bool(motor):
                return False
            t.config.motor[m] = bool(motor)
            self._bump_config(t)
            return True

    def wait_config(self, ta: int, settle: float = 0.0, timeout: float = 2.0) -> None:
        t = self._ta[ta]
        with self._lock:
            version = t.config_version

        def ready() -> bool:
            return (t.config_acked >= version and t.input is not None
                    and t.input_cfg >= version
                    and t.input_time >= t.config_ack_time + settle)
        self._wait(ready, timeout + settle, "la configuración del controlador %d" % ta)

    # ------------------------------------------------------------ entradas

    def get_input(self, ta: int) -> P.Input:
        t = self._ta_checked(ta)
        self._wait(lambda: t.input is not None, 1.0, "datos del controlador %d" % ta)
        with self._lock:
            i = t.input
            return P.Input(list(i.uni), list(i.cnt_in), list(i.counter), i.button_left,
                           i.button_right, list(i.cnt_reset_done), list(i.motor_ex_done))

    def read_uni(self, ta: int, idx: int, mode: int) -> int:
        """Valor de la entrada I(idx+1) en el modo pedido (la configura si hace falta)."""
        if not 0 <= idx < P.N_UNI:
            raise TXError("entrada fuera de rango: I%d" % (idx + 1))
        self.set_uni_mode(ta, idx, mode)
        self.wait_config(ta, self.SETTLE.get(mode, self.SETTLE_DEFAULT))
        return self.get_input(ta).uni[idx]

    def read_counter(self, ta: int, idx: int) -> int:
        return self.get_input(ta).counter[idx]

    def read_counter_level(self, ta: int, idx: int, inverted: bool = True) -> int:
        self.set_counter_mode(ta, idx, inverted)
        self.wait_config(ta, self.SETTLE_DEFAULT)
        return 1 if self.get_input(ta).cnt_in[idx] else 0

    def reset_counter(self, ta: int, idx: int, wait: bool = True, timeout: float = 1.0) -> None:
        with self._lock:
            t = self._ta_checked(ta)
            o = t.output
            o.cnt_reset_cmd_id[idx] = _next_id(o.cnt_reset_cmd_id[idx],
                                               t.input.cnt_reset_done[idx] if t.input else None)
            cmd_id = o.cnt_reset_cmd_id[idx]
            seq = t.io_seq
        if not wait:
            return

        def done() -> bool:
            i = t.input
            return (t.input_seq > seq and i is not None
                    and (i.cnt_reset_done[idx] == cmd_id or i.counter[idx] == 0))
        self._wait(done, timeout, "la puesta a cero del contador C%d" % (idx + 1))

    # ------------------------------------------------------------ salidas

    def set_pwm(self, ta: int, out: int, duty: int) -> None:
        """Salida O(out+1) independiente, 0..512 (pasa el par a modo salida si hace falta)."""
        if not 0 <= out < P.N_PWM:
            raise TXError("salida fuera de rango: O%d" % (out + 1))
        m = out // 2
        changed = self.set_motor_mode(ta, m, False)
        with self._lock:
            t = self._ta[ta]
            job = t.jobs[m]
            if job:
                t.stop_motor(m)
            t.output.duty[out] = _clamp(duty)
        if changed:
            self.wait_config(ta)

    def set_motor(self, ta: int, m: int, duty_p: int, duty_m: int) -> None:
        """Motor M(m+1) en modo normal: potencia para M+ y M- (0..512). Cancela órdenes con distancia."""
        if not 0 <= m < P.N_MOTOR:
            raise TXError("motor fuera de rango: M%d" % (m + 1))
        changed = self.set_motor_mode(ta, m, True)
        with self._lock:
            t = self._ta[ta]
            t.stop_motor(m)
            t.output.duty[2 * m] = _clamp(duty_p)
            t.output.duty[2 * m + 1] = _clamp(duty_m)
        if changed:
            self.wait_config(ta)

    def set_motor_dir(self, ta: int, m: int, direction: int, speed: int) -> None:
        """direction: 1 = M+ (CW según ftMscLib), 2 = M- (CCW), otro valor = parar."""
        speed = _clamp(speed)
        if direction == 1:
            self.set_motor(ta, m, speed, 0)
        elif direction == 2:
            self.set_motor(ta, m, 0, speed)
        else:
            self.set_motor(ta, m, 0, 0)

    def start_motor(self, ta: int, m: int, direction: int, speed: int, count: int,
                    rob: bool = False, reset_counter: bool = True) -> None:
        """Arranca M(m+1) y lo detiene tras `count` pulsos en C(m+1).

        Con rob=True y direction=1 también se detiene al cerrarse el final de
        carrera I(m+1), como StartRobMotor de umFish50.
        """
        if not 0 <= m < P.N_MOTOR:
            raise TXError("motor fuera de rango: M%d" % (m + 1))
        count = _check_count(count)
        if direction not in (1, 2):
            self.set_motor(ta, m, 0, 0)
            return
        changed = self.set_motor_mode(ta, m, True)
        rob = bool(rob) and direction == 1
        if rob:
            changed |= self.set_uni_mode(ta, m, P.UNI_SWITCH)
        if changed:
            self.wait_config(ta, self.SETTLE_DEFAULT if rob else 0.0)
        with self._lock:
            self._ta[ta].stop_motor(m)
        if count and reset_counter:
            self.reset_counter(ta, m)
        speed = _clamp(speed)
        with self._lock:
            t = self._ta[ta]
            o = t.output
            o.duty[2 * m] = speed if direction == 1 else 0
            o.duty[2 * m + 1] = speed if direction == 2 else 0
            o.master[m] = 0
            hw = bool(count) and self.use_hw_distance
            if hw:
                o.distance[m] = count & 0xFFFF
                o.motor_ex_cmd_id[m] = _next_id(o.motor_ex_cmd_id[m],
                                                t.input.motor_ex_done[m] if t.input else None)
            else:
                o.distance[m] = 0
            if count or rob:
                t.jobs[m] = _MotorJob(target=count, hw=hw, rob=rob, seq=t.io_seq)

    def start_motor_sync(self, ta: int, m: int, mdir: int, s: int, sdir: int,
                         speed: int, count: int) -> None:
        """Dos motores sincronizados por el TX (equivale a StartMotorExCmd de ftMscLib)."""
        if m == s or not (0 <= m < P.N_MOTOR and 0 <= s < P.N_MOTOR):
            raise TXError("motores no válidos para sincronizar: M%d y M%d" % (m + 1, s + 1))
        if mdir not in (1, 2) or sdir not in (1, 2):
            raise TXError("el sentido de cada motor debe ser 1 o 2")
        count = _check_count(count)
        changed = self.set_motor_mode(ta, m, True)
        changed |= self.set_motor_mode(ta, s, True)
        if changed:
            self.wait_config(ta)
        with self._lock:
            self._ta[ta].stop_motor(m)
            self._ta[ta].stop_motor(s)
        if count:
            self.reset_counter(ta, m)
            self.reset_counter(ta, s)
        speed = _clamp(speed)
        with self._lock:
            t = self._ta[ta]
            o = t.output
            o.master = [0] * P.N_MOTOR
            for idx, d in ((m, mdir), (s, sdir)):
                o.duty[2 * idx] = speed if d == 1 else 0
                o.duty[2 * idx + 1] = speed if d == 2 else 0
                o.distance[idx] = count & 0xFFFF
                o.motor_ex_cmd_id[idx] = _next_id(o.motor_ex_cmd_id[idx],
                                                  t.input.motor_ex_done[idx] if t.input else None)
                t.jobs[idx] = _MotorJob(target=count, hw=True, rob=False, seq=t.io_seq) if count else None
            o.master[s] = m + 1

    def motor_ready(self, ta: int, m: int) -> bool:
        with self._lock:
            t = self._ta_checked(ta)
            return t.jobs[m] is None

    def stop_motor(self, ta: int, m: int) -> None:
        with self._lock:
            self._ta_checked(ta).stop_motor(m)

    def stop_all(self) -> None:
        with self._lock:
            for t in self._ta:
                t.stop_all()

    # ------------------------------------------------------------ I2C

    def i2c(self, write: bool, addr: int, offset: int = 0, data: int = 0,
            flags: int = P.I2C_ADDR_8 | P.I2C_DATA_8 | P.I2C_ERR_RETRY10,
            timeout: float = 2.0) -> int:
        """Lectura o escritura I2C en el conector EXT2 del maestro. Devuelve el dato."""
        if not 0 <= addr < 128:
            raise TXError("dirección I2C no válida: %d (debe ser 0..127)" % addr)
        if 0x50 <= addr <= 0x57:
            raise TXError("las direcciones I2C 0x50..0x57 son de la EEPROM interna del TX")
        if flags & 0x0C == 0:
            raise TXError("hay que indicar el ancho de datos (8 o 16 bits)")
        if flags & 0x60 == 0x60:
            raise TXError("modo de error I2C no permitido")
        self._check()
        job = {"write": write, "addr": addr, "offset": offset, "data": data,
               "flags": flags, "result": None}
        with self._cond:
            self._i2c_queue.append(job)
            self._cond.notify_all()
        self._wait(lambda: job["result"] is not None, timeout, "la respuesta I2C")
        value, status = job["result"]
        if status == -1:
            raise TXError("el TX no respondió a la petición I2C")
        if status != P.I2C_SUCCESS:
            raise TXError("error I2C %s en la dirección 0x%02X"
                          % ("de escritura" if write else "de lectura", addr))
        return value

    # ------------------------------------------------------------ hilo de E/S

    def _next_tid(self) -> int:
        self._tid = (self._tid + 1) & 0xFFFF
        if self._tid == 0:
            self._tid = 1
        return self._tid

    def _request(self, cmd: int, items: int, payload: bytes, timeout: float,
                 ticket: bool = True) -> Optional[P.Frame]:
        tid = self._next_tid() if ticket else 0
        raw = P.encode_frame(cmd, tid, self._sid, items, payload)
        if self.trace:
            trace_log.info("PC -> TX  %s", raw.hex(" "))
        self._transport.write(raw)
        self.stats["sent"] += 1
        deadline = time.monotonic() + timeout
        want = cmd + P.REPLY_OFFSET
        while True:
            data = self._transport.read(4096)
            if data:
                if self.trace:
                    trace_log.info("TX -> PC  %s", data.hex(" "))
                for f in self._parser.feed(data):
                    if f.cmd == want and (not ticket or f.tid == tid):
                        self.stats["replies"] += 1
                        self._timeouts = 0
                        self._check_session(f)
                        return f
                    log.debug("respuesta ignorada: cmd=%d tid=%d", f.cmd, f.tid)
            if time.monotonic() >= deadline or self._stop.is_set():
                break
        self.stats["timeouts"] += 1
        self._timeouts += 1
        self._parser.reset()
        log.debug("sin respuesta al comando %d (tid %d)", cmd, tid)
        return None

    def _check_session(self, f: P.Frame) -> None:
        if f.cmd == P.CMD_CONNECT + P.REPLY_OFFSET or not self._session_ok:
            return
        if f.sid != self._sid:
            log.warning("el TX cambió de sesión (%d -> %d): se reinicia el estado", self._sid, f.sid)
            self._sid = f.sid
            self._session_resets += 1
            with self._lock:
                for t in self._ta:
                    t.stop_all()
                    t.reset_ids()
                    t.config_acked = 0

    def _run(self) -> None:
        try:
            while not self._stop.is_set():
                if not self._session_ok:
                    if not self._connect():
                        self._stop.wait(0.1)
                    continue
                self._step()
                if self._timeouts >= self.MAX_TIMEOUTS:
                    log.warning("el TX no responde; reconectando")
                    self.stats["reconnects"] += 1
                    with self._lock:
                        self._session_ok = False
                        for t in self._ta:
                            t.input = None
                        self._cond.notify_all()
        except TransportError as e:
            log.error("error de comunicación: %s", e)
            with self._cond:
                self._error = e
                self._session_ok = False
                self._cond.notify_all()
        except BaseException as e:  # nunca dejar a quien espera colgado
            log.exception("error inesperado en el hilo de E/S")
            with self._cond:
                self._error = e
                self._session_ok = False
                self._cond.notify_all()
        finally:
            with self._cond:
                for job in self._i2c_queue:
                    job["result"] = (0, -1)
                self._i2c_queue.clear()
                self._cond.notify_all()

    def _connect(self) -> bool:
        self._tid = 0
        self._sid = 0
        self._transport.reset_input_buffer()
        f = self._request(P.CMD_CONNECT, 0, b"", 0.5)
        if f is None:
            return False
        self._sid = f.sid
        if not self._retry(lambda: self._read_info([0])):
            return False
        state = self._retry(lambda: self._request(P.CMD_STATE, 1, struct.pack("<I", 0),
                                                  self.REPLY_TIMEOUT))
        with self._lock:
            if state is not None:
                self._apply_state(state)
            for t in self._ta:
                t.config_acked = 0
                t.reset_ids()
                t.input = None
            self._session_ok = True
            self._sessions += 1
            self._last_state = time.monotonic()
            self._cond.notify_all()
        online = [t.id for t in self._ta[1:] if t.online]
        if online:
            self._read_info(online)
        log.info("conectado: %s, firmware %s", self._ta[0].info.device_name,
                 self._ta[0].info.firmware_str)
        return True

    def _retry(self, fn, tries: int = 3):
        for _ in range(tries):
            r = fn()
            if r is not None or self._stop.is_set():
                return r
        return None

    def _read_info(self, ids: List[int]) -> Optional[bool]:
        f = self._request(P.CMD_INFO, len(ids), b"".join(struct.pack("<I", i) for i in ids),
                          self.REPLY_TIMEOUT)
        if f is None:
            return None
        with self._lock:
            for ta_id, data in P.parse_ta_blocks(f, P.INFO_LEN):
                if 0 <= ta_id < P.N_TA:
                    self._ta[ta_id].info = P.Info.unpack(data)
        return True

    def _apply_state(self, f: P.Frame) -> List[int]:
        newly = []
        for ta_id, data in P.parse_ta_blocks(f, P.STATE_LEN):
            if ta_id != 0:
                continue
            st = P.State.unpack(data)
            for i, on in enumerate(st.ext_online):
                t = self._ta[i + 1]
                if on and not t.online:
                    t.online = True
                    t.config_acked = 0
                    t.reset_ids()
                    newly.append(t.id)
                elif not on and t.online:
                    t.online = False
                    t.stop_all()
                    t.input = None
                    t.info = None
        return newly

    def _active(self) -> List[_TA]:
        return [t for t in self._ta if t.online]

    def _step(self) -> None:
        now = time.monotonic()
        with self._lock:
            dirty = [(t.id, t.config.copy(), t.config_version)
                     for t in self._active() if t.config_acked != t.config_version]
            i2c_job = self._i2c_queue.pop(0) if (not dirty and self._i2c_queue) else None
        if dirty:
            payload = P.config_payload([(i, c) for i, c, _ in dirty])
            f = self._request(P.CMD_CONFIG, len(dirty), payload, self.REPLY_TIMEOUT)
            if f is not None:
                with self._lock:
                    t_now = time.monotonic()
                    for i, _, v in dirty:
                        t = self._ta[i]
                        t.config_acked = v
                        t.config_ack_time = t_now
                    self._cond.notify_all()
            return
        if i2c_job is not None:
            self._do_i2c(i2c_job)
            return
        if now - self._last_state >= self.STATE_PERIOD:
            self._last_state = now
            f = self._request(P.CMD_STATE, 1, struct.pack("<I", 0), self.REPLY_TIMEOUT)
            if f is not None:
                with self._lock:
                    newly = self._apply_state(f)
                    self._cond.notify_all()
                if newly:
                    self._read_info(newly)
            return
        wait = self._last_io + self.IO_PERIOD - time.monotonic()
        if wait > 0:
            self._stop.wait(wait)
        self._io_exchange()

    def _io_exchange(self) -> None:
        with self._lock:
            tas = self._active()
            sent = {}
            for t in tas:
                t.io_seq += 1
                sent[t.id] = (t.io_seq, t.config_acked)
            payload = P.io_payload([(t.id, t.output) for t in tas])
        self._last_io = time.monotonic()
        resets = self._session_resets
        f = self._request(P.CMD_IO, len(tas), payload, self.REPLY_TIMEOUT)
        if f is None or resets != self._session_resets:
            return
        now = time.monotonic()
        with self._lock:
            for ta_id, data in P.parse_ta_blocks(f, P.INPUT_LEN):
                if ta_id not in sent:
                    continue
                t = self._ta[ta_id]
                t.input = P.Input.unpack(data)
                t.input_seq, t.input_cfg = sent[ta_id]
                t.input_time = now
                self._process_jobs(t)
            if self.esc_stop and escape_pressed():
                if not self.escape_seen:
                    log.warning("ESC pulsada: se detienen todos los motores")
                self.escape_seen = True
                for t in self._ta:
                    t.stop_all()
            self.cycle += 1
            self._cond.notify_all()

    def _process_jobs(self, t: _TA) -> None:
        i = t.input
        for m, job in enumerate(t.jobs):
            if job is None or t.input_seq <= job.seq:
                continue
            done = False
            if job.hw and i.motor_ex_done[m] == t.output.motor_ex_cmd_id[m]:
                done = True
            if job.target and i.counter[m] >= job.target:
                done = True
            if (job.rob and t.config.uni[m] == P.UNI_SWITCH and t.input_cfg == t.config_version
                    and i.uni[m]):
                done = True
            if done:
                t.stop_motor(m)

    def _do_i2c(self, job: dict) -> None:
        cmd = P.CMD_I2C_WRITE if job["write"] else P.CMD_I2C_READ
        payload = P.i2c_payload(job["addr"], job["flags"], job["data"], job["offset"])
        f = self._request(cmd, 1, payload, self.I2C_TIMEOUT, ticket=False)
        with self._cond:
            job["result"] = P.parse_i2c_reply(f) if f is not None else (0, -1)
            self._cond.notify_all()


def _next_id(current: int, reported: Optional[int]) -> int:
    """Siguiente número de orden, distinto del último que el TX dio por terminado."""
    n = (current + 1) & 0xFFFF
    if n == reported:
        n = (n + 1) & 0xFFFF
    return n


MAX_COUNT = 32767


def _check_count(count) -> int:
    count = int(count)
    if count < 0 or count > MAX_COUNT:
        raise TXError("cantidad de pulsos fuera de rango: %d (0..%d; el contador del TX es de 16 bits)"
                      % (count, MAX_COUNT))
    return count


def _clamp(v) -> int:
    return max(0, min(P.DUTY_MAX, int(v)))
