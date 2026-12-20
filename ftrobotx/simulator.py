"""
ROBO TX simulado (firmware 1.30) para probar programas sin el equipo.

En el mismo proceso (pruebas):

    sim = SimulatedTX()
    tx = TXController(transport=sim.connect())

Como servidor TCP (en otra consola):

    ftrobotx-sim --port 6543          (o: python -m ftrobotx.simulator --port 6543)
    ...
    FishFace().OpenController("tcp://localhost:6543")

El modelo físico es sencillo: cada motor en marcha hace avanzar su contador
C(n) a `pulses_per_second` pulsos por segundo a potencia máxima.
"""

from __future__ import annotations

import argparse
import random
import socket
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional

from . import protocol as P
from .transport import SocketTransport


@dataclass
class _SimTA:
    config: P.Config = field(default_factory=P.Config)
    output: P.Output = field(default_factory=P.Output)
    counter: List[float] = field(default_factory=lambda: [0.0] * P.N_CNT)
    cnt_reset_seen: List[int] = field(default_factory=lambda: [0] * P.N_CNT)
    cnt_reset_done: List[int] = field(default_factory=lambda: [0] * P.N_CNT)
    ex_seen: List[int] = field(default_factory=lambda: [0] * P.N_MOTOR)
    ex_done: List[int] = field(default_factory=lambda: [0] * P.N_MOTOR)
    ex_active: List[bool] = field(default_factory=lambda: [False] * P.N_MOTOR)
    ex_start: List[float] = field(default_factory=lambda: [0.0] * P.N_MOTOR)
    ex_halted: List[bool] = field(default_factory=lambda: [False] * P.N_MOTOR)
    # entradas físicas
    resistance: List[float] = field(default_factory=lambda: [100000.0] * P.N_UNI)  # abierto
    voltage: List[float] = field(default_factory=lambda: [0.0] * P.N_UNI)
    distance: List[Optional[int]] = field(default_factory=lambda: [None] * P.N_UNI)
    counter_closed: List[bool] = field(default_factory=lambda: [False] * P.N_CNT)
    name: str = "ROBO TX-SIM"


class SimulatedTX:
    def __init__(self, extensions: int = 0, pulses_per_second: float = 150.0,
                 firmware=(1, 30), name: str = "ROBO TX-SIM") -> None:
        self.ta = [_SimTA(name=name if i == 0 else "%s-E%d" % (name, i)) for i in range(P.N_TA)]
        self.ext_online = [i < extensions for i in range(P.N_EXT)]
        self.pps = pulses_per_second
        self.firmware = firmware
        self.sid = 0
        self.lock = threading.RLock()
        self.i2c_devices: Dict[int, Dict[int, int]] = {}
        self.drop_rate = 0.0          # probabilidad de no responder
        self.corrupt_rate = 0.0       # probabilidad de responder con la suma mal
        self.mute = False             # dejar de responder por completo
        self.received: List[P.Frame] = []
        self.counts: Dict[int, int] = {}
        self._last = time.monotonic()
        self._threads: List[threading.Thread] = []
        self._stop = threading.Event()
        self._rng = random.Random(1234)

    # ---------------------------------------------------------- manejo de entradas

    def set_switch(self, ta: int, idx: int, closed: bool) -> None:
        with self.lock:
            self.ta[ta].resistance[idx] = 0.0 if closed else 100000.0

    def set_resistance(self, ta: int, idx: int, ohm: float) -> None:
        with self.lock:
            self.ta[ta].resistance[idx] = float(ohm)

    def set_voltage(self, ta: int, idx: int, mv: float) -> None:
        with self.lock:
            self.ta[ta].voltage[idx] = float(mv)

    def set_distance(self, ta: int, idx: int, cm: Optional[int]) -> None:
        with self.lock:
            self.ta[ta].distance[idx] = cm

    def set_counter_input(self, ta: int, idx: int, closed: bool) -> None:
        with self.lock:
            self.ta[ta].counter_closed[idx] = closed

    def counter(self, ta: int, idx: int) -> int:
        with self.lock:
            self._advance()
            return int(self.ta[ta].counter[idx])

    def motor_running(self, ta: int, m: int) -> bool:
        with self.lock:
            return self._motor_speed(self.ta[ta], m) != 0

    def duty(self, ta: int, out: int) -> int:
        with self.lock:
            return self.ta[ta].output.duty[out]

    def reboot(self) -> None:
        """Simula un reinicio del TX: nueva sesión, salidas a cero, números de orden a cero."""
        with self.lock:
            for t in self.ta:
                t.output = P.Output()
                t.cnt_reset_seen = [0] * P.N_CNT
                t.cnt_reset_done = [0] * P.N_CNT
                t.ex_seen = [0] * P.N_MOTOR
                t.ex_done = [0] * P.N_MOTOR
                t.ex_active = [False] * P.N_MOTOR
            self.sid = (self.sid % 0xFFFF) + 1

    # ---------------------------------------------------------- física

    def _motor_speed(self, t: _SimTA, m: int) -> int:
        if not t.config.motor[m] or t.ex_halted[m]:
            return 0
        p, q = t.output.duty[2 * m], t.output.duty[2 * m + 1]
        return abs(p) + abs(q) if (p or q) else 0

    def _advance(self) -> None:
        now = time.monotonic()
        dt = now - self._last
        self._last = now
        for t in self.ta:
            for m in range(P.N_MOTOR):
                sp = self._motor_speed(t, m)
                if sp:
                    t.counter[m] += self.pps * min(sp, P.DUTY_MAX) / P.DUTY_MAX * dt
                if t.ex_active[m]:
                    target = t.output.distance[m]
                    if t.counter[m] - t.ex_start[m] >= target:
                        t.counter[m] = t.ex_start[m] + target
                        t.ex_active[m] = False
                        t.ex_halted[m] = True
                        t.ex_done[m] = t.ex_seen[m]

    def _apply_output(self, t: _SimTA, out: P.Output) -> None:
        self._advance()
        old = t.output
        for c in range(P.N_CNT):
            if out.cnt_reset_cmd_id[c] != t.cnt_reset_seen[c]:
                t.cnt_reset_seen[c] = out.cnt_reset_cmd_id[c]
                t.counter[c] = 0.0
                t.cnt_reset_done[c] = out.cnt_reset_cmd_id[c]
        for m in range(P.N_MOTOR):
            if (out.duty[2 * m], out.duty[2 * m + 1]) != (old.duty[2 * m], old.duty[2 * m + 1]):
                t.ex_halted[m] = False
        t.output = out
        for m in range(P.N_MOTOR):
            if out.motor_ex_cmd_id[m] != t.ex_seen[m]:
                t.ex_seen[m] = out.motor_ex_cmd_id[m]
                t.ex_halted[m] = False
                if out.distance[m] == 0:
                    t.ex_active[m] = False
                    t.ex_done[m] = out.motor_ex_cmd_id[m]
                else:
                    t.ex_active[m] = True
                    t.ex_start[m] = t.counter[m]
            elif out.distance[m] == 0 and t.ex_active[m]:
                t.ex_active[m] = False     # StopMotorExCmd: distancia a cero

    def _input(self, t: _SimTA) -> P.Input:
        self._advance()
        uni = []
        for i, mode in enumerate(t.config.uni):
            r, u, d = t.resistance[i], t.voltage[i], t.distance[i]
            if mode == P.UNI_RESISTANCE:
                v = int(max(P.R_MIN, min(P.R_OVR, r)))
            elif mode == P.UNI_VOLTAGE:
                v = int(max(0, min(P.U_OVR, u)))
            elif mode == P.UNI_ULTRASONIC:
                v = P.NO_ULTRASONIC if d is None else int(max(2, min(P.ULTRASONIC_OVR, d)))
            elif mode == P.UNI_VOLTAGE_DIGITAL:
                v = 1 if u > 600 else 0
            elif mode == P.UNI_SWITCH:
                v = 1 if r < 2500 else 0
            else:
                v = 0
            uni.append(v)
        cnt_in = []
        for c in range(P.N_CNT):
            raw = 0 if t.counter_closed[c] else 1
            cnt_in.append(raw ^ (1 if t.config.cnt[c] else 0))
        return P.Input(uni=uni, cnt_in=cnt_in, counter=[int(x) & 0x7FFF for x in t.counter],
                       cnt_reset_done=list(t.cnt_reset_done), motor_ex_done=list(t.ex_done))

    # ---------------------------------------------------------- protocolo

    def _online(self, ta_id: int) -> bool:
        return ta_id == 0 or (1 <= ta_id < P.N_TA and self.ext_online[ta_id - 1])

    def handle(self, f: P.Frame) -> Optional[bytes]:
        with self.lock:
            self.received.append(f)
            if len(self.received) > 2000:
                del self.received[:1000]
            self.counts[f.cmd] = self.counts.get(f.cmd, 0) + 1
            if self.mute:
                return None
            if f.cmd == P.CMD_CONNECT:
                self.sid = (self.sid % 0xFFFF) + 1
                return self._reply(f, 0, b"")
            if f.cmd == P.CMD_INFO:
                blocks = []
                for k in range(f.items):
                    ta_id = struct.unpack_from("<I", f.payload, 4 * k)[0]
                    if self._online(ta_id):
                        blocks.append(P.ta_block(ta_id, self._info(ta_id).pack()))
                return self._reply(f, len(blocks), b"".join(blocks))
            if f.cmd == P.CMD_STATE:
                st = P.State(list(self.ext_online))
                return self._reply(f, 1, P.ta_block(0, st.pack()))
            if f.cmd == P.CMD_CONFIG:
                ids = []
                for ta_id, data in P.parse_ta_blocks(f, P.CONFIG_LEN):
                    if self._online(ta_id):
                        self.ta[ta_id].config = P.Config.unpack(data)
                        ids.append(ta_id)
                return self._reply(f, len(ids), b"".join(struct.pack("<I", i) for i in ids))
            if f.cmd == P.CMD_IO:
                blocks = []
                for ta_id, data in P.parse_ta_blocks(f, P.OUTPUT_LEN):
                    if self._online(ta_id):
                        t = self.ta[ta_id]
                        self._apply_output(t, P.Output.unpack(data))
                        blocks.append(P.ta_block(ta_id, self._input(t).pack()))
                return self._reply(f, len(blocks), b"".join(blocks))
            if f.cmd in (P.CMD_I2C_READ, P.CMD_I2C_WRITE):
                addr, flags, data, offset = struct.unpack_from(P.I2C_REQ_FMT, f.payload)
                dev = self.i2c_devices.get(addr)
                if dev is None:
                    value, status = 0, (P.I2C_READ_ERROR if f.cmd == P.CMD_I2C_READ
                                        else P.I2C_WRITE_ERROR)
                elif f.cmd == P.CMD_I2C_READ:
                    value, status = dev.get(offset, 0) & (0xFFFF if flags & 0x08 else 0xFF), 0
                else:
                    dev[offset] = data
                    value, status = data, 0
                return self._reply(f, 1, struct.pack("<HH", value, status))
            return None

    def _info(self, ta_id: int) -> P.Info:
        t = self.ta[ta_id]
        return P.Info(device_name=t.name, bt_addr="00:13:7B:00:00:%02X" % ta_id,
                      ta_array_start_addr=0x20000204, pgm_area_start_addr=0x30700000,
                      pgm_area_size=0x000D0000, hardware=P.Version(ord("C"), 0, 0, 0),
                      firmware=P.Version(0, 6, self.firmware[0], self.firmware[1]),
                      ta_version=P.Version(1, 1, 1, 8))

    def _reply(self, f: P.Frame, items: int, payload: bytes) -> bytes:
        raw = P.encode_frame(f.cmd + P.REPLY_OFFSET, f.tid, self.sid, items, payload,
                             src=P.ADDR_TX, dst=P.ADDR_PC)
        if self.corrupt_rate and self._rng.random() < self.corrupt_rate:
            raw = raw[:-3] + bytes(((raw[-3] ^ 0xFF),)) + raw[-2:]
        return raw

    # ---------------------------------------------------------- conexión

    def connect(self) -> SocketTransport:
        """Devuelve un transporte conectado a este simulador (mismo proceso)."""
        host, dev = socket.socketpair()
        th = threading.Thread(target=self._serve, args=(dev,), daemon=True)
        th.start()
        self._threads.append(th)
        return SocketTransport(host, name="simulador")

    def _serve(self, sock: socket.socket) -> None:
        parser = P.FrameParser()
        sock.settimeout(0.05)
        try:
            while not self._stop.is_set():
                try:
                    data = sock.recv(4096)
                except socket.timeout:
                    continue
                if not data:
                    break
                for f in parser.feed(data):
                    out = self.handle(f)
                    if out is None:
                        continue
                    if self.drop_rate and self._rng.random() < self.drop_rate:
                        continue
                    sock.sendall(out)
        except OSError:
            pass
        finally:
            try:
                sock.close()
            except OSError:
                pass

    def serve_tcp(self, port: int = 6543, host: str = "127.0.0.1") -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((host, port))
        srv.listen(1)
        print("ROBO TX simulado escuchando en tcp://%s:%d  (Ctrl+C para salir)" % (host, port))
        try:
            while True:
                conn, addr = srv.accept()
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                print("cliente conectado:", addr)
                self._serve(conn)
                print("cliente desconectado")
        except KeyboardInterrupt:
            pass
        finally:
            srv.close()

    def serve_tcp_background(self, port: int = 0, host: str = "127.0.0.1") -> int:
        """Servidor TCP en un hilo; devuelve el puerto (0 = elegir uno libre)."""
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((host, port))
        srv.listen(1)
        srv.settimeout(0.2)

        def loop() -> None:
            while not self._stop.is_set():
                try:
                    conn, _ = srv.accept()
                except socket.timeout:
                    continue
                except OSError:
                    break
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self._serve(conn)
            srv.close()

        th = threading.Thread(target=loop, daemon=True)
        th.start()
        self._threads.append(th)
        return srv.getsockname()[1]

    def close(self) -> None:
        self._stop.set()


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description="ROBO TX simulado (firmware 1.30)")
    ap.add_argument("--port", type=int, default=6543)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--extensions", type=int, default=0, help="extensiones conectadas (0..8)")
    a = ap.parse_args(argv)
    SimulatedTX(extensions=a.extensions).serve_tcp(a.port, a.host)


if __name__ == "__main__":
    main()
