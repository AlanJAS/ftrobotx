import time

import pytest

from ftrobotx import protocol as P
from ftrobotx.controller import TXController, TXError, _next_id, clear_escape, request_escape
from ftrobotx.simulator import SimulatedTX
from conftest import wait_until


def test_open_reads_info_and_extensions(tx, sim):
    assert tx.connected
    assert tx.info.device_name == "ROBO TX-SIM"
    assert tx.info.firmware_str == "V 1.30"
    assert tx.ext_online == [True] + [False] * 7
    assert tx.ext_info(1).device_name.endswith("E1")
    # orden del arranque: conectar, información, estado, configuración, intercambio
    first = [f.cmd for f in sim.received[:5]]
    assert first[:4] == [P.CMD_CONNECT, P.CMD_INFO, P.CMD_STATE, P.CMD_INFO] or \
        first[:3] == [P.CMD_CONNECT, P.CMD_INFO, P.CMD_STATE]
    assert P.CMD_CONFIG in [f.cmd for f in sim.received[:8]]


def test_session_id_is_used(tx, sim):
    sid = sim.sid
    io = [f for f in sim.received if f.cmd == P.CMD_IO]
    assert io and all(f.sid == sid for f in io)
    tids = [f.tid for f in sim.received if f.cmd != P.CMD_CONNECT]
    assert tids == sorted(tids)                       # los tickets crecen


def test_input_modes(tx, sim):
    sim.set_switch(0, 0, True)
    sim.set_resistance(0, 1, 1500)
    sim.set_voltage(0, 2, 7200)
    sim.set_distance(0, 3, 42)
    sim.set_voltage(0, 4, 100)
    assert tx.read_uni(0, 0, P.UNI_SWITCH) == 1
    assert tx.read_uni(0, 1, P.UNI_RESISTANCE) == 1500
    assert tx.read_uni(0, 2, P.UNI_VOLTAGE) == 7200
    assert tx.read_uni(0, 3, P.UNI_ULTRASONIC) == 42
    assert tx.read_uni(0, 4, P.UNI_VOLTAGE_DIGITAL) == 0
    assert tx.read_uni(0, 5, P.UNI_ULTRASONIC) == P.NO_ULTRASONIC


def test_same_input_can_change_mode(tx, sim):
    # umFish50 configuraba cada entrada una sola vez; aquí se reconfigura
    sim.set_resistance(0, 0, 0)
    sim.set_voltage(0, 0, 3300)
    assert tx.read_uni(0, 0, P.UNI_SWITCH) == 1
    assert tx.read_uni(0, 0, P.UNI_VOLTAGE) == 3300
    assert tx.read_uni(0, 0, P.UNI_SWITCH) == 1
    assert sim.ta[0].config.uni[0] == P.UNI_SWITCH


def test_counter_reset_is_confirmed(tx, sim):
    sim.ta[0].counter[2] = 77
    assert wait_until(lambda: tx.read_counter(0, 2) == 77)
    tx.reset_counter(0, 2)
    assert tx.read_counter(0, 2) == 0


def test_start_motor_hardware_distance(tx, sim):
    tx.start_motor(0, 0, 1, 512, 45)
    assert wait_until(lambda: sim.motor_running(0, 0), 1)
    assert wait_until(lambda: tx.motor_ready(0, 0), 3)
    assert sim.counter(0, 0) == 45                    # el TX se detuvo justo en 45
    assert wait_until(lambda: not sim.motor_running(0, 0), 0.5)
    assert wait_until(lambda: sim.duty(0, 0) == 0 and sim.duty(0, 1) == 0, 0.5)


def test_start_motor_direction_2_uses_m_minus(tx, sim):
    tx.start_motor(0, 1, 2, 300, 20)
    assert wait_until(lambda: sim.duty(0, 3) == 300, 1)
    assert sim.duty(0, 2) == 0
    assert wait_until(lambda: tx.motor_ready(0, 1), 3)


def test_start_motor_software_distance():
    sim = SimulatedTX()
    tx = TXController(transport=sim.connect(), use_hw_distance=False).open()
    try:
        tx.start_motor(0, 2, 1, 512, 30)
        assert wait_until(lambda: tx.motor_ready(0, 2), 3)
        time.sleep(0.05)
        c = sim.counter(0, 2)
        assert 30 <= c <= 36                         # pequeña inercia, como umFish50
        assert not sim.motor_running(0, 2)
    finally:
        tx.close()


def test_rob_motor_stops_on_end_switch(tx, sim):
    tx.start_motor(0, 3, 1, 512, 30000, rob=True)
    time.sleep(0.1)
    assert not tx.motor_ready(0, 3)
    sim.set_switch(0, 3, True)                        # final de carrera I4
    assert wait_until(lambda: tx.motor_ready(0, 3), 2)
    assert wait_until(lambda: not sim.motor_running(0, 3), 0.5)


def test_rob_only_in_direction_1(tx, sim):
    sim.set_switch(0, 0, True)
    tx.start_motor(0, 0, 2, 512, 15, rob=True)
    time.sleep(0.05)
    assert sim.motor_running(0, 0)                    # el final de carrera no lo detiene
    assert wait_until(lambda: tx.motor_ready(0, 0), 3)


def test_sync_motors(tx, sim):
    tx.start_motor_sync(0, 0, 1, 1, 2, 400, 40)
    assert wait_until(lambda: sim.ta[0].output.master[1] == 1, 1)
    assert wait_until(lambda: tx.motor_ready(0, 0) and tx.motor_ready(0, 1), 3)
    assert sim.counter(0, 0) == 40 and sim.counter(0, 1) == 40


def test_set_motor_cancels_job(tx, sim):
    tx.start_motor(0, 0, 1, 512, 5000)
    tx.set_motor_dir(0, 0, 2, 100)
    assert tx.motor_ready(0, 0)
    assert wait_until(lambda: sim.duty(0, 1) == 100 and sim.duty(0, 0) == 0, 1)
    tx.set_motor_dir(0, 0, 0, 512)
    assert wait_until(lambda: not sim.motor_running(0, 0), 1)


def test_lamp_switches_pair_to_output_mode(tx, sim):
    tx.set_pwm(0, 4, 512)                             # O5
    assert sim.ta[0].config.motor[2] is False
    assert wait_until(lambda: sim.duty(0, 4) == 512, 1)
    tx.set_motor_dir(0, 2, 1, 512)                    # el mismo par vuelve a motor
    assert sim.ta[0].config.motor[2] is True


def test_escape_stops_everything(tx, sim):
    tx.set_motor_dir(0, 0, 1, 512)
    tx.set_pwm(0, 7, 512)
    assert wait_until(lambda: sim.motor_running(0, 0), 1)
    request_escape()
    try:
        assert wait_until(lambda: not sim.motor_running(0, 0) and sim.duty(0, 7) == 0, 1)
        assert tx.escape_seen
    finally:
        clear_escape()


def test_extension_io(tx, sim):
    sim.set_switch(1, 6, True)
    assert tx.read_uni(1, 6, P.UNI_SWITCH) == 1
    tx.start_motor(1, 0, 1, 512, 25)
    assert wait_until(lambda: tx.motor_ready(1, 0), 3)
    assert sim.counter(1, 0) == 25
    with pytest.raises(TXError):
        tx.read_uni(2, 0, P.UNI_SWITCH)               # extensión 2 no conectada


def test_extension_appears_later(tx, sim):
    assert not tx.ext_online[2]
    sim.ext_online[2] = True
    assert wait_until(lambda: tx.ext_online[2], 3)
    sim.set_voltage(3, 0, 5000)
    assert tx.read_uni(3, 0, P.UNI_VOLTAGE) == 5000


def test_i2c(tx, sim):
    sim.i2c_devices[0x20] = {3: 0x41}
    assert tx.i2c(False, 0x20, 3) == 0x41
    tx.i2c(True, 0x20, 7, 0x99)
    assert sim.i2c_devices[0x20][7] == 0x99
    with pytest.raises(TXError):
        tx.i2c(False, 0x21, 0)                        # no hay dispositivo
    with pytest.raises(TXError):
        tx.i2c(False, 0x50, 0)                        # EEPROM interna, reservada


def test_survives_lost_and_corrupt_replies(sim):
    sim.drop_rate = 0.2
    sim.corrupt_rate = 0.1
    tx = TXController(transport=sim.connect()).open(timeout=5)
    try:
        sim.set_voltage(0, 1, 2500)
        assert tx.read_uni(0, 1, P.UNI_VOLTAGE) == 2500
        tx.start_motor(0, 0, 1, 512, 30)
        assert wait_until(lambda: tx.motor_ready(0, 0), 5)
        assert sim.counter(0, 0) == 30
        assert tx.stats["timeouts"] > 0
    finally:
        tx.close()


def test_reconnects_after_silence(tx, sim):
    sim.mute = True
    assert wait_until(lambda: tx.stats["reconnects"] >= 1, 5)
    sessions = tx._sessions
    sim.mute = False
    assert wait_until(lambda: tx._sessions > sessions and tx.connected, 5)
    sim.set_voltage(0, 0, 1234)
    assert tx.read_uni(0, 0, P.UNI_VOLTAGE) == 1234


def test_tx_reboot_resets_state(tx, sim):
    tx.set_motor_dir(0, 0, 1, 512)
    assert wait_until(lambda: sim.motor_running(0, 0), 1)
    sim.reboot()
    # la biblioteca detecta la sesión nueva, apaga las salidas y reenvía la configuración
    assert wait_until(lambda: tx._sid == sim.sid, 2)
    assert wait_until(lambda: not sim.motor_running(0, 0), 1)
    tx.start_motor(0, 0, 1, 512, 20)
    assert wait_until(lambda: tx.motor_ready(0, 0), 3)


def test_lost_transport_raises(sim):
    tx = TXController(transport=sim.connect()).open()
    tx._transport._sock.close()
    with pytest.raises(TXError):
        for _ in range(100):
            tx.read_uni(0, 0, P.UNI_SWITCH)
            time.sleep(0.02)
    tx.close()


def test_open_fails_cleanly_without_tx():
    sim = SimulatedTX()
    sim.mute = True
    with pytest.raises(TXError):
        TXController(transport=sim.connect()).open(timeout=1)


def test_next_id_skips_reported_value():
    assert _next_id(0, None) == 1
    assert _next_id(0, 1) == 2
    assert _next_id(0xFFFF, None) == 0


def test_count_limits_and_stop_direction(tx, sim):
    with pytest.raises(TXError):
        tx.start_motor(0, 0, 1, 512, 40000)
    tx.set_motor_dir(0, 0, 1, 512)
    assert wait_until(lambda: sim.motor_running(0, 0), 1)
    tx.start_motor(0, 0, 0, 512, 50)                  # sentido 0 = parar, sin orden pendiente
    assert tx.motor_ready(0, 0)
    assert wait_until(lambda: not sim.motor_running(0, 0), 1)


def test_trace_logs_frames(sim, caplog):
    import logging
    caplog.set_level(logging.INFO, logger="ftrobotx.trace")
    tx = TXController(transport=sim.connect(), trace=True).open()
    tx.close()
    assert any("PC -> TX  02 55 00 14" in r.getMessage() for r in caplog.records)
    assert any(r.getMessage().startswith("TX -> PC") for r in caplog.records)
