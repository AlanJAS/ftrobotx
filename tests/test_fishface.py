"""La clase FishFace se usa igual que la de FishFaTX.py (índices desde 1)."""

import time

import pytest

from FishFaTXPy import FishFace, FishFaceException
from ftrobotx.controller import clear_escape, request_escape
from ftrobotx.simulator import SimulatedTX
from conftest import wait_until


@pytest.fixture
def setup():
    sim = SimulatedTX(extensions=1)
    port = sim.serve_tcp_background()
    ft = FishFace(verbose=False)
    ft.OpenController("tcp://127.0.0.1:%d" % port)
    clear_escape()
    yield ft, sim
    ft.CloseController()
    sim.close()
    clear_escape()


def test_open_and_info(setup):
    ft, sim = setup
    assert ft.iOpen == 0
    info = ft.GetInfo()
    assert info["firmware"] == "V 1.30"
    assert ft.GetExtensions() == [1]


def test_lamp_ein_is_full_power(setup):
    # en FishFaTX.py SetLamp(…, Ein) dejaba la lámpara a 1/512 de potencia
    ft, sim = setup
    ft.SetLamp(0, 3, ft.Ein)
    assert wait_until(lambda: sim.duty(0, 2) == 512, 1)
    ft.SetLamp(0, 3, ft.Aus)
    assert wait_until(lambda: sim.duty(0, 2) == 0, 1)
    ft.SetLamp(0, 3, ft.Ein, Level=128)
    assert wait_until(lambda: sim.duty(0, 2) == 128, 1)
    ft.SetLamp(0, 3, 300)                     # valor directo, como tx.dll
    assert wait_until(lambda: sim.duty(0, 2) == 300, 1)


def test_motor_and_counter(setup):
    ft, sim = setup
    ft.ClearCounter(0, 1)
    ft.StartMotor(0, 1, ft.Links, 512, 40)
    assert ft.IsMotorReady(0, 1) == -1
    assert ft.WaitForMotor(0, 1) == 0
    assert ft.GetCounter(0, 1) == 40
    ft.StartMotor(0, 1, ft.Rechts, 512, 10)
    ft.StartMotor(0, 2, ft.Links, 512, 15)
    assert ft.WaitForMotors(0, [1, 2]) == 0
    assert ft.AreMotorsReady(0, [1, 2])


def test_set_motor_runs_until_stopped(setup):
    ft, sim = setup
    ft.SetMotor(0, 4, ft.Links)
    assert wait_until(lambda: sim.motor_running(0, 3), 1)
    ft.SetMotor(0, 4, ft.Aus)
    assert wait_until(lambda: not sim.motor_running(0, 3), 1)


def test_inputs(setup):
    ft, sim = setup
    sim.set_switch(0, 0, True)
    sim.set_resistance(0, 1, 2200)
    sim.set_voltage(0, 2, 9000)
    sim.set_distance(0, 3, 17)
    sim.set_voltage(0, 4, 50)                  # pista negra
    sim.set_voltage(0, 5, 3000)                # superficie clara
    assert ft.GetInput(0, 1) == 1
    assert ft.GetInput(0, 8) == 0
    assert ft.GetAnalog(0, 2) == 2200
    assert ft.GetVoltage(0, 3) == 9000
    assert ft.GetDistance(0, 4) == 17
    assert ft.GetTrack(0, 5) == 1
    assert ft.GetTrack(0, 6) == 0


def test_counter_inputs_as_digital(setup):
    ft, sim = setup
    assert ft.GetInput(0, 9) == 0
    sim.set_counter_input(0, 0, True)
    assert wait_until(lambda: ft.GetInput(0, 9) == 1, 1)


def test_wait_for_high_and_finish(setup):
    ft, sim = setup
    import threading

    def press():
        time.sleep(0.15)
        sim.set_switch(0, 5, True)
    threading.Thread(target=press).start()
    t0 = time.monotonic()
    ft.WaitForHigh(0, 6)
    assert time.monotonic() - t0 >= 0.1
    assert ft.Finish(0, 6) == 1
    sim.set_switch(0, 5, False)
    assert wait_until(lambda: ft.Finish(0, 6) == 0, 1)


def test_escape_interrupts(setup):
    ft, sim = setup
    ft.StartMotor(0, 2, ft.Links, 512, 30000)
    request_escape()
    assert ft.WaitForMotor(0, 2) == -1
    assert ft.Finish() == 1
    t0 = time.monotonic()
    ft.Pause(2000)
    assert time.monotonic() - t0 < 0.5
    assert wait_until(lambda: not sim.motor_running(0, 1), 1)


def test_rob_motor(setup):
    ft, sim = setup
    ft.StartRobMotor(0, 1, ft.Links, 512, 30000)
    time.sleep(0.1)
    sim.set_switch(0, 0, True)
    assert ft.WaitForMotor(0, 1) == 0
    assert not sim.motor_running(0, 0)


def test_sync(setup):
    ft, sim = setup
    ft.StartMotorSync(0, 1, ft.Links, 2, ft.Rechts, 512, 30)
    assert ft.WaitForMotors(0, [1, 2]) == 0
    assert ft.GetCounter(0, 1) == 30 and ft.GetCounter(0, 2) == 30


def test_extension_controller(setup):
    ft, sim = setup
    sim.set_switch(1, 0, True)
    assert ft.GetInput(1, 1) == 1
    with pytest.raises(FishFaceException):
        ft.GetInput(2, 1)


def test_i2c(setup):
    ft, sim = setup
    sim.i2c_devices[0x20] = {0: 7}
    assert ft.I2cRead(0x20, 0) == 7
    ft.I2cWrite(0x20, 0x55, 1)
    assert sim.i2c_devices[0x20][1] == 0x55


def test_bad_arguments_raise(setup):
    ft, sim = setup
    with pytest.raises(FishFaceException):
        ft.GetInput(0, 0)
    with pytest.raises(FishFaceException):
        ft.SetMotor(0, 5, 1)


def test_open_failure_raises_python3_exception():
    ft = FishFace(verbose=False)
    with pytest.raises(FishFaceException):
        ft.OpenController("tcp://127.0.0.1:1", timeout=1)
    assert ft.iOpen == -1


def test_not_open_raises():
    with pytest.raises(FishFaceException):
        FishFace(verbose=False).GetInput(0, 1)


def test_close_stops_outputs(setup):
    ft, sim = setup
    ft.SetMotor(0, 1, ft.Links)
    assert wait_until(lambda: sim.motor_running(0, 0), 1)
    ft.CloseController()
    assert wait_until(lambda: not sim.motor_running(0, 0), 1)
    assert ft.iOpen == -1
