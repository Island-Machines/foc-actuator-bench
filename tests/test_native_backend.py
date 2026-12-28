"""Exercise the optional library interface with a property tree and no USB devices."""

import sys
from types import ModuleType, SimpleNamespace

import numpy as np
import pytest

from actuator_bench.backends.base import (
    BackendError,
    ConnectionLost,
    PropertyUnavailable,
)
from actuator_bench.backends.native_backend import NativeBackend


def install_odrive_stub(monkeypatch, find_any):
    # PySide6 6.5's import hook expects a module with a __name__.
    odrive = ModuleType("odrive")
    odrive.find_any = find_any
    monkeypatch.setitem(sys.modules, "odrive", odrive)


def connect(monkeypatch, dev):
    def find_any(**kwargs):
        assert kwargs == {"timeout": .2, "serial_number": "AABBCC"}
        return dev

    install_odrive_stub(monkeypatch, find_any)
    backend = NativeBackend(timeout=.2, serial_number="AABBCC")
    backend.connect()
    return backend


def test_native_reads_calls_and_disconnect(monkeypatch):
    calls = []
    axis = SimpleNamespace(pos=np.float32(1.75), enabled=True, feed=lambda: calls.append(1))
    backend = connect(monkeypatch, SimpleNamespace(axis0=axis, serial_number=0xAABBCC))
    assert backend.identity() == {"serial": "000000AABBCC"}
    assert backend.read_many(["axis0.pos", "axis0.other", "axis0.enabled"]) == [1.75, None, 1]
    backend.write("axis0.pos", 2.5)
    assert axis.pos == 2.5
    backend.call("axis0.feed")
    assert calls == [1]
    with pytest.raises(PropertyUnavailable):
        backend.call("axis0.absent")
    backend.close()
    with pytest.raises(ConnectionLost):
        backend.read("axis0.pos")


@pytest.mark.parametrize("operation", [
    lambda b: b.read("axis0.pos"), lambda b: b.write("axis0.pos", 3),
    lambda b: b.call("feed"), lambda b: b.identity(),
])
def test_native_device_loss_during_lookup_is_reported(monkeypatch, operation):
    class DeviceLostException(Exception):
        pass

    class Lost:
        def __getattr__(self, _name):
            raise DeviceLostException()

    backend = connect(monkeypatch, Lost())
    with pytest.raises(ConnectionLost):
        operation(backend)


def test_native_timeouts_are_backend_errors(monkeypatch):
    def timeout(**kwargs):
        raise TimeoutError

    install_odrive_stub(monkeypatch, timeout)
    with pytest.raises(BackendError, match="within 2 s"):
        NativeBackend(timeout=2).connect()


@pytest.mark.parametrize("serial, native_id, kind", [
    ("3348373D3432", 0x3348373D3432, "native"),
    ("3348373D3432", 0xAAAABBBBCCCC, "serial"),
    ("", 0xAAAABBBBCCCC, "serial"),
])
def test_auto_firmware_workaround_keeps_the_same_controller(monkeypatch, serial, native_id, kind):
    from actuator_bench import acquisition
    from actuator_bench.backends.serial_backend import SerialBackend
    from actuator_bench.backends.sim_serial import SimulatedSerialPort
    from actuator_bench.backends.simulator import ManualClock, SimulatedODrive

    sim = SimulatedODrive(clock=ManualClock())
    sim.FW = (0, 5, 3)
    port = SimulatedSerialPort(sim)
    backend = SerialBackend("TEST", opener=lambda _: port)
    searches = []

    def find_any(**kwargs):
        searches.append(kwargs.get("serial_number"))
        return SimpleNamespace(serial_number=native_id)

    install_odrive_stub(monkeypatch, find_any)
    monkeypatch.setattr(acquisition, "odrive_library_version", lambda: "0.6")
    monkeypatch.setattr(acquisition, "SerialBackend", lambda: backend)
    monkeypatch.setattr(backend, "_read_identity", lambda: {"serial": serial})
    chosen, _ = acquisition.open_backend(acquisition.ConnectRequest(mode="auto"))
    assert chosen.kind == kind
    assert searches == ([serial] if serial else [])
    assert port.is_open == (kind == "serial")
    assert sum(line.startswith("r fw_version_major") for line in port.received_lines) == 1
    chosen.close()
