import pytest

from actuator_bench.odrive_api import AxisPaths, AxisState, decode_errors, state_label


def test_decode_known_flags():
    flags = decode_errors("axis", 0x800 | 0x40)
    assert [f.name for f in flags] == ["MOTOR_FAILED", "WATCHDOG_TIMER_EXPIRED"]
    assert all(f.explanation for f in flags)


def test_decode_unknown_bits_and_zero():
    assert decode_errors("motor", 0) == []
    assert decode_errors("motor", None) == []
    flags = decode_errors("controller", 0x1 | 0x10000)
    assert [f.name for f in flags] == ["OVERSPEED", "UNKNOWN_0x10000"]


def test_large_motor_error_bits():
    flags = decode_errors("motor", 0x800000000)
    assert flags[0].name == "UNBALANCED_PHASES"


def test_axis_paths():
    p = AxisPaths(1)
    assert p.iq_measured == "axis1.motor.current_control.Iq_measured"
    assert p.pos_estimate == "axis1.encoder.pos_estimate"
    assert p.torque_constant == "axis1.motor.config.torque_constant"
    assert p.fast[0] == p.iq_measured
    assert set(p.error_registers) == {"axis", "motor", "encoder", "controller"}
    with pytest.raises(ValueError):
        AxisPaths(2)


def test_state_labels():
    assert "Closed loop" in state_label(AxisState.CLOSED_LOOP_CONTROL)
    assert state_label(None) == "Unknown"
    assert state_label(99) == "State 99"


class _Legacy051Backend:
    """Minimal fake ODrive 0.5.1 / MKS XDrive Mini backend with direction=-1 and legacy paths."""

    kind = "serial"
    description = "fake-0.5.1"

    def __init__(self):
        self.props = {
            "fw_version_major": 0, "fw_version_minor": 0, "fw_version_revision": 0,
            "hw_version_major": 3, "hw_version_minor": 6, "hw_version_variant": 56,
            "vbus_voltage": 48.0, "ibus": 0.5,
            "axis0.current_state": 1,
            "axis0.error": 0, "axis0.motor.error": 0, "axis0.encoder.error": 0, "axis0.controller.error": 0,
            "axis0.motor.is_calibrated": 1, "axis0.encoder.is_ready": 1,
            "axis0.motor.config.torque_constant": 0.09189,
            "axis0.motor.config.current_lim": 30.0,
            "axis0.motor.config.torque_lim": float("inf"),
            "axis0.motor.config.direction": -1,
            "axis0.fet_thermistor.temperature": 36.5,
            "axis0.motor_thermistor.config.enabled": 1,
            "axis0.motor_thermistor.temperature": 41.2,
            "axis0.controller.config.vel_limit": 60.0,
            "axis0.controller.config.vel_gain": 0.1667,
            "axis0.controller.config.control_mode": 3,
            "axis0.controller.config.input_mode": 1,
            "axis0.controller.config.enable_current_mode_vel_limit": 1,
            "axis0.config.enable_watchdog": 0,
            "axis0.config.watchdog_timeout": 0.0,
            "axis0.motor.current_control.Iq_measured": -2.5,
            "axis0.motor.current_control.Iq_setpoint": -2.4,
            "axis0.encoder.pos_estimate": 1.25,
            "axis0.encoder.vel_estimate": 3.0,
            "axis0.controller.input_pos": 0.0,
            "axis0.controller.input_vel": 0.0,
            "axis0.controller.input_torque": 0.0,
            "axis0.requested_state": 1,
        }
        self.writes = []

    def connect(self): pass
    def close(self): pass
    def identity(self): return {"hardware": "3.6-56V", "firmware": "0.0.0", "serial": "TEST051"}
    def read(self, path): return self.props[path]
    def read_many(self, paths): return [self.props.get(p) for p in paths]
    def write(self, path, value):
        if path not in self.props:
            from actuator_bench.backends.base import PropertyUnavailable
            raise PropertyUnavailable(path, "not in 0.5.1")
        self.props[path] = value
        self.writes.append((path, value))
        if path == "axis0.requested_state":
            self.props["axis0.current_state"] = int(value)
    def call(self, path): pass


def test_odrive_051_mks_compat_direction_and_legacy_paths():
    from actuator_bench.control import ControlMode
    from actuator_bench.controllers.odrive import ODriveAxis

    backend = _Legacy051Backend()
    dev = ODriveAxis(backend, axis=0)
    dev.read_info()
    dev.readiness()
    dev.remember_config()

    # motor.config.direction = -1 must flip raw electrical Iq into mechanical sign
    fast = dev.read_fast()
    assert fast.iq == pytest.approx(2.5)
    assert fast.iq_set == pytest.approx(2.4)

    # Legacy axis0.fet_thermistor / motor_thermistor paths must be read cleanly
    slow = dev.read_slow()
    assert slow.fet_temp == pytest.approx(36.5)
    assert slow.motor_temp == pytest.approx(41.2)

    # Legacy enable_current_mode_vel_limit must be toggled on arm and restored on disconnect
    dev.arm(ControlMode.TORQUE, vel_limit=40.0, current_lim=10.0, torque_mode_vel_limit=False)
    assert backend.props["axis0.controller.config.enable_current_mode_vel_limit"] is False
    dev.restore_config()
    assert backend.props["axis0.controller.config.enable_current_mode_vel_limit"] == 1

