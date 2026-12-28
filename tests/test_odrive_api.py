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


@pytest.mark.parametrize("reading", [1.5, float("nan"), float("inf"), -1])
def test_invalid_register_cannot_hide_a_fault_or_hang_decoding(reading):
    from actuator_bench.backends.base import BackendError

    with pytest.raises(BackendError):
        decode_errors("axis", reading)


@pytest.mark.parametrize("path", ["axis0.motor.is_calibrated", "axis0.encoder.is_ready"])
@pytest.mark.parametrize("value", [False, -1, float("nan")])
def test_changed_readiness_prevents_arming_before_writes(path, value):
    from actuator_bench.control import ControlMode
    from actuator_bench.controllers.odrive import ODriveAxis
    from actuator_bench.device import ArmError

    backend = _Legacy051Backend()
    dev = ODriveAxis(backend)
    assert dev.readiness().can_arm
    backend.props[path] = value
    assert not dev.readiness().can_arm
    with pytest.raises(ArmError):
        dev.arm(ControlMode.TORQUE, vel_limit=2.0, current_lim=1.0)
    assert not backend.writes


def test_invalid_motor_constants_are_unavailable_instead_of_becoming_measurements():
    from actuator_bench.controllers.odrive import ODriveAxis

    backend = _Legacy051Backend()
    dev = ODriveAxis(backend)
    for value in (-1.0, float("nan"), float("inf")):
        backend.props.update({"axis0.motor.config." + key: value
                              for key in ("pole_pairs", "phase_resistance", "phase_inductance")})
        parameters = dev.motor_parameters()
        assert parameters.phase_resistance is parameters.phase_inductance is parameters.pole_pairs is None
        assert not parameters.resistance_measured
    backend.props["axis0.motor.config.pole_pairs"] = 6.7
    assert dev.motor_parameters().pole_pairs is None


@pytest.mark.parametrize("path", [
    "axis0.controller.config.vel_limit", "axis0.motor.config.torque_lim",
    "axis0.controller.config.control_mode", "axis0.config.watchdog_timeout",
    "axis0.config.enable_watchdog", "axis0.controller.input_torque",
])
def test_unconfirmed_settings_prevent_enable(path):
    from actuator_bench.backends.base import BackendError
    from actuator_bench.control import ControlMode
    from actuator_bench.controllers.odrive import ODriveAxis

    backend = _Legacy051Backend()
    backend.props["axis0.controller.input_torque"] = 0.8
    dev = ODriveAxis(backend)
    dev.readiness()
    dev.remember_config()
    write = backend.write
    backend.write = lambda key, value: None if key == path else write(key, value)
    with pytest.raises(BackendError, match=path):
        dev.arm(ControlMode.TORQUE, vel_limit=2, current_lim=2, watchdog_timeout=0.5)
    assert ("axis0.requested_state", 8) not in backend.writes


def test_abort_before_enable_does_not_request_closed_loop():
    from actuator_bench.control import ControlMode
    from actuator_bench.controllers.odrive import ODriveAxis
    from actuator_bench.device import ArmError

    backend = _Legacy051Backend()
    dev = ODriveAxis(backend)
    dev.readiness()
    with pytest.raises(ArmError, match="Stopped"):
        dev.arm(ControlMode.TORQUE, vel_limit=2, current_lim=2, should_abort=lambda: True)
    assert ("axis0.requested_state", 8) not in backend.writes


def test_keep_existing_tighter_torque_limit():
    from actuator_bench.controllers.odrive import ODriveAxis

    backend = _Legacy051Backend()
    backend.props["axis0.motor.config.torque_lim"] = 0.05
    dev = ODriveAxis(backend)
    dev.readiness()
    dev.remember_config()
    dev.set_limits(vel_limit=10, current_lim=5)
    assert backend.props["axis0.motor.config.torque_lim"] == 0.05


@pytest.mark.parametrize("timeout", [-1.0, float("inf"), float("nan")])
def test_invalid_watchdog_timeout_is_never_written(timeout):
    from actuator_bench.backends.base import BackendError
    from actuator_bench.controllers.odrive import ODriveAxis

    backend = _Legacy051Backend()
    dev = ODriveAxis(backend)
    with pytest.raises(BackendError, match="watchdog"):
        dev.enable_watchdog(timeout)
    assert not backend.writes and not dev.watchdog_on


def test_rejected_torque_constant_does_not_change_current_scaling():
    from actuator_bench.backends.base import BackendError
    from actuator_bench.controllers.odrive import ODriveAxis

    backend = _Legacy051Backend()
    dev = ODriveAxis(backend)
    old = dev.readiness().kt_device
    backend.write = lambda key, value: None
    with pytest.raises(BackendError, match="torque_constant"):
        dev.apply_torque_constant(0.12)
    assert dev.kt_device == old


@pytest.mark.parametrize("kt", [None, 0, -0.05, float("nan")])
def test_invalid_controller_constant_cannot_be_replaced_by_nominal_kt(kt):
    from actuator_bench.backends.base import BackendError
    from actuator_bench.controllers.odrive import ODriveAxis

    backend = _Legacy051Backend()
    backend.props["axis0.motor.config.torque_constant"] = kt
    dev = ODriveAxis(backend)
    assert not dev.readiness().can_arm
    with pytest.raises(BackendError, match="torque_constant"):
        dev.set_limits(vel_limit=2, current_lim=2)


@pytest.mark.parametrize("key", ["iq", "pos", "vel"])
def test_invalid_motor_feedback_is_rejected(key):
    from actuator_bench.backends.base import BackendError
    from actuator_bench.device import FastReading

    values = {"iq": 1, "iq_set": 0, "pos": 0, "vel": 0}
    values[key] = float("nan")
    with pytest.raises(BackendError):
        FastReading(**values)


@pytest.mark.parametrize("key", ["enable_overspeed_error", "enable_vel_limit"])
def test_explicitly_disabled_velocity_protection_blocks_arm(key):
    from actuator_bench.control import ControlMode
    from actuator_bench.controllers.odrive import ODriveAxis
    from actuator_bench.device import ArmError

    backend = _Legacy051Backend()
    backend.props["axis0.controller.config." + key] = 0
    dev = ODriveAxis(backend)
    dev.readiness()
    with pytest.raises(ArmError, match=key):
        dev.arm(ControlMode.POSITION, vel_limit=2, current_lim=2)
    assert ("axis0.requested_state", 8) not in backend.writes


def test_direction_change_after_calibration_updates_measured_current():
    from actuator_bench.controllers.odrive import ODriveAxis

    backend = _Legacy051Backend()
    dev = ODriveAxis(backend)
    dev.readiness()
    assert dev.read_fast().iq > 0
    backend.props["axis0.motor.config.direction"] = 1
    dev.readiness()
    assert dev.read_fast().iq < 0


def test_incomplete_limit_readback_is_a_failure(monkeypatch):
    from actuator_bench.backends.base import BackendError
    from actuator_bench.controllers.odrive import ODriveAxis

    backend = _Legacy051Backend()
    dev = ODriveAxis(backend)
    dev.readiness()
    read = backend.read_many
    monkeypatch.setattr(backend, "read_many", lambda paths: read(paths)[:-1])
    with pytest.raises(BackendError):
        dev.set_limits(vel_limit=2, current_lim=2)


def test_unknown_kt_after_lost_write_reply_prevents_stale_scaling(monkeypatch):
    from actuator_bench.backends.base import BackendError
    from actuator_bench.controllers.odrive import ODriveAxis

    backend = _Legacy051Backend()
    dev = ODriveAxis(backend)
    dev.readiness()

    def drop(_paths):
        raise BackendError("no readback")

    with monkeypatch.context() as patch:
        patch.setattr(backend, "read_many", drop)
        with pytest.raises(BackendError):
            dev.apply_torque_constant(.002)
    with pytest.raises(BackendError, match="torque_constant"):
        dev.set_current(2)
    dev.readiness()
    dev.set_current(2)
    assert backend.props["axis0.controller.input_torque"] == pytest.approx(.004)


def test_external_kt_change_cannot_bypass_current_limit():
    from actuator_bench.control import ControlMode
    from actuator_bench.controllers.odrive import ODriveAxis

    backend = _Legacy051Backend()
    dev = ODriveAxis(backend)
    dev.readiness()
    dev.remember_config()
    backend.props["axis0.motor.config.torque_constant"] = .02
    dev.arm(ControlMode.TORQUE, vel_limit=10, current_lim=3)
    assert backend.props["axis0.motor.config.torque_lim"] == pytest.approx(.06)
