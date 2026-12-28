"""End-to-end: worker + device layer + procedures against the simulated ODrive."""

import math

import numpy as np
import pytest

from actuator_bench.backends.base import BackendError
from actuator_bench.backends.serial_backend import SerialBackend
from actuator_bench.backends.sim_serial import SimulatedSerialPort
from actuator_bench.backends.simulator import SimActuator
from actuator_bench.calibration import fit_calibration
from actuator_bench.odrive_api import AxisState, ControlMode
from actuator_bench.procedures import (
    CalibrationSweep,
    CalibrationSweepParams,
    HoldTest,
    HoldTestParams,
    StallTest,
    StallTestParams,
)
from actuator_bench.samples import Limits


def serial_backend(sim):
    backend = SerialBackend("FAKE", opener=lambda _d: SimulatedSerialPort(sim), timeout=0.05)
    backend.sim = sim
    return backend


def test_connect_reports_device_and_readiness(rig_factory):
    rig = rig_factory()
    status = rig.listener.connection[-1]
    assert status.info.firmware == "0.5.6"
    assert status.info.firmware_supported
    assert status.readiness.can_arm
    assert status.readiness.kt_device == pytest.approx(0.0827)
    assert status.info.board.startswith("ODrive 3.6")
    rig.run(0.5)
    assert len(rig.listener.column("t")) >= 45
    assert abs(rig.listener.column("torque_out").mean()) < 0.05
    assert rig.listener.slow[-1].vbus == pytest.approx(24.0, abs=0.5)


@pytest.mark.parametrize("backend_factory", [None, serial_backend], ids=["direct", "serial-protocol"])
def test_stall_test_reaches_target_against_fixed_object(rig_factory, backend_factory):
    rig = rig_factory(actuator=SimActuator(scenario="wall", wall_angle_deg=4.0), backend_factory=backend_factory)
    test = StallTest(StallTestParams(target_torque_out=3.0, ramp_time_s=1.0, hold_time_s=0.5, ramp_down_time_s=0.2))
    status = rig.run_procedure(test)
    assert status.success, status.message
    result = status.result
    assert result["peak_abs_torque_Nm"] == pytest.approx(3.0, rel=0.05)
    assert result["hold_mean_torque_Nm"] == pytest.approx(3.0, rel=0.03)
    assert result["max_movement_deg"] == pytest.approx(4.0, abs=0.5)
    assert not rig.worker.armed
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE
    # Settings changed for the test are restored when disconnecting.
    rig.worker.disconnect()
    rig.worker.step()
    assert rig.sim.read("axis0.controller.config.vel_limit") == 2.0
    assert math.isinf(rig.sim.read("axis0.motor.config.torque_lim"))
    assert rig.sim.read("axis0.controller.config.control_mode") == ControlMode.POSITION
    assert rig.sim.read("axis0.config.enable_watchdog") is False


def test_stall_test_aborts_when_arm_is_not_blocked(rig_factory):
    rig = rig_factory(actuator=SimActuator(scenario="free"))
    status = rig.run_procedure(StallTest(StallTestParams(target_torque_out=2.0, ramp_time_s=1.0)))
    assert not status.success
    assert "isn't blocked" in status.message
    assert not rig.worker.armed
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE


def test_stall_test_refuses_target_above_current_limit(rig_factory):
    rig = rig_factory(limits=Limits(max_current=2.0, max_motor_speed=2.0))
    status = rig.run_procedure(StallTest(StallTestParams(target_torque_out=5.0)))
    assert not status.success
    assert "current limit" in status.message
    assert not rig.worker.armed


def test_hold_test_measures_holding_torque_of_hanging_weight(rig_factory):
    actuator = SimActuator(scenario="lever", mass_kg=0.0, arm_mass_kg=0.0, arm_length_m=0.3)
    rig = rig_factory(actuator=actuator)
    test = HoldTest(HoldTestParams(max_torque_out=6.0, duration_s=3.0, max_deflection_deg=20))
    rig.worker.start_procedure(test)
    rig.worker.step()
    rig.run(0.5)
    rig.sim.update_actuator(mass_kg=1.0)  # hang 1 kg on the arm while it is held
    rig.run(2.6)
    status = test.status
    assert status.success, status.message
    gravity = 1.0 * 9.80665 * 0.3
    # The estimate uses the nominal Kt and 100 % efficiency, the "real" actuator differs by 0.945x.
    expected_estimate = gravity / rig.sim.actuator.true_k_out * rig.model.k_out
    # Steady holding torque matches the load (within friction); catching the weight adds a short peak.
    friction = rig.sim.actuator.coulomb_friction / rig.sim.actuator.true_k_out * rig.model.k_out
    assert status.result["steady_torque_Nm"] == pytest.approx(expected_estimate, abs=friction + 0.05)
    assert expected_estimate * 0.9 < status.result["peak_abs_Nm"] < expected_estimate * 1.6
    assert status.result["max_deflection_deg"] < 10


def test_weight_calibration_recovers_true_output_constant(rig_factory):
    actuator = SimActuator(scenario="lever", mass_kg=0.0, arm_length_m=0.3)
    rig = rig_factory(actuator=actuator)
    points = []
    for mass in (0.0, 0.5, 1.0):
        rig.worker.configure_simulator(mass_kg=mass)
        sweep = CalibrationSweep(CalibrationSweepParams(mass_kg=mass, arm_length_m=0.3, horizontal_pos=0.0, cycles=2))
        status = rig.run_procedure(sweep)
        assert status.success, status.message
        assert rig.worker.armed  # keeps holding the arm between weights
        points.append(status.result["point"])
    fit = fit_calibration(points)
    assert fit.k_out_nm_per_a == pytest.approx(actuator.true_k_out, rel=0.02)
    assert fit.r_squared > 0.999
    # friction shows up as the up/down difference and is cancelled in the fit
    assert points[-1].iq_friction_a == pytest.approx(actuator.coulomb_friction / actuator.true_k_out, rel=0.3)


def test_manual_torque_mode_and_emergency_stop(rig_factory):
    rig = rig_factory(actuator=SimActuator(scenario="locked"))
    rig.worker.arm(ControlMode.TORQUE)
    rig.worker.set_output_torque(1.0)
    rig.run(1.0)
    assert rig.worker.armed
    assert rig.sim.read("axis0.config.enable_watchdog") is True
    torque = rig.listener.column("torque_out")[-60:].mean()
    cap = rig.model.output_torque(3.0 * 0.16 / 0.0827)  # standstill cap of the torque-mode speed limiter
    assert torque == pytest.approx(min(1.0, cap), rel=0.05)
    rig.worker.estop()
    rig.run(0.05)
    assert not rig.worker.armed
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE
    assert any("STOP" in text for _, text in rig.listener.messages)


def test_manual_setpoints_are_clamped_to_limits(rig_factory):
    rig = rig_factory(actuator=SimActuator(scenario="locked"), limits=Limits(max_current=5.0, max_motor_speed=50.0))
    rig.worker.arm(ControlMode.TORQUE)
    rig.worker.set_output_torque(100.0)
    rig.run(0.3)
    assert rig.sim.read("axis0.motor.current_control.Iq_setpoint") == pytest.approx(5.0, rel=0.01)


@pytest.mark.parametrize("pending", ["arm", "test", "calibration"])
def test_stop_cancels_queued_motion_but_keeps_settings_and_future_commands(rig_factory, pending):
    rig = rig_factory(actuator=SimActuator(scenario="free"))
    worker = rig.worker
    worker.set_limits(Limits(max_current=2.0, max_motor_speed=1.0))
    if pending == "arm":
        worker.arm(ControlMode.TORQUE)
        worker.set_output_torque(1.0)
    elif pending == "test":
        test = HoldTest(HoldTestParams(max_torque_out=1.0))
        worker.start_procedure(test)
    else:
        worker.start_motor_calibration()
    worker.estop()
    rig.run(0.05)
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE
    assert not worker.armed
    assert not any(armed for armed, _ in rig.listener.armed)
    if pending == "test":
        assert test.status.done and not test.status.success
    worker.arm(ControlMode.POSITION)
    rig.run(0.05)
    assert worker.armed
    assert rig.sim.read("axis0.controller.config.vel_limit") == 1.0


def test_stop_during_sample_prevents_next_procedure_command(rig_factory, monkeypatch):
    rig = rig_factory(actuator=SimActuator(scenario="locked"))
    test = StallTest(StallTestParams(target_torque_out=2.0))
    rig.worker.start_procedure(test)
    rig.run(0.1)
    read = rig.backend.read_many

    def read_then_stop(paths):
        result = read(paths)
        rig.worker.estop()
        return result

    monkeypatch.setattr(rig.backend, "read_many", read_then_stop)
    count = len(test.series["t"])
    rig.run(0.01)
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE
    assert test.status.done and not test.status.success
    assert len(test.series["t"]) == count


def test_stopping_queued_test_cancels_enable(rig_factory):
    rig = rig_factory()
    test = HoldTest(HoldTestParams(max_torque_out=1))
    rig.worker.start_procedure(test)
    rig.worker.stop_procedure()
    rig.worker.step()
    assert test.status.done and not test.status.success
    assert not any(armed for armed, _ in rig.listener.armed)


@pytest.mark.parametrize("stop", ["disarm", "disconnect", "stop_procedure"])
def test_cancel_during_motor_parameter_read_never_enables_motor(rig_factory, monkeypatch, stop):
    from actuator_bench.model_tests import SpeedTest, SpeedTestParams

    rig = rig_factory()
    dev = rig.worker._dev
    read = dev.motor_parameters

    def read_then_stop():
        result = read()
        getattr(rig.worker, stop)()
        return result

    monkeypatch.setattr(dev, "motor_parameters", read_then_stop)
    test = SpeedTest(SpeedTestParams())
    rig.worker.start_procedure(test)
    rig.worker.step()
    assert test.status.done and not test.status.success
    assert not any(armed for armed, _ in rig.listener.armed)


def test_cancel_at_enable_and_failed_stop_do_not_keep_feeding_watchdog(rig_factory, monkeypatch):
    rig = rig_factory()
    dev = rig.worker._dev
    arm = dev.arm

    def enable_then_cancel(*args, **kwargs):
        arm(*args, **kwargs)
        rig.worker.disarm()

    def reject_disarm():
        raise BackendError("no reply to disable")

    monkeypatch.setattr(dev, "arm", enable_then_cancel)
    monkeypatch.setattr(dev, "disarm", reject_disarm)
    rig.worker.arm(ControlMode.TORQUE)
    rig.run(1.5)
    assert rig.listener.connection[-1].stop_failed
    assert not rig.worker.connected
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE


def test_internal_failure_while_starting_test_reports_terminal_status(rig_factory):
    from actuator_bench.procedures import Procedure

    class BrokenTest(Procedure):
        def start(self, ctx, sample):
            ctx.arm(ControlMode.POSITION)
            raise ValueError("unexpected test data")

    rig = rig_factory()
    rig.worker.start_procedure(BrokenTest())
    rig.worker.step()
    assert rig.listener.procedures[-1].done and not rig.listener.procedures[-1].success
    assert not rig.worker.armed
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE


def test_missing_gain_does_not_disable_odrive_torque_speed_limiter(rig_factory):
    rig = rig_factory(actuator=SimActuator(scenario="locked"))
    rig.worker.readiness.speed_limiter_gain = None
    rig.worker.start_procedure(StallTest(StallTestParams(target_torque_out=1.0)))
    rig.worker.step()
    assert rig.sim.read("axis0.controller.config.enable_torque_mode_vel_limit")


def test_disconnect_stops_an_active_motor_calibration(rig_factory):
    rig = rig_factory(actuator=SimActuator(scenario="free"))
    rig.worker.start_motor_calibration()
    rig.run(0.01)  # before the worker next polls the slow state
    assert rig.sim.read("axis0.current_state") == AxisState.FULL_CALIBRATION_SEQUENCE
    rig.worker.disconnect()
    rig.run(0.01)
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE


@pytest.mark.parametrize("lost", [True, False])
def test_calibration_request_can_arrive_before_its_write_fails(rig_factory, monkeypatch, lost):
    from actuator_bench.backends.base import ConnectionLost

    rig = rig_factory()
    write = rig.backend.write

    def late_error(path, value):
        write(path, value)
        if path == "axis0.requested_state" and value == AxisState.FULL_CALIBRATION_SEQUENCE:
            raise (ConnectionLost if lost else BackendError)("reply lost")

    monkeypatch.setattr(rig.backend, "write", late_error)
    rig.worker.start_motor_calibration()
    rig.worker.step()
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE
    assert rig.worker.connected != lost


def test_disconnect_warns_if_odrive_rejects_restoring_infinite_limit(rig_factory, monkeypatch):
    rig = rig_factory()
    rig.worker.arm(ControlMode.TORQUE)
    rig.worker.step()
    path = "axis0.motor.config.torque_lim"
    limited = rig.sim.read(path)
    write = rig.backend.write

    def ignore_infinity(key, value):
        if key != path or not math.isinf(value):
            write(key, value)

    monkeypatch.setattr(rig.backend, "write", ignore_infinity)
    rig.worker.disconnect()
    rig.worker.step()
    assert rig.sim.read(path) == limited
    assert not rig.worker.connected
    assert any(level == "warning" and path in message for level, message in rig.listener.messages)


def test_procedure_with_no_parameters_still_runs(rig_factory):
    from actuator_bench.procedures import Procedure

    class ReadOnly(Procedure):
        def start(self, ctx, sample):
            pass

        def update(self, ctx, sample):
            self.finish(True, "done")

    assert rig_factory().run_procedure(ReadOnly()).success


def test_changing_to_position_holds_the_present_angle_not_an_old_command(rig_factory):
    rig = rig_factory(actuator=SimActuator(scenario="free"))
    rig.sim.turn_output_by_hand(0.5)
    rig.run(0.1)
    rig.worker.arm(ControlMode.TORQUE)
    rig.run(0.1)
    rig.worker.change_mode(ControlMode.POSITION)
    rig.run(0.02)
    assert rig.sim.read("axis0.controller.input_pos") == pytest.approx(4.5)


def test_reentering_speed_mode_discards_previous_ramp(rig_factory):
    rig = rig_factory(actuator=SimActuator(scenario="free"))
    rig.worker.arm(ControlMode.VELOCITY)
    rig.worker.set_output_speed(15)
    rig.run(0.1)
    assert rig.sim.read("axis0.controller.input_vel") > 0
    rig.worker.change_mode(ControlMode.TORQUE)
    rig.run(0.1)
    rig.worker.change_mode(ControlMode.VELOCITY)
    rig.run(0.1)
    assert rig.sim.read("axis0.controller.input_vel") == 0


@pytest.mark.parametrize("dt", [0.01, 0.05])
def test_manual_position_stops_at_target_instead_of_oscillating(rig_factory, dt):
    rig = rig_factory(actuator=SimActuator(scenario="free"), dt=dt)
    rig.worker.arm(ControlMode.POSITION)
    rig.worker.set_output_angle(4)
    rig.run(1.0)
    for _ in range(4):
        rig.run(dt)
        assert rig.sim.read("axis0.controller.input_pos") == pytest.approx(0.1)


def test_stopping_sweep_holds_last_target_without_velocity_feedforward(rig_factory):
    rig = rig_factory(actuator=SimActuator(scenario="free"))
    sweep = CalibrationSweep(CalibrationSweepParams(mass_kg=0.0, arm_length_m=0.3, horizontal_pos=0.0))
    rig.worker.start_procedure(sweep)
    rig.run(0.5)
    position = rig.sim.read("axis0.controller.input_pos")
    assert rig.sim.read("axis0.controller.input_vel") > 0
    rig.worker.stop_procedure()
    rig.run(0.1)
    assert rig.worker.armed
    assert rig.sim.read("axis0.controller.input_vel") == 0
    assert rig.sim.read("axis0.controller.input_pos") == pytest.approx(position)
    rig.worker.jog(1)
    rig.run(0.5)
    assert rig.sim.read("axis0.controller.input_pos") == pytest.approx(position + 0.025)


def test_watchdog_stops_motor_if_app_freezes(rig_factory):
    rig = rig_factory(actuator=SimActuator(scenario="locked"))
    rig.worker.arm(ControlMode.TORQUE)
    rig.run(0.2)
    rig.clock.advance(2.0)  # the app stops talking for 2 s
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE
    rig.run(0.5)
    assert not rig.worker.armed
    assert any("WATCHDOG_TIMER_EXPIRED" in text for _, text in rig.listener.messages)


def test_arming_with_errors_is_refused(rig_factory):
    rig = rig_factory()
    rig.sim.inject_error(0, "motor", 0x8)
    rig.worker.arm(ControlMode.POSITION)
    rig.worker.step()
    assert not rig.worker.armed
    assert any("DRV_FAULT" in text for _, text in rig.listener.messages)
    rig.worker.clear_errors()
    rig.worker.step()
    assert rig.listener.readiness[-1].can_arm


def test_snapshot_contains_config(rig_factory):
    rig = rig_factory()
    rig.worker.request_snapshot()
    rig.worker.step()
    snap = rig.listener.snapshots[-1]
    assert snap["connected"]
    assert snap["config"]["axis0.motor.config.torque_constant"] == pytest.approx(0.0827)
    assert snap["info"]["firmware"] == "0.5.6"


def test_connection_loss_is_reported(rig_factory):
    rig = rig_factory(backend_factory=serial_backend)
    rig.backend._ser.close()
    rig.run(0.2)
    assert rig.listener.connection[-1].state == "disconnected"
    assert "Connection lost" in rig.listener.connection[-1].message
    assert not rig.worker.connected


def test_unconfirmed_stop_leaves_watchdog_armed_and_reports_loss(rig_factory, monkeypatch):
    rig = rig_factory(actuator=SimActuator(scenario="locked"))
    rig.worker.arm(ControlMode.TORQUE)
    rig.run(0.1)
    write = rig.backend.write

    def miss_idle(path, value):
        if path != "axis0.requested_state":  # emulate a silent ASCII write rejection
            write(path, value)

    monkeypatch.setattr(rig.backend, "write", miss_idle)
    rig.worker.estop()
    rig.run(0.1)
    assert rig.sim.read("axis0.config.enable_watchdog")
    assert not rig.worker.connected
    assert "not confirmed" in rig.listener.connection[-1].message.lower()
    rig.clock.advance(2)
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE


def test_reconnect_does_not_hide_a_failed_stop(rig_factory, monkeypatch):
    from actuator_bench.acquisition import ConnectRequest

    rig = rig_factory()
    rig.worker.arm(ControlMode.TORQUE)
    rig.worker.step()
    monkeypatch.setattr(rig.worker._dev, "estop", lambda: False)
    rig.worker.connect(ConnectRequest(mode="simulator"))
    rig.worker.step()
    assert not rig.worker.connected
    assert rig.listener.connection[-1].stop_failed


def test_failed_manual_command_aborts_instead_of_keeping_last_torque(rig_factory, monkeypatch):
    rig = rig_factory(actuator=SimActuator(scenario="locked"))
    rig.worker.arm(ControlMode.TORQUE)
    rig.worker.set_output_torque(1.0)
    rig.run(0.1)
    write = rig.backend.write

    def miss_setpoint(path, value):
        if path == "axis0.controller.input_torque" and value:
            raise BackendError("command rejected")
        write(path, value)

    monkeypatch.setattr(rig.backend, "write", miss_setpoint)
    rig.worker.set_output_torque(0.5)
    rig.run(0.01)
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE
    assert not rig.worker.armed


def test_partial_arm_lost_reply_switches_off_and_finishes_test(rig_factory, monkeypatch):
    rig = rig_factory(actuator=SimActuator(scenario="locked"))
    write = rig.backend.write

    def lose_reply(path, value):
        write(path, value)
        if path == "axis0.requested_state" and value == AxisState.CLOSED_LOOP_CONTROL:
            raise BackendError("no reply")

    monkeypatch.setattr(rig.backend, "write", lose_reply)
    test = HoldTest(HoldTestParams(max_torque_out=1.0))
    rig.worker.start_procedure(test)
    rig.run(0.1)
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE
    assert test.status.done and not test.status.success
    assert rig.listener.procedures[-1].done


def test_disconnect_flushes_pending_samples_before_connection_event(rig_factory):
    rig = rig_factory()
    rig.run(0.02)
    rig.worker.disconnect()
    rig.worker.step()
    assert list(rig.listener.column("t")) == pytest.approx([0.0, 0.01, 0.02])


def test_sample_rate_is_measured(rig_factory):
    rig = rig_factory()
    rig.run(2.5)
    assert rig.listener.slow[-1].sample_rate_hz == pytest.approx(100, rel=0.05)
    t = rig.listener.column("t")
    assert np.all(np.diff(t) > 0)


def test_arm_time_does_not_count_toward_torque_ramp(rig_factory, monkeypatch):
    rig = rig_factory(actuator=SimActuator(scenario="locked"))
    write = rig.backend.write

    def slow_arm(path, value):
        if path == "axis0.requested_state" and value == 8:
            rig.clock.advance(0.45)
        write(path, value)

    monkeypatch.setattr(rig.backend, "write", slow_arm)
    test = StallTest(StallTestParams(target_torque_out=1.0, ramp_time_s=0.5))
    rig.worker.start_procedure(test)
    rig.worker.step()
    assert test.series["t"][0] == pytest.approx(0)
    assert rig.sim.read("axis0.controller.input_torque") == 0
    rig.run(0.1)
    assert 0 < rig.sim.read("axis0.controller.input_torque") < 0.05


def test_hold_starts_from_current_position_after_output_moved_between_samples(rig_factory):
    rig = rig_factory(actuator=SimActuator(scenario="free"))
    rig.sim.turn_output_by_hand(0.25)
    test = HoldTest(HoldTestParams(max_torque_out=1.0, duration_s=0.2))
    status = rig.run_procedure(test)
    assert status.success, status.message
    assert status.result["max_deflection_deg"] < 1.0


@pytest.mark.parametrize("mode,command", [
    (ControlMode.TORQUE, "set_output_torque"), (ControlMode.VELOCITY, "set_output_speed"),
    (ControlMode.POSITION, "set_output_angle"), (ControlMode.POSITION, "jog"),
])
def test_invalid_setpoint_does_not_turn_into_a_maximum_command(rig_factory, mode, command):
    rig = rig_factory(actuator=SimActuator(scenario="locked"))
    rig.worker.arm(mode)
    rig.run(0.01)
    getattr(rig.worker, command)(math.nan)
    rig.run(0.02)
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE
    assert not rig.worker.armed


def test_lost_feedback_during_motion_does_not_wait_ten_timeouts(rig_factory, monkeypatch):
    rig = rig_factory(actuator=SimActuator(scenario="locked"))
    rig.worker.arm(ControlMode.TORQUE)
    rig.worker.set_output_torque(1)
    rig.run(0.02)
    read = rig.backend.read_many

    def bad_read(paths):
        if "axis0.encoder.vel_estimate" in paths:
            raise BackendError("bad feedback")
        return read(paths)

    monkeypatch.setattr(rig.backend, "read_many", bad_read)
    rig.worker.step()
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE
    assert not rig.worker.armed


def test_fault_in_active_state_finishes_test_and_stops_motor(rig_factory, monkeypatch):
    rig = rig_factory(actuator=SimActuator(scenario="locked"))
    test = HoldTest(HoldTestParams(max_torque_out=1.0))
    rig.worker.start_procedure(test)
    rig.run(0.1)
    read = rig.backend.read_many

    def fault_while_active(paths):
        values = read(paths)
        if "axis0.motor.error" in paths:
            values[paths.index("axis0.motor.error")] = 0x8
        return values

    monkeypatch.setattr(rig.backend, "read_many", fault_while_active)
    rig.run(0.15)
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE
    assert test.status.done and not test.status.success
    assert "DRV_FAULT" in test.status.message


def test_calibration_write_failure_does_not_hold_a_stale_target(rig_factory, monkeypatch):
    rig = rig_factory(actuator=SimActuator(scenario="lever"))
    test = CalibrationSweep(CalibrationSweepParams(mass_kg=0.0, arm_length_m=0.3, horizontal_pos=0))
    rig.worker.start_procedure(test)
    rig.run(0.1)
    write = rig.backend.write

    def fail_position(path, value):
        if path == "axis0.controller.input_pos":
            raise BackendError("position rejected")
        write(path, value)

    monkeypatch.setattr(rig.backend, "write", fail_position)
    rig.run(0.02)
    assert test.status.done and not test.status.success
    assert "position rejected" in rig.listener.procedures[-1].message
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE


def test_manual_ramp_write_failure_requests_stop(rig_factory, monkeypatch):
    rig = rig_factory(actuator=SimActuator(scenario="locked"))
    rig.worker.arm(ControlMode.VELOCITY)
    rig.worker.set_output_speed(5)
    rig.run(0.05)
    write = rig.backend.write

    def fail_speed(path, value):
        if path == "axis0.controller.input_vel" and value:
            raise BackendError("speed rejected")
        write(path, value)

    monkeypatch.setattr(rig.backend, "write", fail_speed)
    rig.run(0.01)
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE


def test_preexisting_command_cannot_start_before_disconnect(rig_factory):
    rig = rig_factory()
    rig.worker.arm(ControlMode.POSITION)
    rig.worker.disconnect()
    rig.worker.step()
    assert not any(on for on, _ in rig.listener.armed)
    assert not rig.worker.connected


def test_torque_constant_cannot_be_changed_during_motion(rig_factory):
    rig = rig_factory(actuator=SimActuator(scenario="locked"))
    original = rig.sim.read("axis0.motor.config.torque_constant")
    rig.worker.arm(ControlMode.TORQUE)
    rig.worker.set_output_torque(1)
    rig.run(0.1)
    rig.worker.apply_torque_constant(original / 2)
    rig.run(0.1)
    assert rig.sim.read("axis0.motor.config.torque_constant") == original


def test_lowered_speed_limit_clamps_the_active_ramp(rig_factory):
    rig = rig_factory(actuator=SimActuator(scenario="locked"))
    rig.worker.arm(ControlMode.VELOCITY)
    rig.worker.set_output_speed(20)
    rig.run(0.5)
    rig.worker.set_limits(Limits(max_current=5, max_motor_speed=0.2))
    rig.run(0.1)
    assert rig.sim.read("axis0.controller.input_vel") <= 0.2


def test_odrive_uses_setup_speed_for_independent_overspeed_stop(rig_factory, monkeypatch):
    from actuator_bench.device import FastReading

    rig = rig_factory(actuator=SimActuator(scenario="locked"), limits=Limits(max_current=10, max_motor_speed=.5))
    test = StallTest(StallTestParams(target_torque_out=4))
    rig.worker.start_procedure(test)
    rig.worker.step()
    assert test.vel_limit_used > .5  # ODrive's torque limiter needs headroom for a blocked load
    monkeypatch.setattr(rig.worker._dev, "read_fast", lambda: FastReading(0, 0, 0, .8))
    rig.run(.02)
    assert test.status.done and not test.status.success and "Overspeed" in test.status.message
    assert rig.sim.read("axis0.current_state") == AxisState.IDLE


def test_position_jog_after_moving_while_idle_uses_the_actual_hold_point(rig_factory):
    rig = rig_factory(actuator=SimActuator(scenario="free"))
    rig.sim.turn_output_by_hand(.25)
    rig.worker.arm(ControlMode.POSITION)
    rig.worker.jog(1.0)
    rig.run(.03)
    assert 2.25 < rig.sim.read("axis0.controller.input_pos") <= 2.275


def test_voltage_is_not_an_app_control_mode(rig_factory):
    rig = rig_factory()
    rig.worker.arm(ControlMode.VOLTAGE)
    rig.worker.step()
    assert not rig.worker.armed and rig.sim.read("axis0.current_state") == AxisState.IDLE


def test_calibration_completion_rechecks_readiness(rig_factory):
    rig = rig_factory(actuator=SimActuator(scenario="free"))
    rig.worker.start_motor_calibration()
    rig.run(3.5)
    assert rig.listener.readiness and rig.listener.readiness[-1].state == AxisState.IDLE
    assert rig.listener.readiness[-1].can_arm


def test_second_arm_failure_does_not_leave_worker_armed(rig_factory, monkeypatch):
    from actuator_bench.device import ArmError

    rig = rig_factory()
    rig.worker.arm(ControlMode.POSITION)
    rig.worker.step()

    def rejected(*args, **kwargs):
        raise ArmError("Change rejected")

    monkeypatch.setattr(rig.worker._dev, "change_mode", rejected)
    rig.worker.arm(ControlMode.VELOCITY)
    rig.worker.step()
    assert not rig.worker.armed and rig.sim.read("axis0.current_state") == AxisState.IDLE


def test_failed_probe_reports_failure_even_when_closing_fails(rig_factory, monkeypatch):
    from actuator_bench.acquisition import ConnectRequest

    rig = rig_factory()
    dev = rig.worker._dev
    rig.worker.disconnect()
    rig.worker.step()

    def failed_probe():
        raise BackendError("missing status")

    def failed_close():
        raise OSError("device gone")

    monkeypatch.setattr(dev, "read_info", failed_probe)
    monkeypatch.setattr(dev, "close", failed_close)
    rig.worker.connect(ConnectRequest(device=dev))
    rig.worker.step()
    status = rig.listener.connection[-1]
    assert status.state == "failed" and "missing status" in status.message


@pytest.mark.parametrize("test", [
    HoldTest(HoldTestParams(float("nan"))),
    StallTest(StallTestParams(1, max_movement_deg=float("nan"))),
    CalibrationSweep(CalibrationSweepParams(0, .3, float("nan"))),
])
def test_nonfinite_procedure_settings_cannot_start_motion(rig_factory, test):
    rig = rig_factory()
    rig.worker.start_procedure(test)
    rig.worker.step()
    assert test.status.done and not test.status.success
    assert not any(armed for armed, _ in rig.listener.armed)
