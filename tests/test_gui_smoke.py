"""Drive the real app (offscreen) through Setup -> Connect (simulator) -> Measure -> stall test."""

import os
import time

import pytest

from .gui_support import connect, pump

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
QtWidgets = pytest.importorskip("PySide6.QtWidgets")


def test_setup_summary_and_next_are_visible_at_minimum_window_height(window):
    holder, app = window
    win = holder[0]
    win.resize(1024, 660)
    app.processEvents()
    for widget in (win.setup_page.next_button, win.setup_page.summary):
        assert widget.visibleRegion().contains(widget.rect().center())


def test_manual_power_and_status_are_visible_without_scrolling(window):
    holder, app = window
    win = holder[0]
    win.resize(1280, 800)
    connect(win, app, "locked")
    control = win.measure_page.control
    for widget in (control.arm_button, control.disarm_button, control.state_text):
        assert widget.visibleRegion().contains(widget.rect().center())


def test_full_flow_with_simulator(window, tmp_path):
    holder, app = window
    win = holder[0]
    setup = win.setup_page
    assert win.stack.currentIndex() == 0

    # Step 1: enter the actuator's values (the fields only accept valid ranges).
    setup.kv.setValue(100)
    setup.gear.setValue(9)
    setup.max_current.setValue(10)
    setup.next_button.click()
    assert win.stack.currentIndex() == 1

    # Step 2: connect to the simulator.
    page = win.connect_page
    page.mode.setCurrentIndex(page.mode.findData("simulator"))
    page.scenario.setCurrentIndex(page.scenario.findData("wall"))
    page.connect_button.click()
    assert pump(app, 10, lambda: win.connected), page.status_text.text()
    assert page.proceed_button.isEnabled()
    assert "0.5.6" in page.info_labels["Firmware"].text()

    # Step 3: live data arrives.
    page.proceed_button.click()
    assert win.stack.currentIndex() == 2
    measure = win.measure_page
    assert pump(app, 5, lambda: len(measure.buffer) > 50)

    # Record while running a short stall test.
    measure.record_button.setChecked(True)
    stall = measure.stall
    stall.target.setValue(3.0)
    stall.ramp.setValue(0.6)
    stall.hold.setValue(0.4)
    stall.start_button.click()
    assert pump(app, 2, lambda: win.procedure_running)
    assert pump(app, 15, lambda: not win.procedure_running), stall.message.text()
    assert "complete" in stall.message.text(), stall.message.text()
    peak = float(stall.r_peak.value.text().split()[0])
    assert peak == pytest.approx(3.0, rel=0.1)
    measure.record_button.setChecked(False)
    recordings = list((tmp_path / "data").glob("*_recording.csv"))
    assert recordings and recordings[0].stat().st_size > 1000
    assert list((tmp_path / "data").glob("*_stall_test/summary.json"))

    # STOP is always available and leaves the motor off.
    win.emergency_stop()
    assert pump(app, 2, lambda: not win.worker.armed)


def test_simplefoc_flow_with_simulator(window):
    holder, app = window
    win = holder[0]
    setup = win.setup_page

    # Step 1: a BE4108-style motor on a SimpleFOC board.
    setup.controller.setCurrentIndex(setup.controller.findData("simplefoc"))
    assert setup.letter.isVisibleTo(setup) and not setup.axis.isVisibleTo(setup)
    setup.kv.setValue(380)
    setup.pole_pairs.setValue(11)
    setup.gear.setValue(1)
    setup.max_current.setValue(5)
    setup.max_speed.setValue(300)
    setup.next_button.click()
    assert win.stack.currentIndex() == 1
    assert win.profile.controller == "simplefoc" and win.profile.pole_pairs == 11

    # Step 2: the Connect page offers the SimpleFOC connections.
    page = win.connect_page
    assert "SimpleFOC" in page.title.text()
    modes = [page.mode.itemData(i) for i in range(page.mode.count())]
    assert modes == ["serial", "simulator"]
    page.mode.setCurrentIndex(page.mode.findData("simulator"))
    page.scenario.setCurrentIndex(page.scenario.findData("wall"))
    page.connect_button.click()
    assert pump(app, 10, lambda: win.connected), page.status_text.text()
    assert page.info_labels["Board"].text().startswith("SimpleFOC")
    assert not page.kt_button.isVisibleTo(page)  # SimpleFOC has no torque constant to write

    # Step 3: a stall test.
    page.proceed_button.click()
    measure = win.measure_page
    assert pump(app, 5, lambda: len(measure.buffer) > 50)
    stall = measure.stall
    stall.target.setValue(0.08)
    stall.ramp.setValue(0.6)
    stall.hold.setValue(0.4)
    stall.start_button.click()
    assert pump(app, 2, lambda: win.procedure_running)
    assert pump(app, 15, lambda: not win.procedure_running), stall.message.text()
    assert "complete" in stall.message.text(), stall.message.text()
    win.emergency_stop()
    assert pump(app, 2, lambda: not win.worker.armed)


def test_setup_releases_old_axis_and_requires_reconnect(window):
    holder, app = window
    win = holder[0]
    connect(win, app, "free")
    win.measure_page.record_button.click()
    win._step_clicked(0)
    assert pump(app, 2, lambda: win.stack.currentIndex() == 0 and not win.connected)
    assert win.recorder is None and not win.worker.connected
    win.setup_page.axis.setCurrentIndex(1)
    win.setup_page.next_button.click()
    assert win.stack.currentIndex() == 1
    assert not win.connect_page.proceed_button.isEnabled()
    win.connect_page.connect_button.click()
    assert pump(app, 3, lambda: win.connected)
    assert win.connection_status.readiness.motor_calibrated
    assert win.worker.sim.read("axis1.encoder.is_ready")


def test_header_navigation_cannot_leave_an_armed_motor_hidden(window, monkeypatch):
    from actuator_bench.control import ControlMode

    holder, app = window
    win = holder[0]
    connect(win, app, "free")
    win.worker.arm(ControlMode.POSITION)
    assert pump(app, 3, lambda: win.measure_page.armed)
    monkeypatch.setattr(QtWidgets.QMessageBox, "question", lambda *a: QtWidgets.QMessageBox.No)
    win._step_clicked(1)
    assert win.stack.currentIndex() == 2
    monkeypatch.setattr(QtWidgets.QMessageBox, "question", lambda *a: QtWidgets.QMessageBox.Yes)
    win._step_clicked(1)
    assert pump(app, 2, lambda: win.stack.currentIndex() == 1 and not win.worker.armed)


def test_external_power_and_unknown_state_are_not_displayed_as_motor_off(window):
    from actuator_bench.control import MotorState
    from actuator_bench.device import SlowReading

    holder, app = window
    win = holder[0]
    connect(win, app, "free")
    control, page = win.measure_page.control, win.connect_page
    win.bridge.slow.emit(SlowReading(state=MotorState.CLOSED_LOOP))
    assert "Motor ON" in control.state_text.text()
    assert not page.calibrate_button.isEnabled() and not page.kt_button.isEnabled()
    win.bridge.slow.emit(SlowReading(state=None))
    assert "unknown" in control.state_text.text().lower()
    assert not page.calibrate_button.isEnabled()
    win.bridge.slow.emit(SlowReading(state=MotorState.IDLE))
    assert "Motor off" in control.state_text.text()
    assert page.calibrate_button.isEnabled() and page.kt_button.isEnabled()


def test_connect_shows_why_motor_cannot_arm_even_with_many_checks(window):
    from dataclasses import replace

    holder, app = window
    win = holder[0]
    connect(win, app, "locked")
    page = win.connect_page
    blocked = "Check the controller torque constant."
    checks = [("info", f"Check {n}") for n in range(15)]
    page.set_readiness(replace(page.readiness, blocked=blocked, checks=checks, kt_device=None))
    visible = [row.text.text() for row in page.check_rows if not row.isHidden()]
    assert blocked in visible
    assert checks[-1][1] in visible


def test_test_controls_lock_before_the_worker_answers(window, monkeypatch):
    holder, app = window
    win = holder[0]
    connect(win, app, "wall")
    m = win.measure_page
    monkeypatch.setattr(QtWidgets.QMessageBox, "information", lambda *a: QtWidgets.QMessageBox.Ok)
    m.stall.start_button.click()
    assert not m.stall.start_button.isEnabled()
    assert not m.hold.start_button.isEnabled()
    assert not m.control.zero_button.isEnabled()
    win._step_clicked(1)
    assert win.stack.currentIndex() == 2
    win.emergency_stop()
    assert pump(app, 3, lambda: m.hold.start_button.isEnabled() and not win.worker.armed)


def test_new_actuator_preserves_setup_but_has_no_measurements(window, monkeypatch):
    holder, _ = window
    setup = holder[0].setup_page
    setup.kt_radio.setChecked(True)
    setup.kt.setValue(0.02494)
    setup.set_calibration(0.34, "2026-01-10", {"origin": "hardware"})
    setup.update_hidden(model_results={"gear_ratio": {"ratio": 12}})
    setup._finish()
    monkeypatch.setattr(QtWidgets.QInputDialog, "getText", lambda *a: ("New motor", True))
    setup._save_as_new()
    p = setup.current_profile()
    assert p.name == "New motor"
    assert not p.has_calibration and not p.calibration_details and not p.calibration_date
    assert not p.model_results
    assert p.kt_motor == pytest.approx(0.02494)
    assert setup.settings.profiles[0].calibration_k_out == 0.34
    assert setup.settings.profiles[0].model_results["gear_ratio"]["ratio"] == 12


def test_simulator_calibration_cannot_drive_hardware(window, monkeypatch):
    holder, _ = window
    win = holder[0]
    win.setup_page.set_calibration(0.0001, "2026-01-10", {"origin": "simulator"})
    win.setup_page.next_button.click()
    page = win.connect_page
    page.connect_requested.disconnect()
    requests, warnings = [], []
    page.connect_requested.connect(requests.append)
    monkeypatch.setattr(QtWidgets.QMessageBox, "warning", lambda *a: warnings.append(a[2]))
    page.mode.setCurrentIndex(page.mode.findData("serial"))
    page.connect_button.click()
    assert not requests and "simulator" in warnings[0].lower()
    page.mode.setCurrentIndex(page.mode.findData("simulator"))
    page.connect_button.click()
    assert requests[0].mode == "simulator"


def test_port_refresh_keeps_explicit_choice_even_if_missing(window, monkeypatch):
    from actuator_bench.backends import serial_backend

    page = window[0][0].connect_page
    monkeypatch.setattr(serial_backend, "list_serial_ports", list)
    page.port.addItem("USB port", "MY-PORT")
    page.port.setCurrentIndex(page.port.findData("MY-PORT"))
    page.refresh_ports()
    assert page.connect_request().port == "MY-PORT"
    page.port.setCurrentIndex(0)
    page.settings.serial_port = "MY-PORT"
    page.refresh_ports()
    assert page.connect_request().port is None


def test_calibration_points_are_scoped_to_the_connection(window):
    from actuator_bench.calibration import CalibrationPoint

    win = window[0][0]
    panel = win.measure_page.calibration
    panel.set_connected(True, True, "lever")
    panel.set_latest_position(2)
    panel._set_horizontal()
    panel.points.append(CalibrationPoint(1, .30, 3, 2, .5, 2.5, 1.5, 10, 10))
    panel._render_points()
    panel.set_connected(False)
    panel.set_connected(True)
    assert panel.latest_pos is None and panel.horizontal_pos is None
    assert not panel.points and panel.table.rowCount() == 0


def test_simulated_lever_uses_the_arm_length_entered(window):
    holder, app = window
    win = holder[0]
    connect(win, app, "lever")
    panel = win.measure_page.calibration
    panel.arm_length.setValue(.4)
    panel._set_horizontal()
    panel.mass.setValue(.25)
    panel.measure_button.click()
    assert pump(app, 2, lambda: win.worker.sim.actuator.mass_kg == .25)
    assert win.worker.sim.actuator.arm_length_m == pytest.approx(.4)


def test_manual_jog_uses_new_zero(window, monkeypatch):
    from actuator_bench.control import ControlMode

    win = window[0][0]
    panel = win.measure_page.control
    panel.set_connected(True)
    panel.set_latest_angle(28.0)
    panel.set_armed(True, ControlMode.POSITION)
    targets = []
    monkeypatch.setattr(win.worker, "set_output_angle", targets.append)
    panel.zero_button.click()
    assert not targets
    panel.jog_buttons[-1].click()
    assert targets == [10.0]


def test_simulated_electrical_values_come_from_setup(window):
    holder, _ = window
    win = holder[0]
    win.setup_page.resistance.setValue(.32)
    win.setup_page.inductance.setValue(176)
    win.setup_page.next_button.click()
    sim = win.connect_page.connect_request().sim_actuator
    assert sim.phase_resistance == pytest.approx(.32)
    assert sim.phase_inductance == pytest.approx(.000176)


def test_closing_records_queued_samples_before_releasing_csv(window):
    from actuator_bench.recorder import read_recording

    holder, app = window
    win = holder[0]
    connect(win, app, "free")
    win.measure_page.record_button.click()
    path = win.recorder.path
    # Allow samples to queue with no GUI event processing until close.
    time.sleep(.12)
    win.close()
    assert not win.worker.connected
    _, _, rows = read_recording(path)
    assert rows


def test_recording_close_error_cannot_skip_controller_shutdown(window, monkeypatch):
    holder, app = window
    win = holder[0]
    connect(win, app, "free")
    win.measure_page.record_button.click()
    close = win.recorder.close

    def fail_close():
        close()
        raise OSError("disk full")

    monkeypatch.setattr(win.recorder, "close", fail_close)
    win.close()
    assert not win.worker.connected
    assert "disk full" in win.measure_page.record_text.text()


def test_close_warns_if_motor_stop_is_unconfirmed(window, monkeypatch):
    from actuator_bench.control import ControlMode

    holder, app = window
    win = holder[0]
    connect(win, app, "locked")
    win.worker.arm(ControlMode.TORQUE)
    assert pump(app, 3, lambda: win.measure_page.armed)
    monkeypatch.setattr(win.worker._dev, "estop", lambda: False)
    warnings = []
    monkeypatch.setattr(QtWidgets.QMessageBox, "critical", lambda *a: warnings.append(a[2]))
    win.close()
    assert any("power cutoff" in text for text in warnings)


def test_failed_settings_write_still_allows_connect(window, monkeypatch):
    import actuator_bench.ui.main_window as main

    win = window[0][0]

    def read_only(*args):
        raise PermissionError("read only")

    monkeypatch.setattr(main, "save_settings", read_only)
    monkeypatch.setattr(QtWidgets.QMessageBox, "warning", lambda *a: None)
    win._setup_completed(win.profile)
    assert win.stack.currentIndex() == 1
    assert "read only" in win.measure_page.log_view.toPlainText()


def test_calibration_change_cannot_mix_torque_scales_in_one_recording(window):
    from actuator_bench.calibration import CalibrationFit

    holder, app = window
    win = holder[0]
    connect(win, app, "lever")
    win.measure_page.record_button.click()
    win._calibration_saved(CalibrationFit(.53, .01, .99, .03, []))
    assert win.recorder is None
    assert win.profile.calibration_details["origin"] == "simulator"


def test_failed_chart_write_is_visible(window, monkeypatch):
    from actuator_bench.procedures import ProcedureStatus

    win = window[0][0]
    m = win.measure_page
    monkeypatch.setattr(m.plots, "save_image", lambda path: False)
    win._save_result(ProcedureStatus("Stall test", done=True, result={"test": "stall"}), m.stall)
    assert "chart.png" in m.stall.message.text() and "Could not" in m.stall.message.text()


def test_paused_chart_does_not_change_when_history_wraps(window):
    import numpy as np

    from actuator_bench.ui.live_plot import RingBuffer

    plots = window[0][0].measure_page.plots
    fields = ("t", "torque_out", "torque_cmd_out", "iq", "iq_set", "speed_out_rpm")
    buffer = RingBuffer(fields, capacity=4)
    buffer.extend({key: np.arange(4.) for key in fields})
    plots.update_from(buffer)
    plots.pause_button.click()
    buffer.extend({key: np.arange(4., 8.) for key in fields})
    plots.update_from(buffer)
    x, y = plots.c_iq.getData()
    assert list(x) == list(y) == [0., 1., 2., 3.]
    plots.clear()
    assert not plots.paused


def test_chart_window_preference_roundtrips(window):
    win = window[0][0]
    plots = win.measure_page.plots
    plots.window_combo.setCurrentIndex(plots.window_combo.findData(30))
    assert win.settings.plot_window_s == 30


def test_result_chart_can_be_shown_as_a_normal_widget(window):
    chart = window[0][0].measure_page.model.inertia.chart
    chart.hide()
    chart.show()
    assert not chart.isHidden()
