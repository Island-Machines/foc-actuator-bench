"""Drive the Simulation model tab (offscreen): run a test, check the gear ratio, export the model."""

import json
import os

import pytest

from .gui_support import connect, pump

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
QtWidgets = pytest.importorskip("PySide6.QtWidgets")


def test_overview_marks_simulator_data_even_on_a_different_connection(window):
    from actuator_bench.settings import ActuatorProfile

    overview = window[0][0].measure_page.model.overview
    profile = ActuatorProfile(calibration_k_out=1.2, calibration_details={"origin": "simulator"},
                              model_results={"inertia": {"origin": "simulator", "inertia_kgm2": .01}})
    overview.set_profile(profile)
    table = overview.table
    sources = {table.item(i, 0).text(): table.item(i, 2).text().lower() for i in range(table.rowCount())}
    for key in ("armature", "torque_constant", "peak_torque"):
        assert "simulator" in next(value for title, value in sources.items() if key in title)
    assert "simulator" in overview.status.text().lower()


def test_overview_warns_when_the_motor_thermal_estimate_exceeds_driver_peak(window):
    from actuator_bench.settings import ActuatorProfile

    overview = window[0][0].measure_page.model.overview
    thermal = {"test_current_A": 10, "rise_C": 25, "start_temp_C": 25, "time_constant_s": 100,
               "duration_s": 450, "sensor": "motor"}
    profile = ActuatorProfile(peak_current_a=12, model_results={"thermal": thermal})
    overview.set_profile(profile)
    assert "exceeds the 12 A peak" in overview.status.text()
    overview.copy_button.click()
    assert "measured values" not in overview.status.text()
    assert "exceeds the 12 A peak" in overview.status.text()


def test_backlash_result_reaches_the_model_and_export(window, tmp_path, monkeypatch):
    holder, app = window
    win = holder[0]
    connect(win, app, "locked")
    model = win.measure_page.model
    panel = model.backlash
    assert "Simulator" in panel.sim_note.text() and "choose" not in panel.sim_note.text()
    assert "choose" in model.friction.sim_note.text()  # friction needs a free output
    panel.torque.setValue(2.0)
    panel.cycle.setValue(2.0)
    panel.start_button.click()
    assert pump(app, 2, lambda: win.procedure_running)
    assert pump(app, 20, lambda: not win.procedure_running), panel.message.text()
    assert panel.message.text().startswith("✔"), panel.message.text()
    stored = win.profile.model_results["backlash"]
    assert stored["backlash_deg"] == pytest.approx(0.2, abs=0.08)
    assert stored["date"]
    assert win.settings.profile(win.profile.name).model_results["backlash"] == stored
    assert list((tmp_path / "data").glob("*_backlash_test/result.png"))

    # The result retains its simulation origin in the overview and the exported file.
    overview = model.overview
    rows = {overview.table.item(r, 0).text(): overview.table.item(r, 2).text() for r in range(overview.table.rowCount())}
    assert rows["Backlash  (backlash)"].startswith("▲ simulator")
    assert rows["Reflected inertia  (armature)"].startswith("○")
    overview.battery.setValue(22.2)
    assert win.profile.battery_voltage == pytest.approx(22.2)
    assert win.setup_page.current_profile().model_results["backlash"] == stored

    target = tmp_path / "model.json"
    monkeypatch.setattr(QtWidgets.QFileDialog, "getSaveFileName", lambda *a, **k: (str(target), ""))
    overview.export_button.click()
    exported = json.loads(target.read_text(encoding="utf-8"))
    assert exported["actuator_type"]["measured"] == ["backlash", "stiffness"]
    assert "Simulator data included for Backlash test" in exported["actuator_type"]["note"]
    assert exported["tests"]["backlash"]["origin"] == "simulator"
    assert exported["conditions"]["battery_voltage_V"] == pytest.approx(22.2)


def test_gear_ratio_check_with_a_simulated_hand(window):
    holder, app = window
    win = holder[0]
    connect(win, app, "free")
    gear = win.measure_page.model.gear
    assert not gear.hand_button.isHidden()
    gear.start_button.click()
    gear.turns.setValue(2)
    gear.hand_button.click()
    gear.hand_button.click()
    assert pump(app, 2, lambda: "18.0" in gear.live.text())
    gear.done_button.click()
    assert win.profile.model_results["gear_ratio"]["ratio"] == pytest.approx(9.0, rel=1e-3)
    assert gear.r_ratio.value.text().startswith("9")


def test_limits_refresh_and_torque_entries_follow_display_units(window):
    from dataclasses import replace

    from actuator_bench.torque import TORQUE_UNITS

    page = window[0][0].measure_page
    profile = replace(page.profile, gear_ratio=10)
    page.set_profile(profile)
    page.hold.limit.setValue(1.0)
    page.stall.target.setValue(.5)
    page.set_profile(profile)
    assert page.hold.limit.value() == 1.0
    new = replace(profile, max_speed_rpm=20, max_current_a=5, unit="kgf·cm")
    page.set_profile(new)
    assert page.stall.target.value() == pytest.approx(.5 * TORQUE_UNITS[new.unit], abs=.001)
    assert page.hold.limit.value() == pytest.approx(TORQUE_UNITS[new.unit], abs=.001)
    assert page.model.friction.top_speed.maximum() == 20
    assert page.model.inertia.peak_speed.maximum() == 16
    assert page.model.thermal.current.maximum() == 5


def test_driver_temperature_never_shows_a_motor_torque_rating(window):
    panel = window[0][0].measure_page.model.thermal
    panel.show_values({"sensor": "driver", "continuous_current_A": 10})
    assert "driver" in panel.tiles[0].title.text()
    assert panel.tiles[1].value.text() == "—"


def test_unlabeled_temperature_does_not_display_a_motor_rating(window):
    win = window[0][0]
    panel = win.measure_page.model.thermal
    panel.set_profile(win.profile)
    panel.show_values({"continuous_current_A": 10})
    assert panel.tiles[0].value.text() == panel.tiles[1].value.text() == "—"


def test_display_recovers_from_incomplete_saved_results(window):
    from dataclasses import replace

    win = window[0][0]
    model = win.measure_page.model
    model.set_profile(replace(win.profile, model_results={
        "thermal": {"rise_C": 20}, "speed": {"motor": 12},
        "inertia": {"inertia_kgm2": "?"}, "gear_ratio": {"ratio": "n/a"},
        "friction": {"levels": 3}, "backlash": {"backlash_deg": None},
    }))
    assert model.gear.r_ratio.value.text() == "—"
    assert model.thermal.tiles[3].value.text() == "—"
    assert model.inertia.tiles[1].value.text() == "—"


def test_gear_check_cancels_when_motor_powers_up(window):
    from actuator_bench.control import MotorState
    from actuator_bench.device import SlowReading

    page = window[0][0].measure_page
    page.set_connection(True)
    gear = page.model.gear
    page.set_slow(SlowReading(state=MotorState.IDLE))
    gear.set_latest_position(0)
    gear.start_button.click()
    assert gear.done_button.isEnabled()
    page.set_slow(SlowReading(state=MotorState.CLOSED_LOOP))
    assert not gear.start_button.isEnabled() and not gear.done_button.isEnabled()
    page.set_slow(SlowReading(state=MotorState.IDLE))
    assert not gear.done_button.isEnabled()
    assert gear.start_button.isEnabled()


def test_export_reports_unwritable_directory(window, tmp_path):
    win = window[0][0]
    file = tmp_path / "file"
    file.touch()
    win.settings.data_dir = str(file)
    overview = win.measure_page.model.overview
    overview._export()
    assert "Could not" in overview.status.text()
