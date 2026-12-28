import json
import math

import numpy as np
import pytest

from actuator_bench.recorder import (
    COLUMNS,
    CsvRecorder,
    read_recording,
    save_test_result,
)
from actuator_bench.samples import SAMPLE_FIELDS, SampleBatch
from actuator_bench.settings import (
    ActuatorProfile,
    AppSettings,
    load_settings,
    save_settings,
)


def make_batch(n=5):
    columns = {name: np.arange(n, dtype=float) for name in SAMPLE_FIELDS}
    columns["torque_out"] = np.array([0.0, 1.0, -2.0, 3.0, 0.5])[:n]
    columns["vbus"] = np.full(n, np.nan)
    return SampleBatch(columns)


def test_csv_recording_round_trip(tmp_path):
    rec = CsvRecorder(tmp_path / "run.csv", {"profile": "Test", "gear_ratio": 9})
    rec.write(make_batch())
    summary = rec.close()
    assert summary["peak_abs_Nm"] == 3.0
    metadata, header, rows = read_recording(tmp_path / "run.csv")
    assert metadata == {"profile": "Test", "gear_ratio": "9"}
    assert header == [name for name, _ in COLUMNS]
    assert len(rows) == 5
    assert rows[3][header.index("torque_output_Nm")] == "3"
    assert rows[0][header.index("bus_voltage_V")] == ""  # NaN -> empty cell


def test_save_test_result(tmp_path):
    result = {"test": "stall", "peak_torque_Nm": 2.5, "fet_temp_end_C": math.nan,
              "series": {"t": [0.0, 0.01], "torque_meas": [0.1, 0.2]}}
    folder = save_test_result(tmp_path, "stall", result, {"profile": "Test"})
    summary = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    assert summary["result"]["peak_torque_Nm"] == 2.5
    assert summary["result"]["fet_temp_end_C"] is None
    assert (folder / "data.csv").read_text(encoding="utf-8").splitlines()[0] == "t,torque_meas"


def test_profile_validation_and_model():
    profile = ActuatorProfile(kv=100, gear_ratio=9, efficiency_pct=90, max_current_a=10, max_speed_rpm=60)
    assert profile.validate() == {}
    model = profile.torque_model()
    assert model.k_out == pytest.approx(0.0827 * 9 * 0.9)
    assert profile.limits().max_motor_speed == pytest.approx(9.0)
    bad = ActuatorProfile(kv=0, gear_ratio=-1, efficiency_pct=120, max_current_a=0, name=" ")
    assert set(bad.validate()) >= {"kv", "gear_ratio", "efficiency_pct", "max_current_a", "name"}
    calibrated = ActuatorProfile(calibration_k_out=0.66)
    assert calibrated.torque_model().k_out == 0.66
    calibrated.use_calibration = False
    assert calibrated.torque_model().k_out == pytest.approx(0.0827)


def test_settings_save_and_load(tmp_path):
    settings = AppSettings()
    settings.upsert_profile(ActuatorProfile(name="Leg", kv=150, gear_ratio=6))
    settings.connection_mode = "serial"
    path = tmp_path / "settings.json"
    save_settings(settings, path)
    loaded = load_settings(path)
    assert loaded.current_profile == "Leg"
    assert loaded.profile().gear_ratio == 6
    assert loaded.connection_mode == "serial"
    assert len(loaded.profiles) == 2


def test_corrupt_settings_fall_back_to_defaults(tmp_path):
    path = tmp_path / "settings.json"
    path.write_text("{not json", encoding="utf-8")
    loaded = load_settings(path)
    assert loaded.profile().name == "My actuator"
    assert (tmp_path / "settings.broken.json").exists()


@pytest.mark.parametrize("old_name", ["ODrive Actuator Bench", "ODrive Torque Meter"])
def test_settings_from_before_the_rename_are_taken_over(tmp_path, monkeypatch, old_name):
    import actuator_bench.settings as settings_module

    monkeypatch.setattr(settings_module, "config_dir", lambda: tmp_path / "config" / "FOC Actuator Bench")
    monkeypatch.setattr(settings_module.Path, "home", lambda: tmp_path)
    old = AppSettings()
    old.upsert_profile(ActuatorProfile(name="Knee", gear_ratio=36))
    save_settings(old, tmp_path / "config" / old_name / "settings.json")
    (tmp_path / "Documents" / old_name).mkdir(parents=True)
    loaded = load_settings()
    assert loaded.current_profile == "Knee"
    assert loaded.data_path == tmp_path / "Documents" / old_name
    assert loaded.profile("Knee").controller == "odrive"  # profiles from before 0.3 were all on an ODrive


def test_same_second_does_not_merge_results_or_replace_recordings(tmp_path, monkeypatch):
    from actuator_bench import recorder

    monkeypatch.setattr(recorder, "timestamp", lambda: "now")
    first = save_test_result(tmp_path, "hold", {"peak": 1}, {})
    second = save_test_result(tmp_path, "hold", {"peak": 2}, {})
    assert first != second
    assert json.loads((first / "summary.json").read_text())["result"]["peak"] == 1
    recordings = []
    for run in (1, 2):
        rec = CsvRecorder(tmp_path / "now_recording.csv", {"run": run}, unique=True)
        rec.write(make_batch())
        rec.close()
        recordings.append(rec.path)
    assert recordings[0] != recordings[1]
    assert read_recording(recordings[0])[0]["run"] == "1"


def test_csv_keeps_metadata_on_one_line_and_blanks_invalid_values(tmp_path):
    rec = CsvRecorder(tmp_path / "run.csv", {"device": "one\ntwo"})
    samples = make_batch()
    samples["vbus"][0] = math.inf
    rec.write(samples)
    rec.close()
    metadata, header, rows = read_recording(rec.path)
    assert metadata["device"] == "one two"
    assert len(rows) == 5
    assert rows[0][header.index("bus_voltage_V")] == ""


def test_unaligned_test_series_preserve_tail(tmp_path):
    folder = save_test_result(tmp_path, "test", {"series": {"t": [1, 2], "iq": [1]}}, {})
    assert (folder / "data.csv").read_text().splitlines() == ["t,iq", "1,1", "2,"]


@pytest.mark.parametrize("malformed", ["[]", "null", '"bad"', '{"profiles": null}'])
def test_wrong_settings_shape_keeps_previous_backup(tmp_path, malformed):
    path = tmp_path / "settings.json"
    previous = tmp_path / "settings.broken.json"
    previous.write_text("previous")
    path.write_text(malformed)
    loaded = load_settings(path)
    assert loaded.profile().name == "My actuator"
    assert previous.read_text() == "previous"
    assert any(p.read_text() == malformed for p in tmp_path.glob("settings.broken*.json"))


def test_bad_setting_or_profile_does_not_discard_usable_profiles(tmp_path):
    path = tmp_path / "settings.json"
    data = {"profiles": [{"name": "wrong", "gear_ratio": "unknown"}, {"name": "ankle", "gear_ratio": 6},
                         {"name": "bad unit", "unit": "A"}, {"name": "bad number", "max_current_a": math.inf}],
            "current_profile": "wrong", "sample_rate_hz": 0, "watchdog_enabled": "False", "serial_baud": None,
            "data_dir": "saved"}
    path.write_text(json.dumps(data))
    loaded = load_settings(path)
    assert loaded.profile().name == loaded.current_profile == "ankle"
    assert len(loaded.profiles) == 1
    assert loaded.data_dir == "saved"
    assert loaded.sample_rate_hz > 0 and loaded.serial_baud > 0 and loaded.watchdog_enabled is True
    assert (tmp_path / "settings.broken.json").exists()


def test_controller_letter_and_numeric_settings_are_validated():
    assert "motor_letter" in ActuatorProfile(controller="simplefoc", motor_letter="µ").validate()
    assert "max_current_a" in ActuatorProfile(max_current_a=math.inf).validate()
    assert "calibration_k_out" in ActuatorProfile(calibration_k_out=math.nan).validate()


def test_nonfinite_legacy_details_do_not_prevent_future_profile_saves(tmp_path):
    path = tmp_path / "settings.json"
    original = json.dumps({"profiles": [{"name": "knee", "model_results": {
        "friction": {"coulomb_Nm": 0.25, "fit": [math.nan, math.inf]}},
        "calibration_details": {"error": -math.inf}}]})
    path.write_text(original)
    loaded = load_settings(path)
    save_settings(loaded, path)
    assert (tmp_path / "settings.broken.json").read_text() == original
    profile = load_settings(path).profile()
    assert profile.name == "knee"
    assert profile.model_results["friction"] == {"coulomb_Nm": 0.25, "fit": [None, None]}
    assert profile.calibration_details["error"] is None


def test_huge_number_in_one_profile_keeps_other_settings(tmp_path):
    path = tmp_path / "settings.json"
    path.write_text(json.dumps({"profiles": [{"name": "ok"}, {"name": "bad", "max_current_a": 10**500}],
                                "data_dir": "keep"}))
    loaded = load_settings(path)
    assert [p.name for p in loaded.profiles] == ["ok"]
    assert loaded.data_dir == "keep"
