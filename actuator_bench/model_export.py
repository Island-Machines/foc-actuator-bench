"""The simulation model: every measured value of one actuator, ready for a robot simulator.

``model_values`` turns the latest result of each test on a profile into the values a simulator's
actuator needs, each with where it came from. ``simulation_model`` packs them into a JSON file.
Its ``actuator_type`` block uses MuJoCo's field names where MuJoCo has the value; values nobody
measured are left out and listed under ``not_measured`` so
they never replace better numbers with guesses.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from datetime import date, datetime

from . import APP_NAME, __version__
from .controllers import CONTROLLERS
from .device import phase_voltage_ratio
from .identification import (
    MotorConstants,
    ThermalFit,
    corner_speed,
    torque_speed_curve,
    zero_torque_speed,
)
from .odrive_api import MAX_PHASE_VOLTAGE_PER_BUS_VOLT
from .recorder import json_ready
from .settings import ActuatorProfile

MEASURED, CALCULATED, SETUP, MISSING = "measured", "calculated", "from Setup", "not measured"

TESTS = {
    "calibration": "Calibration",
    "gear_ratio": "Gear ratio check",
    "friction": "Friction test",
    "inertia": "Inertia test",
    "speed": "Speed test",
    "backlash": "Backlash test",
    "thermal": "Thermal test",
}


@dataclass
class ModelValue:
    key: str                  # field name in the export (MuJoCo's where it has one)
    label: str
    value: float | None
    unit: str
    source: str               # MEASURED, CALCULATED, SETUP or MISSING
    test: str                 # the test that measures it
    note: str = ""

    @property
    def known(self) -> bool:
        return self.value is not None and math.isfinite(self.value)


def _number(value, *, zero: bool = False) -> float | None:
    """Ignore unusable fields from partial or older results, retaining the raw test data."""
    if type(value) in (int, float) and math.isfinite(value) and (value > 0 or zero and value == 0):
        return float(value)
    return None


def _motor(result: dict) -> MotorConstants | None:
    motor = result.get("motor")
    if not isinstance(motor, dict):
        return None
    flux = _number(motor.get("flux_Vs_per_rad"))
    resistance = _number(motor.get("phase_resistance_ohm"), zero=True)
    inductance = _number(motor.get("phase_inductance_H"), zero=True)
    pairs = _number(motor.get("pole_pairs"), zero=True)
    if None in (flux, resistance, inductance, pairs) or not pairs.is_integer():
        return None
    return MotorConstants(flux, resistance, inductance, int(pairs))


def driver_voltage(profile: ActuatorProfile) -> tuple[float | None, float | None]:
    """The driver's modulation ratio and phase voltage cap, as the speed test found them (results from
    before they were recorded all came from an ODrive)."""
    speed = profile.model_results.get("speed", {})
    ratio = _number(speed.get("phase_voltage_per_bus_volt"))
    if ratio is None and profile.controller == "odrive":
        ratio = MAX_PHASE_VOLTAGE_PER_BUS_VOLT
    return ratio, _number(speed.get("phase_voltage_limit_V"))


def voltage_ratio(profile: ActuatorProfile) -> float | None:
    """Phase volts per supply volt at the robot's battery voltage."""
    modulation, cap = driver_voltage(profile)
    return phase_voltage_ratio(modulation, cap, profile.battery_voltage) if modulation else None


def _thermal(result: dict) -> ThermalFit | None:
    current = _number(result.get("test_current_A"))
    rise = _number(result.get("rise_C"))
    tau = _number(result.get("time_constant_s"))
    duration = _number(result.get("duration_s"))
    start = result.get("start_temp_C")
    if None in (current, rise, tau, duration) or type(start) not in (float, int) or not math.isfinite(start):
        return None
    sensor = result.get("sensor")
    return ThermalFit(current, start, rise, tau, duration, sensor if sensor in ("driver", "motor") else "unknown")


def torque_per_amp(profile: ActuatorProfile) -> tuple[float, str]:
    model = profile.torque_model()
    return model.k_out, MEASURED if model.is_calibrated else SETUP


def model_values(profile: ActuatorProfile) -> list[ModelValue]:
    r = profile.model_results
    volts, peak, limit = profile.battery_voltage, profile.robot_peak_current, profile.temp_limit_c
    values: list[ModelValue] = []

    measured_gear = _number(r.get("gear_ratio", {}).get("ratio"))
    gear = measured_gear or profile.gear_ratio
    gear_note = ""
    if measured_gear and not math.isclose(gear, profile.gear_ratio):
        gear_note = f"Setup uses {profile.gear_ratio:g} : 1 for live readings"
    values.append(ModelValue("gear_ratio", "Gear ratio", gear, ": 1", MEASURED if measured_gear else SETUP,
                             "gear_ratio", gear_note))

    k_out, k_source = torque_per_amp(profile)
    values.append(ModelValue("torque_constant", "Torque per amp at the output", k_out, "N·m/A", k_source,
                             "calibration", "" if k_source == MEASURED else "Kt × gear ratio × efficiency"))
    values.append(ModelValue("peak_torque", "Peak torque", k_out * peak, "N·m",
                             CALCULATED if k_source == MEASURED else SETUP, "calibration",
                             f"at {peak:g} A peak current"))

    thermal = _thermal(r.get("thermal", {}))
    if thermal and thermal.sensor == "motor":
        current = thermal.continuous_current(limit)
        note = f"motor at {limit:g} °C"
        if thermal.extrapolated:
            note += " (extrapolated from a short test)"
        values.append(ModelValue("continuous_current", "Continuous current", current, "A", CALCULATED, "thermal", note))
        values.append(ModelValue("continuous_torque", "Continuous torque", k_out * current, "N·m", CALCULATED,
                                 "thermal", "uses torque per amp from Setup" if k_source == SETUP else ""))
    else:
        note = ""
        if thermal:
            note = ("Only driver temperature was recorded" if thermal.sensor == "driver"
                    else "Temperature sensor unspecified")
        values.append(ModelValue("continuous_current", "Continuous current", None, "A", MISSING, "thermal", note))
        values.append(ModelValue("continuous_torque", "Continuous torque", None, "N·m", MISSING, "thermal"))

    motor = _motor(r.get("speed", {}))
    ratio = voltage_ratio(profile)
    if motor and ratio is not None:
        note = f"at {volts:g} V"
        if r["speed"].get("phase_resistance_source") == "Setup":
            note += " (phase resistance from Setup)"
        elif motor.resistance == 0:
            note += " (no phase resistance known, 0 Ω assumed)"
        modulation, cap = driver_voltage(profile)
        if cap and cap < modulation * volts:
            note += f"; the driver's {cap:g} V voltage limit, not the battery, sets it"
        values.append(ModelValue("no_load_speed", "No-load speed", zero_torque_speed(motor, volts, ratio) / gear,
                                 "rad/s", CALCULATED, "speed", note))
        values.append(ModelValue("corner_speed", "Corner speed (full torque up to here)",
                                 corner_speed(motor, volts, peak, ratio) / gear, "rad/s", CALCULATED, "speed",
                                 f"at {volts:g} V and {peak:g} A"))
    else:
        values.append(ModelValue("no_load_speed", "No-load speed", None, "rad/s", MISSING, "speed"))
        values.append(ModelValue("corner_speed", "Corner speed (full torque up to here)", None, "rad/s", MISSING, "speed"))

    inertia = _number(r.get("inertia", {}).get("inertia_kgm2"))
    values.append(ModelValue("armature", "Reflected inertia", inertia, "kg·m²",
                             MEASURED if inertia is not None else MISSING, "inertia"))

    friction = r.get("friction", {})
    for key, label, field, error_field, unit in (
            ("frictionloss", "Friction (Coulomb)", "coulomb_Nm", "coulomb_error_Nm", "N·m"),
            ("damping", "Damping (viscous friction)", "viscous_Nms_per_rad", "viscous_error_Nms_per_rad", "N·m·s/rad")):
        value, error = _number(friction.get(field), zero=True), _number(friction.get(error_field), zero=True)
        note = f"± {error:.2g} {unit}" if error is not None and math.isfinite(error) else ""
        values.append(ModelValue(key, label, value, unit, MEASURED if value is not None else MISSING, "friction",
                                 note))

    backlash = r.get("backlash", {})
    play = _number(backlash.get("backlash_deg"), zero=True)
    values.append(ModelValue("backlash", "Backlash", None if play is None else math.radians(play), "rad",
                             MEASURED if play is not None else MISSING, "backlash",
                             "" if play is None else f"{play:.3g}°"))
    stiffness = _number(backlash.get("stiffness_Nm_per_rad"))
    values.append(ModelValue("stiffness", "Gearbox stiffness", stiffness, "N·m/rad",
                             MEASURED if stiffness is not None else MISSING, "backlash"))
    return values


def record_result(profile: ActuatorProfile, test: str, result: dict) -> None:
    """Keep a finished test's numbers (not its samples) on the profile, dated."""
    summary = {k: v for k, v in result.items() if k not in ("series", "test")}
    summary["date"] = date.today().isoformat()
    profile.model_results[test] = json_ready(summary)


def simulator_tests(profile: ActuatorProfile) -> set[str]:
    """Saved test sources persist when the active connection changes."""
    simulated = {key for key, result in profile.model_results.items() if result.get("origin") == "simulator"}
    if profile.torque_model().is_calibrated and profile.calibration_details.get("origin") == "simulator":
        simulated.add("calibration")
    return simulated


def thermal_warning(profile: ActuatorProfile, values: list[ModelValue]) -> str:
    """A motor's thermal estimate and the robot driver's peak describe separate limits."""
    current = next(v for v in values if v.key == "continuous_current")
    if current.known and current.value > profile.robot_peak_current:
        return (f"The motor thermal estimate exceeds the {profile.robot_peak_current:g} A peak set for the driver. "
                "Check the driver's continuous rating before use.")
    return ""


def simulation_model(profile: ActuatorProfile) -> dict:
    """Everything measured about ``profile``'s actuator, as one JSON-ready dict."""
    values = model_values(profile)
    found = {v.key: v for v in values}
    exported = [v for v in values if v.known and v.source in (MEASURED, CALCULATED) and v.key != "continuous_torque"]
    actuator_type: dict = {v.key: float(f"{v.value:.6g}") for v in exported}
    actuator_type["measured"] = [v.key for v in exported]
    dates = {key: result.get("date", "") for key, result in profile.model_results.items() if key in TESTS}
    simulated = simulator_tests(profile)
    if found["torque_constant"].source == MEASURED:
        dates["calibration"] = profile.calibration_date
    controller = CONTROLLERS.get(profile.controller, profile.controller)
    note = f"{APP_NAME} {__version__} with {controller}."
    if simulated:
        note += " Simulator data included for " + ", ".join(TESTS.get(k, k) for k in sorted(simulated)) + "."
    if warning := thermal_warning(profile, values):
        note += " " + warning
    dated = [f"{TESTS[k]} {d}" for k, d in sorted(dates.items()) if d]
    actuator_type["note"] = note + (" " + ", ".join(dated) + "." if dated else "")

    extra: dict = {}
    motor = _motor(profile.model_results.get("speed", {}))
    k_out = found["torque_constant"].value
    gear = found["gear_ratio"].value
    ratio = voltage_ratio(profile)
    if motor and ratio is not None:
        extra["motor"] = motor.to_dict()
        if found["torque_constant"].source == MEASURED:
            extra["gearbox_efficiency_from_back_emf"] = k_out / (motor.kt * gear)
        extra["torque_speed_curve"] = [
            {"speed_rad_s": round(w, 4), "torque_Nm": round(t, 4)}
            for w, t in torque_speed_curve(motor, profile.battery_voltage, profile.robot_peak_current, k_out, gear,
                                           ratio=ratio)]
    thermal = _thermal(profile.model_results.get("thermal", {}))
    if thermal:
        extra["thermal"] = thermal.to_dict()
        if thermal.sensor == "motor":
            extra["thermal"]["seconds_at_peak_current_from_cold"] = thermal.time_to_limit(
                profile.robot_peak_current, profile.temp_limit_c)
    if found["backlash"].known:
        extra["backlash_deg"] = math.degrees(found["backlash"].value)

    return {
        "format": "odrive-actuator-bench/simulation-model",  # the app's name in 0.2, kept so readers still know it
        "version": 1,
        "actuator": profile.name,
        "created": datetime.now().isoformat(timespec="seconds"),
        "conditions": {
            "battery_voltage_V": profile.battery_voltage,
            "peak_current_A": profile.robot_peak_current,
            "motor_temp_limit_C": profile.temp_limit_c,
            "driver_phase_voltage_per_bus_volt": ratio,
            "driver_phase_voltage_limit_V": driver_voltage(profile)[1],
            "controller": controller,
        },
        "actuator_type": actuator_type,
        "not_measured": [v.key for v in values if not v.known or v.source in (SETUP, MISSING)],
        "values": [{"key": v.key, "label": v.label, "value": v.value if v.known else None, "unit": v.unit,
                    "source": v.source, "note": v.note} for v in values],
        "extra": json_ready(extra),
        "tests": json_ready(profile.model_results),
    }
