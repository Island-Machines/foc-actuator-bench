"""An ODrive V3.6 axis (firmware 0.5.x), reached through one of the backends in ``backends/``."""

from __future__ import annotations

import logging
import math
import time
from collections.abc import Callable

from ..backends.base import Backend, BackendError, PropertyUnavailable
from ..control import unsigned_register
from ..device import (
    ARM_TIMEOUT_S,
    ArmError,
    Capabilities,
    DeviceInfo,
    FastReading,
    MotorController,
    MotorParameters,
    Readiness,
    SlowReading,
)
from ..odrive_api import (
    MAX_PHASE_VOLTAGE_PER_BUS_VOLT,
    AxisPaths,
    AxisState,
    ControlMode,
    ErrorFlag,
    InputMode,
    SystemPaths,
    decode_errors,
)

log = logging.getLogger(__name__)


def _num(value, default=math.nan) -> float:
    return default if value is None else float(value)


class ODriveAxis(MotorController):
    """One axis (M0 or M1) of an ODrive. The ODrive takes torque in N·m and turns it into current
    with its own ``torque_constant``, so current commands are converted with that value."""

    family = "odrive"
    name = "ODrive"
    capabilities = Capabilities(watchdog=True, motor_calibration=True, write_torque_constant=True,
                                clear_errors=True, bus_voltage=True, driver_temperature=True,
                                torque_mode_speed_limit=True)

    def __init__(self, backend: Backend, axis: int = 0):
        super().__init__()
        self.backend = backend
        self.axis = axis
        self.p = AxisPaths(axis)
        self.kt_device: float | None = None   # the ODrive's torque_constant, read by readiness()
        self._unsupported: set[str] = set()
        self._original: dict[str, float] = {}
        self._changed: set[str] = set()
        self._watchdog_on = False
        self._iq_sign: float = 1.0
        self._fet_temp_path: str = self.p.fet_temperature
        self._motor_temp_path: str = self.p.motor_temperature
        self._torque_vel_limit_path: str = self.p.enable_torque_mode_vel_limit
        self._probed_compat = False

    # --- connection ------------------------------------------------------------------------
    @property
    def description(self) -> str:
        return self.backend.description

    @property
    def backend_kind(self) -> str:
        return self.backend.kind

    def close(self) -> None:
        self.backend.close()

    @property
    def device_messages(self) -> list[str]:
        return list(getattr(self.backend, "device_messages", []))

    # --- reading ---------------------------------------------------------------------------
    def read_optional(self, paths: list[str]) -> list:
        """Read paths that may not exist in this firmware; missing ones are remembered."""
        wanted = [p for p in paths if p not in self._unsupported]
        values = dict(zip(wanted, self.backend.read_many(wanted))) if wanted else {}
        result = []
        for path in paths:
            value = values.get(path)
            if path in values and value is None:
                self._unsupported.add(path)
                log.info("Property not available on this firmware/connection: %s", path)
            result.append(value)
        return result

    def _probe_compat(self) -> None:
        """Detect ODrive 0.5.1 / MKS XDrive Mini property paths and motor Iq polarity."""
        if self._probed_compat:
            return
        self._probed_compat = True
        p = self.p
        (direction, fet_new, fet_old, mtherm_new, mtherm_old,
         tvel_new, tvel_old) = self.read_optional([
            p.motor_direction,
            p.fet_temperature, p.fet_temperature_legacy,
            p.motor_thermistor_enabled, p.motor_thermistor_enabled_legacy,
            p.enable_torque_mode_vel_limit, p.enable_current_mode_vel_limit,
        ])
        self._iq_sign = -1.0 if direction == -1 else 1.0
        if self._iq_sign < 0:
            log.info("ODrive motor.config.direction = -1: aligning Iq sign to mechanical direction")
        if fet_new is None and fet_old is not None:
            self._fet_temp_path = p.fet_temperature_legacy
        if mtherm_new is not None:
            self.motor_thermistor_enabled = mtherm_new == 1
        elif mtherm_old is not None:
            self.motor_thermistor_enabled = mtherm_old == 1
            self._motor_temp_path = p.motor_temperature_legacy
        else:
            self.motor_thermistor_enabled = False
        if tvel_new is None and tvel_old is not None:
            self._torque_vel_limit_path = p.enable_current_mode_vel_limit

    def read_info(self) -> DeviceInfo:
        s = SystemPaths
        ident = self.backend.identity()
        fw_major, fw_minor, fw_rev, hw_major, hw_minor, hw_variant = self.read_optional([
            s.fw_version_major, s.fw_version_minor, s.fw_version_revision,
            s.hw_version_major, s.hw_version_minor, s.hw_version_variant,
        ])
        fw = None
        if None not in (fw_major, fw_minor, fw_rev):
            fw = (int(fw_major), int(fw_minor), int(fw_rev))
        hardware = ident.get("hardware") or (
            f"{int(hw_major)}.{int(hw_minor)}-{int(hw_variant)}V" if None not in (hw_major, hw_minor, hw_variant) else "unknown"
        )
        firmware = ident.get("firmware") or (".".join(map(str, fw)) if fw else "unknown")
        serial = ident.get("serial", "")
        if not serial and self.backend.kind != "serial":  # ASCII replies truncate long numbers
            (number,) = self.read_optional([s.serial_number])
            serial = f"{int(number):012X}" if number is not None else ""
        self._probe_compat()
        return DeviceInfo(self.backend.description, self.backend.kind, hardware, firmware, fw, serial or "unknown",
                          controller=self.name, family=self.family, capabilities=self.capabilities)

    def read_fast(self) -> FastReading:
        iq, iq_set, pos, vel = self.backend.read_many(self.p.fast)
        if iq is None or pos is None or vel is None:
            raise BackendError("incomplete reading")
        return FastReading(self._iq_sign * float(iq), self._iq_sign * _num(iq_set, 0.0), float(pos), float(vel))

    def read_slow(self) -> SlowReading:
        self._probe_compat()
        p = self.p
        regs = p.error_registers
        paths = [SystemPaths.vbus_voltage, SystemPaths.ibus, self._fet_temp_path, p.current_state,
                 SystemPaths.error, *regs.values()]
        if self.motor_thermistor_enabled:
            paths.append(self._motor_temp_path)
        values = self.read_optional(paths)
        vbus, ibus, fet, state, system_error = values[:5]
        raw = {"system": unsigned_register("system", system_error or 0)}
        for (component, _), value in zip(regs.items(), values[5:9]):
            if value is None:
                raise BackendError(f"missing {component} error register")
            raw[component] = unsigned_register(component, value)
        errors = [flag for component, value in raw.items() for flag in decode_errors(component, value)]
        motor_temp = values[9] if self.motor_thermistor_enabled else None
        return SlowReading(_num(vbus), _num(ibus), _num(fet), _num(motor_temp),
                           None if state is None else unsigned_register("state", state), errors, raw)

    def current_state(self) -> int | None:
        (state,) = self.read_optional([self.p.current_state])
        return None if state is None else unsigned_register("state", state)

    def readiness(self) -> Readiness:
        self._probe_compat()
        p = self.p
        state, calibrated, ready, kt, current_lim, vel_limit, vel_gain, vbus, direction = self.read_optional([
            p.current_state, p.motor_is_calibrated, p.encoder_is_ready, p.torque_constant,
            p.current_lim, p.vel_limit, p.vel_gain, SystemPaths.vbus_voltage, p.motor_direction,
        ])
        # On older firmware a new encoder calibration may have reversed motor direction.
        self._iq_sign = -1.0 if direction == -1 else 1.0
        self.kt_device = float(kt) if kt is not None and math.isfinite(kt) and kt > 0 else None
        vel_gain = float(vel_gain) if vel_gain is not None and math.isfinite(vel_gain) and vel_gain > 0 else None
        return Readiness(
            state=None if state is None else unsigned_register("state", state),
            motor_calibrated=None if calibrated is None else calibrated == 1,
            encoder_ready=None if ready is None else ready == 1,
            errors=self.read_errors(),
            kt_device=self.kt_device,
            current_lim=None if current_lim is None else float(current_lim),
            vel_limit=None if vel_limit is None else float(vel_limit),
            vel_gain=vel_gain,
            vbus=None if vbus is None else float(vbus),
            speed_limiter_gain=vel_gain / self.kt_device if vel_gain and self.kt_device else None,
            blocked="" if self.kt_device else "Check the ODrive's torque_constant before switching on.",
        )

    def config_snapshot(self) -> dict[str, object]:
        paths = [SystemPaths.vbus_voltage, SystemPaths.ibus, *self.p.config_snapshot]
        return dict(zip(paths, self.read_optional(paths)))

    def motor_parameters(self) -> MotorParameters:
        """The phase resistance and inductance the ODrive measured in its motor calibration."""
        p = self.p
        resistance, inductance, pole_pairs = self.read_optional([p.phase_resistance, p.phase_inductance,
                                                                 p.pole_pairs])
        resistance = _num(resistance)
        inductance = _num(inductance)
        pole_pairs = _num(pole_pairs)
        measured = math.isfinite(resistance) and resistance > 0
        return MotorParameters(resistance if measured else None,
                               inductance if math.isfinite(inductance) and inductance > 0 else None,
                               int(pole_pairs) if pole_pairs.is_integer() and pole_pairs > 0 else None,
                               resistance_measured=measured)

    @property
    def modulation_ratio(self) -> float:
        return MAX_PHASE_VOLTAGE_PER_BUS_VOLT

    def _kt(self) -> float:
        """N·m per amp the ODrive uses to turn torque commands into current."""
        if self.kt_device and self.kt_device > 0:
            return self.kt_device
        raise BackendError("the ODrive's torque_constant is missing or invalid")

    # --- configuration we may change ---------------------------------------------------------
    def _restorable_paths(self) -> list[str]:
        return [self._torque_vel_limit_path if path == self.p.enable_torque_mode_vel_limit else path
                for path in self.p.restorable]

    def remember_config(self) -> None:
        self._probe_compat()
        paths = self._restorable_paths()
        self._original = {p: v for p, v in zip(paths, self.read_optional(paths)) if v is not None}
        self._changed.clear()

    def _set(self, path: str, value) -> None:
        if path in self._original:
            self._changed.add(path)
        self.backend.write(path, value)

    def _verify(self, expected: dict[str, float]) -> None:
        """ASCII writes have no acknowledgement. Check the resulting values in one batch."""
        values = self.backend.read_many(list(expected))
        if len(values) != len(expected):
            raise BackendError("incomplete ODrive settings readback")
        for path, actual in zip(expected, values):
            value = expected[path]
            if path == self.p.torque_constant and actual is not None and math.isfinite(actual) and actual > 0:
                self.kt_device = float(actual)
            # The serial firmware prints six fractional digits, cut to nine characters.
            if (actual is None or not math.isfinite(actual) or (actual == 0) != (value == 0)
                    or not math.isclose(actual, value, rel_tol=1e-6, abs_tol=5.1e-7)):
                raise BackendError(f"ODrive did not confirm {path} (requested {value}, read {actual})")

    def _configure(self, settings: dict[str, float]) -> None:
        for path, value in settings.items():
            self._set(path, value)
        self._verify(settings)

    def restore_config(self) -> None:
        """Put back every setting this session changed (runtime only, nothing is saved)."""
        changed = [p for p in self._restorable_paths() if p in self._changed]
        if not changed:
            return
        for path in changed:
            try:
                self.backend.write(path, self._original[path])
            except BackendError as exc:
                log.warning("Could not restore %s: %s", path, exc)
        readback = dict(zip(changed, self.backend.read_many(changed)))
        failed = [path for path in changed if readback.get(path) is None
                  or not math.isclose(readback[path], self._original[path], rel_tol=1e-6, abs_tol=5.1e-7)]
        if failed:
            # If a board rejects "inf", keep the tighter limit and report it.
            raise BackendError("Unconfirmed ODrive settings: " + ", ".join(failed))
        self._changed.clear()

    # --- control ---------------------------------------------------------------------------
    def arm(
        self,
        mode: ControlMode,
        *,
        vel_limit: float,
        current_lim: float,
        torque_mode_vel_limit: bool = True,
        watchdog_timeout: float | None = None,
        should_abort: Callable[[], bool] | None = None,
    ) -> None:
        """Enter closed-loop control in ``mode`` without any jump in position or torque."""
        slow = self.read_slow()
        if slow.errors:
            raise ArmError("The ODrive has errors. Clear them first.", slow.errors)
        if slow.state not in (AxisState.IDLE, AxisState.CLOSED_LOOP_CONTROL):
            raise ArmError("Wait for the ODrive to be idle before switching on.")
        p = self.p
        protections = [p.motor_is_calibrated, p.encoder_is_ready, p.enable_vel_limit, p.enable_overspeed_error]
        kt, *flags = self.read_optional([p.torque_constant, *protections])
        self.kt_device = float(kt) if kt is not None and math.isfinite(kt) and kt > 0 else None
        if self.kt_device is None:
            raise ArmError("Check the ODrive's torque_constant before switching on.")
        for path, value in zip(protections, flags):
            if value is not None and value != 1:
                raise ArmError(f"Check {path} on the ODrive before switching on.")
        if should_abort and should_abort():
            raise ArmError("Stopped while arming.")
        self._prepare_inputs(mode)
        self.set_limits(vel_limit=vel_limit, current_lim=current_lim)
        self._configure({self._torque_vel_limit_path: bool(torque_mode_vel_limit),
                         p.input_mode: int(InputMode.PASSTHROUGH), p.control_mode: int(mode)})
        if watchdog_timeout:
            self.enable_watchdog(watchdog_timeout)
        if should_abort and should_abort():
            self.disarm()
            raise ArmError("Stopped while arming.")
        if slow.state == AxisState.CLOSED_LOOP_CONTROL:
            return
        self.backend.write(p.requested_state, int(AxisState.CLOSED_LOOP_CONTROL))
        deadline = time.monotonic() + ARM_TIMEOUT_S
        while True:
            self.feed_watchdog()  # nobody else feeds it while we wait here
            state = self.current_state()
            if state == AxisState.CLOSED_LOOP_CONTROL:
                return
            if should_abort and should_abort():
                self.disarm()
                raise ArmError("Stopped while arming.")
            if time.monotonic() > deadline or state == AxisState.IDLE and self.read_errors():
                errors = self.read_errors()
                self.disarm()
                hint = "" if errors else " (no error reported; is the motor calibrated?)"
                raise ArmError("The ODrive did not enter closed-loop control" + hint, errors)
            time.sleep(0.02)

    def _prepare_inputs(self, mode: ControlMode) -> None:
        """Set safe setpoints before switching mode: zero torque/speed, hold current position."""
        p = self.p
        inputs = {p.input_torque: 0.0, p.input_vel: 0.0}
        if mode == ControlMode.POSITION:
            pos = self.backend.read(p.pos_estimate)
            if not math.isfinite(pos):
                raise BackendError("invalid hold position")
            inputs[p.input_pos] = float(pos)
        self._configure(inputs)

    def change_mode(self, mode: ControlMode, *, torque_mode_vel_limit: bool = True,
                    should_abort: Callable[[], bool] | None = None) -> None:
        self._prepare_inputs(mode)
        if should_abort and should_abort():
            raise ArmError("Stopped while changing mode.")
        self._configure({self._torque_vel_limit_path: bool(torque_mode_vel_limit),
                         self.p.control_mode: int(mode)})

    def set_limits(self, *, vel_limit: float, current_lim: float) -> None:
        if not all(math.isfinite(x) and x > 0 for x in (current_lim, vel_limit)):
            raise BackendError("invalid speed or current limit")
        torque_lim = min(float(current_lim) * self._kt(), self._original.get(self.p.torque_lim, math.inf))
        self._configure({self.p.vel_limit: float(vel_limit), self.p.torque_lim: torque_lim})

    def disarm(self) -> None:
        self.backend.write(self.p.requested_state, int(AxisState.IDLE))
        # ASCII writes have no success response. Leave the watchdog running until
        # the state machine has actually put the axis into IDLE.
        deadline = time.monotonic() + 0.15
        while self.current_state() != AxisState.IDLE:
            if time.monotonic() >= deadline:
                raise BackendError("the ODrive did not confirm idle")
            time.sleep(0.005)
        self.backend.write(self.p.input_torque, 0.0)
        self.backend.write(self.p.input_vel, 0.0)
        self.disable_watchdog()

    def set_current(self, amps: float) -> None:
        self.backend.write(self.p.input_torque, float(amps) * self._kt())

    def set_velocity(self, turns_per_s: float) -> None:
        self.backend.write(self.p.input_vel, float(turns_per_s))

    def set_position(self, turns: float, vel_ff: float | None = None) -> None:
        if vel_ff is not None:
            self.backend.write(self.p.input_vel, float(vel_ff))
        self.backend.write(self.p.input_pos, float(turns))

    # --- watchdog --------------------------------------------------------------------------
    def enable_watchdog(self, timeout_s: float) -> None:
        """Set the timeout, feed, then enable. The firmware's feed() loads its countdown from the
        current timeout, so feeding before setting it (default 0) would expire it instantly."""
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise BackendError("invalid ODrive watchdog timeout")
        self._configure({self.p.watchdog_timeout: float(timeout_s)})
        self.backend.call(self.p.watchdog_feed)
        self._watchdog_on = True  # even a missed readback may mean the watchdog is now on
        self._configure({self.p.enable_watchdog: True})
        self.backend.call(self.p.watchdog_feed)

    def feed_watchdog(self) -> None:
        if self._watchdog_on:
            self.backend.call(self.p.watchdog_feed)

    def disable_watchdog(self) -> None:
        if self._watchdog_on:
            self._configure({self.p.enable_watchdog: False})
            self._watchdog_on = False

    @property
    def watchdog_on(self) -> bool:
        return self._watchdog_on

    # --- maintenance -----------------------------------------------------------------------
    def clear_errors(self) -> list[ErrorFlag]:
        """Clear all errors; returns the errors that remain."""
        try:
            self.backend.call(SystemPaths.clear_errors)
        except PropertyUnavailable:
            pass
        remaining = self.read_errors()
        if remaining:  # older firmware: clear the registers directly
            for path in [*self.p.error_registers.values(), SystemPaths.error]:
                try:
                    self.backend.write(path, 0)
                except BackendError:
                    pass
            remaining = self.read_errors()
        return remaining

    def start_calibration(self) -> None:
        self.backend.write(self.p.requested_state, int(AxisState.FULL_CALIBRATION_SEQUENCE))

    def apply_torque_constant(self, kt: float) -> None:
        """Write torque_constant (runtime only, lost on reboot unless saved in odrivetool)."""
        if not math.isfinite(kt) or kt <= 0:
            raise BackendError("invalid torque_constant")
        # A lost reply leaves the conversion unknown, even if the write succeeded.
        self.kt_device = None
        self.backend.write(self.p.torque_constant, float(kt))
        self._verify({self.p.torque_constant: float(kt)})
