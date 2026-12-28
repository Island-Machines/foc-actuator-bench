"""A motor on a SimpleFOC board (an ESP32 FOC driver, the SimpleFOC Shield, B-G431B-ESC1…).

Works with any SimpleFOC sketch that registers its motor with Commander, using only the standard
motor commands (letter ``M`` by default): ``E`` enable, ``C`` motion control, ``T`` torque control,
``L`` limits, ``MG`` monitoring values, ``R``/``I`` phase resistance and inductance, ``WT``
modulation. Units on the board: amps, rad and rad/s at the motor shaft.

The bench firmware in ``firmware/simplefoc_bench`` adds a command (label ``bench``, letter ``B``)
with what plain Commander lacks:

* ``BI`` info: ``key=value;…`` (``fw``, ``board``, ``pp`` pole pairs, ``imax`` the firmware's hard
  current limit, ``isense`` the current the sensors can measure, ``vbus=measured|set``,
  ``temp``/``mtemp`` 1 when a driver/motor temperature sensor is fitted, ``id``)
* ``BF`` fast values: ``iq;iq_setpoint;velocity;angle``
* ``BS`` slow values: ``vbus;driver_temp;motor_temp;motor_status;faults;enabled``
* ``BW<s>`` watchdog timeout (0 = off), ``BK`` feed it, ``BC`` clear faults, ``BA`` re-run the
  sensor alignment
* ``BO<rad/s>`` overspeed trip: the firmware switches the motor off above this speed (0 = off).
  SimpleFOC doesn't limit the speed in torque mode, and the app's own check only runs at its
  sample rate, too slowly to catch an unloaded motor

The app estimates torque from the current reported in ``foc_current`` (best) or
``dc_current``. In voltage mode there is no current reading and the targets are volts, so the app
won't switch the motor on.
"""

from __future__ import annotations

import logging
import math
from collections.abc import Callable

from ..backends.base import BackendError
from ..control import (
    ControlMode,
    ErrorFlag,
    MotorState,
    decode_flags,
    unsigned_register,
)
from ..device import (
    ArmError,
    Capabilities,
    DeviceInfo,
    FastReading,
    MotorController,
    MotorParameters,
    Readiness,
    SlowReading,
    overspeed_trip,
)
from .commander import (
    CommanderError,
    CommanderLink,
    format_number,
    parse_number,
    parse_numbers,
)

log = logging.getLogger(__name__)

TWO_PI = 2.0 * math.pi
DECIMALS = 5                   # digits after the point in the board's replies

# Motion control types (MotionControlType) and the names Commander prints for them.
MOTION_CODES = {ControlMode.TORQUE: 0, ControlMode.VELOCITY: 1, ControlMode.POSITION: 2}
MOTION_NAMES = {"torque": 0, "vel": 1, "angle": 2, "vel open": 3, "angle open": 4, "angle nocascade": 5,
                "custom": 6}

# Torque control types (TorqueControlType) as Commander prints them.
FOC_CURRENT, DC_CURRENT, VOLTAGE, ESTIMATED_CURRENT = "foc curr", "dc curr", "volt", "est. curr"

# Largest phase voltage (peak) per volt of supply each modulation gives without clipping.
MODULATION_RATIO = {"SinePWM": 0.5, "SVPWM": 1.0 / math.sqrt(3), "Trap 120": 0.5, "Trap 150": 0.5}

# FOCMotorStatus
MOTOR_STATUS = {
    0: "not started",
    1: "starting",
    2: "not calibrated",
    3: "calibrating",
    4: "ready",
    8: "in an error state",
    14: "calibration failed",
    15: "start-up failed",
}
STATUS_READY, STATUS_CALIBRATING = 4, 3
STATUS_FAILED = (8, 14, 15)

# Faults the bench firmware reports (BS, BC).
BENCH_FAULTS = {
    0x1: ("WATCHDOG_EXPIRED", ("The board stopped hearing from this app (cable unplugged or app frozen) and "
                              "switched the motor off for safety.")),
    0x2: ("OVER_TEMPERATURE", "The driver or motor got too hot. Let it cool down."),
    0x4: ("UNDER_VOLTAGE", "The supply voltage dropped too low. Check the power supply and its current rating."),
    0x8: ("OVER_VOLTAGE", "The supply voltage went too high, usually from energy fed back while braking."),
    0x10: ("OVER_CURRENT", ("The measured current went well past the firmware's limit. Check the current sense "
                           "settings (shunt and gain) and the motor wiring.")),
    0x20: ("START_UP_FAILED", ("The motor's start-up (sensor alignment) failed. Check the sensor and the motor wires, "
                              "free the output, and reset the board or run the motor calibration.")),
    0x40: ("OVERSPEED", ("The motor turned faster than the speed limit allows (e.g. the arm slipped off its stop, or "
                        "the output was free in torque mode). Check the restraint, load and settings before retrying.")),
    0x80: ("INVALID_FEEDBACK", ("A configured sensor or the control loop returned an invalid value. "
                               "Check the sensor wiring and readings before clearing the fault.")),
}


def parse_info(text: str) -> dict[str, str]:
    info = {}
    for part in text.split(";"):
        key, _, value = part.partition("=")
        if key.strip():
            info[key.strip()] = value.strip()
    return info


def _float(info: dict[str, str], key: str) -> float | None:
    value = parse_number(info.get(key, ""))
    return value if value is not None and math.isfinite(value) else None


class SimpleFOCMotor(MotorController):
    family = "simplefoc"
    name = "SimpleFOC board"

    def __init__(self, link: CommanderLink, motor_letter: str = "M"):
        super().__init__()
        if len(motor_letter) != 1 or not motor_letter.isascii() or not motor_letter.isalpha():
            raise CommanderError("the motor's Commander letter must be one ASCII letter")
        self.link = link
        self.m = motor_letter
        self.bench: str | None = None          # the bench command's letter, if the sketch has one
        self.bench_info: dict[str, str] = {}
        self.capabilities = Capabilities()
        self.torque_control = ""
        self.modulation = ""
        self.voltage_limit: float | None = None
        self.max_current: float | None = None  # the bench firmware's hard current limit
        self._motion = 0
        self._motor_status: int | None = None
        self._enabled = False
        self._fast_cmds = [f"{self.m}MG7"]
        self._original: dict[str, str] = {}
        self._changed: set[str] = set()
        self._original_decimals: str | None = None
        self._watchdog_on = False
        self._warned_watchdog = False

    # --- connection ------------------------------------------------------------------------
    @property
    def description(self) -> str:
        return self.link.description

    @property
    def backend_kind(self) -> str:
        return self.link.kind

    @property
    def sim(self):
        return self.link.sim

    def close(self) -> None:
        # Probes and CLI recordings also switch the reply format, without changing
        # motor settings. Do not send any motor commands during their cleanup.
        try:
            if self._original_decimals and self._original_decimals.strip().isdigit():
                self.link.send(f"#{self._original_decimals.strip()}")
            self.link.send("@2")
        except BackendError as exc:
            log.warning("Could not restore Commander output: %s", exc)
        finally:
            self.link.close()

    @property
    def device_messages(self) -> list[str]:
        return list(self.link.device_messages)

    def _ask(self, command: str, timeout: float | None = None) -> str | None:
        return self.link.ask(command, timeout)

    def _query(self, commands: list[str]) -> list[str | None]:
        return self.link.query(commands)

    def _motor(self, *commands: str) -> list[str | None]:
        return self._query([self.m + c for c in commands])

    def _confirm(self, commands: dict[str, float]) -> None:
        """Check acknowledgments before proceeding to a dependent command."""
        for command, reply in zip(commands, self._query(list(commands))):
            if command.startswith(self.m + "C"):
                value = MOTION_NAMES.get((reply or "").strip())
            else:
                value = parse_number(reply or "")
            # Compare with the number actually sent, allowing for the board's float
            # precision and Commander rounding to DECIMALS on the way back.
            expected = float(format_number(commands[command]))
            tolerance = 0.51 * 10**-DECIMALS + 1e-6 * abs(expected)
            if value is None or not math.isfinite(value) or abs(value - expected) > tolerance:
                raise BackendError(f"board did not confirm {command!r} (reply {reply!r})")

    def _set_target(self, value: float) -> None:
        self._confirm({self.m + format_number(value): value})

    def _read_enabled(self, value: float | None) -> None:
        if value not in (0, 1):
            raise BackendError("invalid motor enable status")
        self._enabled = value == 1

    # --- reading ---------------------------------------------------------------------------
    def read_info(self) -> DeviceInfo:
        letters = self.link.scan()
        if self.m not in letters:
            found = ", ".join(f"{k} ({v})" if v else k for k, v in letters.items()) or "none"
            raise CommanderError(
                f"the sketch has no Commander command '{self.m}' for the motor (it has: {found}). Set the motor's "
                "letter in Setup, or add command.add('M', doMotor, \"motor\") to the sketch")
        self.bench = next((k for k, v in letters.items() if v.lower().startswith("bench")), None)
        if self.m == self.bench:
            raise CommanderError(f"'{self.m}' is the bench command. Choose the motor's letter in Setup.")
        self._original_decimals = self.link.ask("#")
        self.link.ask(f"#{DECIMALS}")
        if self.bench:
            self.bench_info = parse_info(self._ask(self.bench + "I") or "")
            self.max_current = _float(self.bench_info, "imax")
            if self.max_current is None or self.max_current <= 0:
                raise CommanderError("missing or invalid bench current limit (imax)")
            self._fast_cmds = [self.bench + "F"]
        else:
            probe = parse_numbers(self._ask(self._fast_cmds[0]) or "")
            if not probe or len(probe) < 7:
                self._fast_cmds = [f"{self.m}MG3", f"{self.m}MG5", f"{self.m}MG6", f"{self.m}MG0"]
        info = self.bench_info
        self.motor_thermistor_enabled = info.get("mtemp") == "1"
        self.capabilities = Capabilities(
            watchdog=bool(self.bench), motor_calibration=bool(self.bench), clear_errors=bool(self.bench),
            bus_voltage=bool(self.bench), driver_temperature=info.get("temp") == "1")
        if self.bench:
            hardware = info.get("board", "board")
            firmware = f"bench firmware {info.get('fw', '?')}"
        else:
            hardware, firmware = "board", "SimpleFOC sketch (Commander)"
        return DeviceInfo(self.link.description, self.link.kind, hardware, firmware, None, info.get("id") or "unknown",
                          controller="SimpleFOC", family=self.family, capabilities=self.capabilities)

    def _read_settings(self) -> None:
        torque, motion, enabled, vlim, modulation = self._motor("T", "C", "E", "LU", "WT")
        self.torque_control = (torque or "").strip()
        self._motion = MOTION_NAMES.get((motion or "").strip(), -1)
        self._read_enabled(parse_number(enabled or ""))
        self._set_voltage_info(vlim, modulation)

    def _set_voltage_info(self, vlim: str | None, modulation: str | None) -> None:
        self.voltage_limit = parse_number(vlim or "")
        self.modulation = (modulation or "").strip()

    def read_fast(self) -> FastReading:
        replies = self._query(self._fast_cmds)
        if self.bench:
            values = parse_numbers(replies[0] or "")
            if values is None or len(values) < 4:
                raise BackendError(f"unexpected fast reading {replies[0]!r}")
            iq, iq_set, vel, angle = values[:4]
        elif len(replies) == 1:
            values = parse_numbers(replies[0] or "")
            if values is None or len(values) < 7:
                raise BackendError(f"unexpected reading {replies[0]!r}")
            target, _vq, _vd, iq, _id, vel, angle = values[:7]
            iq_set = target if self._motion == 0 and self._enabled else 0.0  # unknown in speed/angle mode
        else:
            values = [parse_number(r or "") for r in replies]
            if any(v is None for v in values[:3]):
                raise BackendError(f"unexpected reading {replies!r}")
            iq, vel, angle, target = values
            iq_set = target if self._motion == 0 and self._enabled and target is not None else 0.0
        return FastReading(float(iq), float(iq_set), angle / TWO_PI, vel / TWO_PI)

    def read_slow(self) -> SlowReading:
        if not self.bench:
            (enabled,) = self._motor("E")
            self._read_enabled(parse_number(enabled or ""))
            return SlowReading(state=int(MotorState.CLOSED_LOOP if self._enabled else MotorState.IDLE))
        values = parse_numbers(self._ask(self.bench + "S") or "")
        if values is None or len(values) < 6:
            raise BackendError("unexpected status reading from the bench firmware")
        vbus, driver_temp, motor_temp, status, faults, enabled = values[:6]
        self._read_enabled(enabled)
        self._motor_status = unsigned_register("motor status", status)
        state = MotorState.CLOSED_LOOP if self._enabled else MotorState.IDLE
        if self._motor_status == STATUS_CALIBRATING:
            state = MotorState.CALIBRATING
        errors = decode_flags("board", faults, BENCH_FAULTS)
        return SlowReading(vbus=vbus, fet_temp=driver_temp,
                           motor_temp=motor_temp if self.motor_thermistor_enabled else math.nan,
                           state=int(state), errors=errors, raw_errors={"board": int(faults)})

    def readiness(self) -> Readiness:
        self._read_settings()
        slow = self.read_slow()
        (velocity_limit,) = self._motor("LV")
        checks: list[tuple[str, str]] = []
        blocked = ""
        torque = self.torque_control
        if torque == FOC_CURRENT:
            checks.append(("ok", "FOC current control. The app estimates torque from the board's measured Iq."))
        elif torque == DC_CURRENT:
            checks.append(("warn", ("Torque control: DC current. The board measures one current magnitude, so torque "
                                   "readings are rougher than with FOC current.")))
        else:
            what = {VOLTAGE: "voltage", ESTIMATED_CURRENT: "estimated current"}.get(torque, repr(torque))
            blocked = (f"The sketch controls the motor by {what}, so the board doesn't measure the current: the app "
                       "can't measure torque or limit the current. Use the bench firmware, or set "
                       "motor.torque_controller = TorqueControlType::foc_current with a current sensor linked.")
            checks.append(("bad", blocked))
        if self.bench:
            info = self.bench_info
            extras = ["watchdog"]
            extras.append("supply voltage" + ("" if info.get("vbus") == "measured" else " (as configured, not measured)"))
            if self.capabilities.driver_temperature:
                extras.append("driver temperature")
            if self.motor_thermistor_enabled:
                extras.append("motor temperature")
            checks.append(("ok", f"Bench firmware {info.get('fw', '?')}: {', '.join(extras)}."))
            checks.append(("info", ("SimpleFOC has no speed limiter in torque mode. The app requests a board trip at "
                                   "1.2 × your motor speed limit plus 0.1 turns/s. Allow for overshoot.")))
            sense = _float(info, "isense")
            if sense:
                checks.append(("info", (f"The nominal current sensor range is ±{sense:.3g} A. The firmware allows "
                                       f"at most {self.max_current:.3g} A. Verify the actual range on your board.")))
        else:
            checks.append(("warn", ("Plain SimpleFOC sketch: no watchdog, so if the app or the USB cable stops while the "
                                   "motor is on, the motor keeps its last command. Keep a power cutoff in reach. The bench "
                                   "firmware adds a watchdog. Supply voltage and temperature aren't reported here.")))
            checks.append(("warn", ("SimpleFOC doesn't limit the speed in torque mode. Without the bench firmware only the "
                                   "app watches it, at its sample rate: an unloaded motor can overshoot a lot before it "
                                   "is switched off. Keep the output loaded or blocked in torque mode.")))
        status = self._motor_status
        calibrated = None
        if status is not None:
            calibrated = status == STATUS_READY
            if status != STATUS_READY:
                text = MOTOR_STATUS.get(status, f"status {status}")
                checks.append(("bad", (f"Motor start-up: {text}. Free the output and run the motor calibration, or reset "
                                      "the board.")))
                if status in STATUS_FAILED:
                    blocked = blocked or f"The motor's start-up {text}."
        if math.isfinite(self.voltage_cap) and math.isfinite(self.modulation_ratio):
            limit_text = f"Voltage limit {self.voltage_limit:.3g} V"
            if self.modulation:
                limit_text += f", {self.modulation} modulation"
            supply_share = self.modulation_ratio * slow.vbus
            if math.isfinite(supply_share) and self.voltage_limit < supply_share:
                limit_text += ": the voltage limit, not the supply, sets the top speed"
            checks.append(("info", limit_text + "."))
        elif self.bench:
            checks.append(("warn", "The no-load speed test needs a known modulation and phase voltage limit."))
        vel_limit = parse_number(velocity_limit or "")
        return Readiness(
            state=slow.state,
            motor_calibrated=calibrated,
            encoder_ready=calibrated,
            errors=slow.errors,
            kt_device=None,
            current_lim=self.max_current,
            vel_limit=vel_limit / TWO_PI if vel_limit is not None and math.isfinite(vel_limit) else None,
            vel_gain=None,
            vbus=slow.vbus if math.isfinite(slow.vbus) else None,
            checks=checks,
            blocked=blocked,
        )

    def config_snapshot(self) -> dict[str, object]:
        commands = ["T", "C", "E", "LC", "LV", "LU", "R", "I", "K", "WT", "VP", "VI", "VD", "VF", "AP", "QP", "QI",
                    "SM", "SE"]
        snapshot: dict[str, object] = {}
        # Keep batches below a small Arduino serial receive buffer.
        for i in range(0, len(commands), 8):
            batch = commands[i:i + 8]
            replies = self._motor(*batch)
            snapshot.update((self.m + command, reply) for command, reply in zip(batch, replies))
        if self.bench:
            snapshot["bench_info"] = dict(self.bench_info)
        return snapshot

    def motor_parameters(self) -> MotorParameters:
        # Refresh the driver settings together with the motor constants before a speed test.
        resistance, inductance, vlim, modulation = self._motor("R", "I", "LU", "WT")
        self._set_voltage_info(vlim, modulation)
        r, inductance = parse_number(resistance or ""), parse_number(inductance or "")
        pole_pairs = _float(self.bench_info, "pp")
        return MotorParameters(r if r and math.isfinite(r) and r > 0 else None,
                               inductance if inductance and math.isfinite(inductance) and inductance > 0 else None,
                               int(pole_pairs) if pole_pairs and pole_pairs > 0 and pole_pairs.is_integer() else None)

    @property
    def modulation_ratio(self) -> float:
        """The modulation's share of the supply: half with sine PWM, 1/√3 with space-vector PWM."""
        return MODULATION_RATIO.get(self.modulation, math.nan)

    @property
    def voltage_cap(self) -> float:
        """SimpleFOC always has a phase voltage limit. A missing reply leaves it unknown."""
        v = self.voltage_limit
        return v if v and math.isfinite(v) and v > 0 else math.nan

    # --- configuration we may change -------------------------------------------------------
    def remember_config(self) -> None:
        motion, current, velocity = self._motor("C", "LC", "LV")
        self._changed.clear()
        self._original = {}
        if motion is not None and motion.strip() in MOTION_NAMES:
            self._original[self.m + "C"] = str(MOTION_NAMES[motion.strip()])
        settings = {self.m + "LC": current, self.m + "LV": velocity}
        if self.bench:
            paths = [self.bench + "O", self.bench + "W"]
            settings.update(zip(paths, self._query(paths)))
        for key, value in settings.items():
            number = parse_number(value or "")
            if number is not None and math.isfinite(number):
                self._original[key] = format_number(number)

    def restore_config(self) -> None:
        commands = {key + value: float(value) for key, value in self._original.items() if key in self._changed}
        if commands:
            self._confirm(commands)
            self._changed.clear()

    # --- control ---------------------------------------------------------------------------
    def _current(self, amps: float) -> float:
        if not math.isfinite(amps):
            raise BackendError("invalid current")
        if self.max_current:
            return max(-self.max_current, min(self.max_current, amps))
        return amps

    def _angle_now(self) -> float:
        return self.read_fast().pos * TWO_PI

    def _set_mode(self, mode: ControlMode) -> None:
        if mode not in MOTION_CODES:
            raise ArmError(f"The {self.name} can't run in {mode.name.lower()} mode from this app.")
        code = MOTION_CODES[mode]
        self._changed.add(self.m + "C")
        self._confirm({f"{self.m}C{code}": code})
        self._motion = code

    def _disable_output(self) -> None:
        (enabled,) = self._motor("E0")
        if parse_number(enabled or "") != 0:
            raise BackendError("the board did not confirm motor off")
        self._enabled = False

    def _enable_output(self) -> None:
        self._confirm({self.m + "E1": 1})
        self._enabled = True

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
        self._read_settings()
        if self.torque_control not in (FOC_CURRENT, DC_CURRENT):
            raise ArmError("The sketch doesn't control current, so the app won't switch the motor on: its commands "
                           "would be volts, not amps. Use foc_current (see the Connect checks).")
        errors = self.read_errors()
        if errors:
            raise ArmError("The board reports errors. Clear them first.", errors)
        status = self._motor_status
        if status is not None and status != STATUS_READY:
            raise ArmError(f"The motor isn't ready: its start-up {MOTOR_STATUS.get(status, f'status {status}')}.")
        if self._enabled:
            self._disable_output()
        self.set_limits(vel_limit=vel_limit, current_lim=current_lim)
        self._set_mode(mode)
        self._set_target(self._angle_now() if mode == ControlMode.POSITION else 0.0)
        if watchdog_timeout:
            self.enable_watchdog(watchdog_timeout)
        if should_abort and should_abort():
            self.disarm()
            raise ArmError("Stopped while arming.")
        self._enable_output()

    def change_mode(self, mode: ControlMode, *, torque_mode_vel_limit: bool = True,
                    should_abort: Callable[[], bool] | None = None) -> None:
        if mode not in MOTION_CODES:
            raise ArmError(f"The {self.name} can't run in {mode.name.lower()} mode from this app.")
        # Never send the next command until the previous one is confirmed. A stale
        # angle target could otherwise be applied as amps, even if ME0 was rejected.
        target = self._angle_now() if mode == ControlMode.POSITION else 0.0
        pause = (self._enabled and self._motion != MOTION_CODES[mode]
                 and MOTION_CODES[ControlMode.POSITION] in (self._motion, MOTION_CODES[mode]))
        if pause:
            self._disable_output()
        if self._enabled and self._motion != MOTION_CODES[mode]:
            self._set_target(0.0)
            self._set_mode(mode)
        else:
            self._set_mode(mode)
            self._set_target(target)
        if pause:
            if should_abort and should_abort():
                raise ArmError("Stopped while changing mode.")
            self._enable_output()

    def set_limits(self, *, vel_limit: float, current_lim: float) -> None:
        if not all(math.isfinite(x) and x > 0 for x in (current_lim, vel_limit)):
            raise BackendError("invalid speed or current limit")
        settings = {self.m + "LC": self._current(current_lim), self.m + "LV": vel_limit * TWO_PI}
        if self.bench:
            settings[self.bench + "O"] = overspeed_trip(vel_limit) * TWO_PI
        # Smaller numbers round to zero in Commander's numeric acknowledgements.
        if not all(math.isfinite(v) and v >= 10**-DECIMALS for v in settings.values()):
            raise BackendError("speed or current limit outside Commander's usable range")
        self._changed.update(settings)
        self._confirm({key + format_number(value): value for key, value in settings.items()})

    def disarm(self) -> None:
        """Motor off, then torque mode with a zero target: the safest state to leave it in."""
        self._disable_output()
        self._changed.add(self.m + "C")
        self._motor("C0", "0")
        self._motion = 0
        self.disable_watchdog()

    def set_current(self, amps: float) -> None:
        self._set_target(self._current(amps))

    def set_velocity(self, turns_per_s: float) -> None:
        self._set_target(turns_per_s * TWO_PI)

    def set_position(self, turns: float, vel_ff: float | None = None) -> None:
        self._set_target(turns * TWO_PI)

    # --- watchdog --------------------------------------------------------------------------
    def enable_watchdog(self, timeout_s: float) -> None:
        if not self.bench:
            if not self._warned_watchdog:
                log.warning("This SimpleFOC sketch has no watchdog; continuing without it")
                self._warned_watchdog = True
            return
        # BW0 disables protection. Reject values outside the sketch's millisecond timer.
        if not 0.001 <= timeout_s <= (2**32 - 1) / 1000:
            raise BackendError("invalid bench watchdog timeout")
        self._watchdog_on = True
        self._changed.add(self.bench + "W")
        self._confirm({f"{self.bench}W{format_number(timeout_s)}": timeout_s, self.bench + "K": 1})

    def feed_watchdog(self) -> None:
        if self._watchdog_on:
            self._confirm({self.bench + "K": 1})

    def disable_watchdog(self) -> None:
        if self._watchdog_on:
            self._confirm({self.bench + "W0": 0})
            self._watchdog_on = False

    @property
    def watchdog_on(self) -> bool:
        return self._watchdog_on

    # --- maintenance -----------------------------------------------------------------------
    def clear_errors(self) -> list[ErrorFlag]:
        if not self.bench:
            return []
        remaining = parse_number(self._ask(self.bench + "C") or "")
        if remaining is None:
            raise BackendError("the board did not confirm clearing its faults")
        return decode_flags("board", remaining, BENCH_FAULTS)

    def start_calibration(self) -> None:
        """Re-run the sensor alignment. The board is busy (and silent) until it finishes."""
        if not self.bench:
            raise BackendError("plain SimpleFOC sketches align their sensor when the board starts; reset the board "
                               "with the output free to run it again")
        self._watchdog_on = False
        # A ready status may predate this request, so it cannot replace the BA1 reply.
        reply = self._ask(self.bench + "A", timeout=20.0)
        if parse_number(reply or "") != 1:
            raise BackendError("the sensor alignment failed; check the sensor and motor wiring and free the output")
