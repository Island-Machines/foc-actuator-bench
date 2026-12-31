# FOC Actuator Bench

Bench-test an actuator driven by a FOC motor controller: an **ODrive V3.6** or a **SimpleFOC board**
(such as the ESP32 FOC driver boards). More controllers can be added. Measure its torque live, while it works, and with
automated **stall (peak torque)** and **holding torque** tests. Then measure everything a **robot
simulator** needs to know about it: friction, rotor inertia, no-load and corner speed, backlash,
gearbox stiffness and continuous current, exported in one file. Keep a profile per actuator, each on
its own controller, and export one model each. Runs on **Windows**,
**macOS** (Apple Silicon and Intel) and **Linux**. Includes a simulator of both controllers, so you can try everything without hardware.

Formerly *ODrive Actuator Bench* and, before that, *ODrive Torque Meter*: settings, profiles and
the data folder carry over on the first start.

![Simulator results after a stall test](docs/images/measure.png)

The screenshots show simulated loads. Choose limits for your own motor, driver and fixture
before connecting hardware.

## What it does

- **Live torque**: big output-torque readout with peak, mean and RMS, plus motor current, speed,
  angle, bus voltage, power and temperature, with live charts.
- **Stall test (peak torque)**. Secure the arm against a rigid stop. The app ramps up to the target,
  holds it briefly and releases. It requests a stop if movement exceeds the configured angle.
- **Hold test (holding torque)**: the motor holds its position while you apply a load.
- **Operational torque**: watch and record torque while the actuator runs (motor off, or in torque,
  speed or position control).
- **Weight calibration**: hang known weights on a lever arm to measure the real torque per amp
  (corrects an inexact motor constant) and how much of it is left after gearbox friction.
- **Simulation model** tests measure the joint and export the values with their sources. See
  [Measuring an actuator for robot simulation](docs/simulation-model.md).
- **Recording**: every sample to CSV (opens in Excel/Numbers), plus a results folder per test.
- **Motor controls** include a STOP request, command limits and support for controller watchdogs.
  Read [Safety](#safety) before connecting hardware.

## How the torque is measured

The controller has no torque sensor. It measures the motor's torque-producing current (*Iq*), and
torque follows from it:

```
motor torque  = Kt × Iq            with Kt ≈ 8.27 / KV   [N·m per amp]
output torque = motor torque × gear ratio × gearbox efficiency
```

After a weight calibration the app uses the measured value instead:
`output torque = K_cal × Iq`.

How accurate is it?
- The datasheet estimate depends on KV and gearbox losses. Check it against known loads.
- Weight calibration estimates torque **before gearbox friction**. It averages up and down
  sweeps to cancel the part of friction that reverses with direction. Check the fit and residuals
  over the range you intend to use.
- Friction takes its share when the actuator pushes or lifts, and in some gearboxes it grows with the
  load. Our 36:1 cycloidal actuator makes 65.5 N·m at 22 A by this calibration, but only about 41 N·m
  of it reaches the output. The calibration result therefore also shows the torque per amp while
  lifting the heaviest calibration load. That value applies to the tested conditions.
- At very high currents motors saturate magnetically, so the real peak torque can be somewhat lower
  than the current-based estimate. Verify delivered torque independently, for example with a load cell.
- While the actuator accelerates, part of the torque goes into accelerating the motor and arm.

## Before you start

> Secure the actuator, support any load and keep an independent power cutoff within reach.
> Opening a serial port can reset a SimpleFOC board and **move the motor during alignment**,
> even for a connection check. Free the output before connecting.

With an **ODrive**:

- ODrive **V3.6** with firmware **0.5.x** (0.5.6 is the latest and recommended).
- The ODrive is already **set up for your motor** (motor and encoder calibrated; it works in
  odrivetool). The app can re-run the motor calibration, but it doesn't configure a new motor.
- The ODrive's **DC power supply is on**. USB alone does not power the ODrive.
- A **USB data cable** from the ODrive to the computer (some cables only charge).
- The actuator is **clamped down** so it can't move around.

With a **SimpleFOC board** (ESP32 FOC drivers and others):

- The board runs the **bench firmware** from `firmware/simplefoc_bench` (recommended: it adds a
  watchdog, supply voltage, temperature and an overspeed trip), or your own SimpleFOC sketch with
  Commander and current control.
- Its USB port, or a **USB-serial adapter** on its TX, RX and GND, is plugged into the computer.
- The setup, step by step: **[Measuring an actuator on a SimpleFOC board](docs/simplefoc.md)**.

## Install and start

### macOS

1. **Install Python** 3.12 or 3.13: download the macOS installer from
   [python.org/downloads](https://www.python.org/downloads/) and run it.
2. **Get the app**: on this GitHub page click **Code → Download ZIP** and unzip it (or
   `git clone` the repository).
3. **Start it**: open **Terminal**, type `bash ` (with a space), drag the file `start_mac.command`
   from the app folder into the Terminal window, and press Enter.

The first start installs everything into a private folder (`.venv` inside the app folder). This
needs internet and takes a few minutes. After that, the same command starts the app straight away.

> Double-clicking `start_mac.command` also works if the file is executable. If macOS says it
> "cannot be opened because it is from an unidentified developer", use the Terminal method above.

### Windows

1. **Install Python** 3.12 or 3.13 from [python.org/downloads](https://www.python.org/downloads/).
   During setup, tick **"Add python.exe to PATH"**.
2. **Get the app**: **Code → Download ZIP**, then unzip it.
3. **Double-click `start_windows.bat`**. The first start installs everything (a few minutes).

### Linux

1. **Install Python** 3.10 or newer with its `venv` module. On Ubuntu and Debian:
   `sudo apt install python3 python3-venv`.
2. **Allow serial ports** once: `sudo usermod -aG dialout $USER`, then log out and in again.
3. **Get the app**: **Code → Download ZIP** and unzip it (or `git clone` the repository).
4. **Start it** from the app folder: `bash start_linux.sh`. The first start installs everything (a few
   minutes).

### On every system

Keep the launch script, `scripts/prepare_env.py`, `requirements.txt` and `actuator_bench/` together.
The launcher checks its local `.venv` and can retry an interrupted installation. If the environment
uses an incompatible Python, move `.venv` aside before restarting. The launcher leaves it in place.

The ODrive's USB serial port usually works with the operating system's built-in driver.
Some USB-serial adapters need a separate driver from their manufacturer, such as Silicon Labs
for CP210x or WCH for CH340.

### Try it without hardware

On the Connect page choose **Simulator (no hardware)**. "Arm against a fixed object" is set up for
the stall test, and "Arm with a hanging weight" for the calibration. It simulates whichever controller
the profile is on. You can also start straight into it with `python -m actuator_bench --sim`.

## Using the app

The app guides you through three steps: **1 Setup → 2 Connect → 3 Measure**.

### 1 · Setup: enter your actuator's values

![Setup step](docs/images/setup.png)

| Field | What to enter |
|---|---|
| Motor driven by | ODrive V3.6 or SimpleFOC board. |
| Motor connected to (ODrive) | M0 or M1 on the ODrive. |
| Motor command letter (SimpleFOC) | The letter the sketch registers the motor under: `M` for the bench firmware. |
| Motor KV *or* torque constant | KV from the motor's datasheet (rpm per volt), or Kt in N·m/A if you know it. |
| Pole pairs, phase resistance and inductance | The speed test uses these when the controller lacks them. A nonzero inductance requires a known pole-pair count. |
| Gear ratio | Motor turns per output turn, e.g. `9` for a 9:1 planetary. `1` for direct drive. |
| Gearbox efficiency | Leave 100 % if unknown; the weight calibration replaces it. |
| Max motor current | Limit for current commands. The controller's own limits also apply. |
| Max output speed | Output speed command limit. See [Safety](#safety) for torque mode, overshoot and stop delays. |
| Torque unit | N·m, kgf·cm or lbf·in. Files always store N·m. |

Values are checked as you type. **Next** unlocks when everything is valid. **Save as new profile…**
copies the setup values and starts with empty calibration and test results. Returning to Setup
disconnects the previous controller. Use a separate profile for simulator runs. A calibration marked
as simulated must be disabled or removed before connecting to hardware.

### 2 · Connect

![Connect step](docs/images/connect.png)

For an ODrive, **Auto** with port auto-detection tries USB serial and can fall back to the official
ODrive Python library. For firmware 0.5.2 and 0.5.3 it can switch to that library after the
serial probe only if the device IDs match. Selecting a specific port keeps the connection on
that port. With several devices attached, select the port and check the serial number and
axis before enabling power.
For a SimpleFOC board, choose **USB serial (Commander)**, its port and the sketch's baud rate.
The checklist shows the following information.

- firmware version
- whether the motor and encoder are calibrated
- any errors, in plain English
- whether the ODrive's torque constant matches your values
- the controller's current limit and bus voltage
- for a SimpleFOC board: whether it controls current, and what the bench firmware adds

Buttons, where the controller supports them: **Clear errors**, **Run motor calibration** (the output
must be free to move) and **Write my Kt to the ODrive** (optional: the app already corrects for a
mismatch).

### 3 · Measure

- **Live readouts and charts.** Hover over the charts to read exact values. **Pause** freezes the
  chart while sampling and recording continue. **Window** sets the time span. The dashboard's
  **Peak / Mean / RMS** use the smoothed display values. CSV recordings use the raw samples.
- **Manual control.** With the motor off you are only monitoring. **Switch motor on** in Torque,
  Speed or Position (hold) mode, then use the slider or the number field. Operational torque is
  whatever the dashboard shows while the actuator does its job; record it with **Record**.
- **Stall test (peak torque).**
  1. Press the arm firmly against something solid (bench, clamp, end stop) in the direction you test.
  2. Enter the target torque (the maximum allowed by your current limit is shown) and the times.
     Keep the hold short: a stalled motor heats up quickly.
  3. Press **Start stall test** and keep your hands clear.

  You get the peak torque, the current at the peak, the average while holding, how far the arm
  moved and the temperature rise. Movement beyond the allowed angle aborts the test and triggers
  a stop request.
- **Hold test.** The motor holds its position while you push the arm, hang a weight or run your rig.
  You get the peak and the steady holding torque. The torque limit decides when the actuator gives
  way.
- **Calibration.** You need a rigid arm of known length on the output and two or three known weights
  (e.g. 0, 0.5 and 1 kg).
  1. Enter the arm length.
  2. Make the arm level (by hand with the motor off, or press **Hold the arm** and jog it). Check
     with a spirit level, then press **Arm is level: set horizontal**.
  3. For each weight, enter it and press **Measure this weight**. The arm sweeps slowly ±10°
     around horizontal; averaging the up and down movement cancels friction.
  4. Press **Compute calibration**. It shows the torque per amp before friction and while lifting. Then
     **Save to profile**: from then on, torque readings use the value before friction.
  5. Before **Release the arm**, support the arm or remove the weight: it drops when the motor
     switches off.

![Calibration with the simulator](docs/images/calibration.png)

### Simulation model

The **Simulation model** tab measures what a robot simulator needs to know about the actuator, one
test per tab:

| Tab | Measures | The output must be |
|---|---|---|
| Friction | Coulomb friction and damping | free to turn through the travel |
| Inertia | the inertia the rotor and gearbox add to the joint | free to swing ±20° |
| No-load speed | no-load and corner speed at your battery voltage, motor back-EMF | free to spin |
| Backlash | gearbox play and stiffness | clamped both ways |
| Thermal | continuous current | blocked, as for the stall test |
| Gear ratio | the real gear ratio | turned by hand, motor off |

Each tab explains its setup and the conditions that abort the test. Successful results are
kept on the profile. Driver temperature alone cannot establish a motor's continuous rating.
**Overview and export** lists every value with where it came from (measured, calculated, from
Setup, or not measured yet) and exports them as one JSON file for the simulator. For several
actuators, switch profile in Setup and export each one: one file per actuator.

![Simulation model overview](docs/images/model-overview.png)

The full guide, with the order to run the tests, what each result means, how accurate it is and its
limitations: **[Measuring an actuator for robot simulation](docs/simulation-model.md)**.

### Where your data goes

Recordings and test results go to **Documents/FOC Actuator Bench** (or the folder an earlier version
used; change it under
**File → Change data folder**). A saved test has a `summary.json` and, when available,
`data.csv` and chart images. Check the test's `success` and `message` before using a partial run.
Recording CSVs start with `#` lines for settings and device identification. The GUI adds a suffix
if a filename is already in use. Saving a new calibration ends any open recording so one file
uses a single torque scale.

## Safety

- **Keep a hardware power cutoff within reach.** Clamp the actuator down, support any load that
  could fall if torque disappears and keep people and cables clear. A controller can already be
  active on connection. Tests and calibration can move the output without a separate manual enable.
- **STOP** requests motor off and cancels pending motion commands. **Esc** works from the main
  window. **Space** is reserved for typing in edit fields. Dialogs, a stalled application, blocked
  I/O or a lost link can delay or prevent a stop. SimpleFOC startup and alignment can block serial
  commands. If the stop is unconfirmed, assume the motor may still be on.
- The weight sweep's own **Stop** ends the sweep and keeps holding the arm. **STOP**, disconnect
  and shutdown request motor off and can release the weight.
- The optional **watchdog** uses a one-second timeout by default on supported controllers.
  It monitors communication from the worker. A frozen display can leave that worker running.
  A plain Commander sketch can keep its last command indefinitely after losing USB.
- **Restrain the output in torque mode.** Measured speed and current can overshoot. Some ODrive
  torque tests temporarily increase the controller's velocity limit to allow the requested torque.
  The app still requests a stop after two consecutive readings above 1.2 × the applicable motor
  speed limit plus 0.1 motor turns/s. This check depends on fresh feedback. See the
  [SimpleFOC guide](docs/simplefoc.md#what-differs-from-the-odrive) for the board-side check.
- **Stalled motors heat up fast.** Keep stall holds short. A driver temperature reading cannot
  tell you the winding temperature.
- On a clean disconnect the app tries to restore temporary limits, modes and watchdog settings.
  Check the controller after a lost link or restoration warning. **Write my Kt** intentionally
  lasts until reboot. The app does not save controller settings to flash.

## Troubleshooting

| Problem | What to do |
|---|---|
| "No ODrive serial port found" | Switch the ODrive's DC power on (USB doesn't power it). Try another cable or USB port. Run `python -m actuator_bench ports` (inside `.venv`) to list ports. |
| "didn't answer like an ODrive" | The ODrive's USB port may be set to another protocol. Use the **Official ODrive library** connection, or in odrivetool run `odrv0.config.usb_cdc_protocol = 3` then `odrv0.save_configuration()`. |
| Official library: "could not claim interface" | Only one program can use that connection. Close odrivetool (the USB serial connection doesn't have this limit). |
| Motor won't switch on | Look at the Connect checklist: clear errors, and make sure the motor is calibrated and the encoder is ready. |
| Torque mode gives less torque than set at standstill | Check the ODrive torque limiter (`vel_limit × vel_gain`) and configured current and torque limits. The Stall test adjusts the velocity limit while the arm is blocked. |
| `WATCHDOG_TIMER_EXPIRED` | Check the cable, power and host responsiveness. Resolve the interruption before clearing errors. |
| Firmware 0.5.2 / 0.5.3 | These have ASCII-protocol bugs. Use the Official library connection or update to 0.5.6. |
| SimpleFOC board problems | See the troubleshooting table in [the SimpleFOC guide](docs/simplefoc.md#troubleshooting). |
| Anything else | **Help → Save debug report…** collects versions, the current profile, file paths, serial ports, device details, settings and recent log messages. Review the file before sharing it. |

## Command-line tools

`info` and `monitor` send no motion commands. Opening a port can still reset a board and trigger
startup alignment. SimpleFOC probes temporarily change Commander's reply format.

```
python -m actuator_bench ports                         # list serial ports, ODrives and adapters marked
python -m actuator_bench --sim info                    # ODrive simulator
python -m actuator_bench --sim monitor --controller simplefoc --kv 380 --seconds 2
python -m actuator_bench info                          # board, firmware, state, errors, configuration
python -m actuator_bench monitor --kv 100 --gear 9     # print live torque (Ctrl+C to stop)
python -m actuator_bench monitor --csv run.csv --seconds 30
python -m actuator_bench info --controller simplefoc --port COM7 --baud 115200
python -m actuator_bench monitor --controller simplefoc --kv 380
```

Run them with the app's Python: `.venv/bin/python` on macOS/Linux, `.venv\Scripts\python` on
Windows. For `info` and `monitor`, put `--sim` before the command or `--connection simulator`
after it. `monitor --csv` requires a new filename. For SimpleFOC, supply either `--kv` or `--kt`.

## For developers

```
actuator_bench/
  control.py           control modes, motor states, faults: the same words for every controller
  device.py            MotorController: what the app needs from any controller
  controllers/         odrive (an ODrive axis), simplefoc (a SimpleFOC motor), commander (its protocol)
  odrive_api.py        ODrive firmware 0.5.x property paths, enums, error codes with explanations
  backends/            serial_io (shared line reader), serial_backend (ODrive ASCII over USB),
                       native_backend (official odrive library),
                       simulator (virtual ODrive + actuator), sim_serial (fake serial port),
                       sim_simplefoc (fake SimpleFOC board on the same physics)
  acquisition.py       background worker: polling, torque, procedures, commands
  procedures.py        stall test, hold test, calibration sweep
  calibration.py       known-weight calibration math
  model_tests.py       friction, inertia, no-load speed, backlash and thermal tests
  identification.py    the fits behind them (friction, inertia, motor model, backlash, heating)
  model_export.py      every measured value, with its source, as one simulation model
  torque.py            Kt, gear ratio, units, filters, statistics
  recorder.py, settings.py, diagnostics.py, cli.py
  ui/                  PySide6 interface (setup, connect and measure pages, live charts,
                       the Simulation model tab and its result charts)
scripts/prepare_env.py shared environment setup for the three launchers
tests/                 unit, protocol, launcher, end-to-end and GUI tests (no hardware required)
firmware/simplefoc_bench/   the bench firmware for SimpleFOC boards (Arduino, ESP32)
firmware/as5047p_encoder_test/   standalone encoder check
```

```
python -m venv .venv && .venv/bin/pip install -r requirements.txt pytest
.venv/bin/python -m pytest          # runs headless; set QT_QPA_PLATFORM=offscreen on CI
.venv/bin/python -m actuator_bench --sim
```

GitHub Actions runs the tests on macOS, Windows and Ubuntu (Python 3.10 and 3.13), and each system's
launch script once.

Built on the ODrive 0.5.6 documentation: [getting started](https://docs.odriverobotics.com/v/0.5.6/getting-started.html),
[ASCII protocol](https://docs.odriverobotics.com/v/0.5.6/ascii-protocol.html),
[API reference](https://docs.odriverobotics.com/v/0.5.6/fibre_types/com_odriverobotics_ODrive.html);
and on SimpleFOC's [Commander](https://docs.simplefoc.com/commander_interface) (Arduino-FOC 2.4.0 source).
To add another controller, implement `MotorController` (device.py) in `controllers/`.

## License

Copyright (c) 2026 Island Machines.

FOC Actuator Bench is licensed under the **GNU Affero General Public License v3.0 (`AGPL-3.0-only`)** — see [LICENSE](LICENSE). Commercial dual licensing is available for organizations that require commercial use without AGPL-3.0 copyleft obligations — see [COMMERCIAL-LICENSE.md](COMMERCIAL-LICENSE.md) or contact **hello@islandmachines.dev**.

Contributions are governed by [CLA.md](CLA.md) (see [CONTRIBUTING.md](CONTRIBUTING.md)).

ODrive is a trademark of ODrive Robotics; this project isn't affiliated with them, nor with the SimpleFOC project.

If you distribute your own build, please identify the publisher. You can credit Island Machines™ without suggesting we tested or endorsed your version. See our [brand guidelines](https://github.com/Island-Machines/.github/blob/main/profile/README.md#brand-use).
