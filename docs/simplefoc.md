# Measuring an actuator on a SimpleFOC board

The app works with [SimpleFOC](https://docs.simplefoc.com) sketches that expose their motor through
**Commander**, SimpleFOC's text command interface, such as the ESP32 FOC driver boards (ESP32-WROOM-32E,
three half bridges, inline current sensing on two phases). The available measurements depend
on the sketch and sensors.

> **Power-up and opening the serial port can move the motor.** Secure the actuator, remove
> the load, free the output and keep an independent hardware cutoff in reach. The sketch cannot
> process STOP or run its normal watchdog loop while [sensor alignment](https://docs.simplefoc.com/foc_implementation)
> is blocking. This includes startup and the **Run motor calibration** command (`BA`).

There are two ways to run the board:

| | Bench firmware (recommended) | Your own SimpleFOC sketch |
|---|---|---|
| What to flash | `firmware/simplefoc_bench` from this folder | any sketch with `command.add('M', doMotor, "motor")` |
| Watchdog for lost communication | enabled by the app when selected | **no** standard Commander watchdog |
| Overspeed check | in the board loop and the app | only by the app, at its sample rate |
| Supply voltage (needed for the No-load speed test) | yes (measured, or the value you set) | no |
| Temperature (needed for the Thermal test) | if a sensor is fitted | no |
| Re-run the sensor alignment from the app | yes | reset the board instead |

The app requires **current control** to switch on the motor. Use `TorqueControlType::foc_current`
with the current sensors linked. It also accepts `dc_current`, which gives a rougher torque estimate.
Voltage control and estimated current cannot supply the required measurement.

## 1. Wire it

1. **Motor** phases to the board's A, B and C terminals.
2. **Position sensor** (magnetic encoder on the motor) to the board's sensor header: an AS5600 (I2C) or
   an AS5047P (SPI).
3. **Computer**: if the board has no USB socket (most ESP32 FOC driver boards don't), use a 3.3 V
   USB-serial adapter (CP2102, CH340 or FTDI) on the board's programming header: adapter **TX to the
   board's RX**, adapter **RX to the board's TX**, and **GND to GND**. Check the header's labels on the
   board or in its documentation. Leave the adapter's 3.3 V/5 V pin unconnected when the board has its
   own supply.
4. **Power supply** to the DC input (within the board's rating, e.g. 12–35 V). Use a current-limited
   bench supply for the first run.
5. **Clamp the actuator** to the bench, and leave the output free to turn for the first start: the
   board turns the motor a little to align its sensor every time it starts.

## 2. Flash the bench firmware

1. Install the [Arduino IDE](https://www.arduino.cc/en/software) (or arduino-cli), the **esp32** board
   package (Boards Manager, by Espressif) and the **Simple FOC** library (Library Manager).
   The compile-tested combination is **Simple FOC 2.4.0** and **esp32 3.0.7** for ESP32 Dev
   Module. The SPI constructor in this sketch requires an API absent in 2.3.4.
2. Open `firmware/simplefoc_bench/simplefoc_bench.ino`.
3. Fill in the **CONFIGURE** block at the top:
   - **Pins**: the firmware defaults match the **FOC_ESP32_V1.1 20A board** in
     [this pinout and example](https://community.simplefoc.com/t/does-anybody-has-schematics-and-code-example-on-this-20a-ali-board/6398/4):
     PWM A/B/C = GPIO 16/17/5, shared enable = GPIO 4, current sense A/B = GPIO 39/36,
     and AS5047P CS = GPIO 13. Its SPI header uses SCK/MISO/MOSI = GPIO 18/19/23, which
     are the ESP32's default SPI pins. Confirm your PCB is V1.1; do not use these assignments
     for a different revision. For another board, copy the pin numbers from its schematic or
     example sketch. The current-sense pins must be on the ESP32's ADC1 (GPIO 32–39).
   - **Current sensing**: the shunt resistance per phase and the amplifier's gain. "R020" printed on a
     shunt means 0.020 Ω; two in parallel make 0.010 Ω. INA240A2 amplifiers have a gain of 50.
   - **Motor**. Check the pole pairs, resistance, KV and alignment voltage. The example uses
     11 pole pairs and `ALIGN_VOLTAGE = 0.5` V. Verify motor and driver limits independently.
     After a driver failure, investigate the cause before applying power again.
   - **Mechanical interference**: the firmware applies 10 ms and 5 ms low-pass filters to velocity and q/d current
     feedback to reduce vibration and switching-noise effects without excessive phase lag. Adjust `VELOCITY_FILTER_TF` and
     `CURRENT_FILTER_TF` in the sketch if the mechanism still needs more filtering; larger values add delay.
     The first 500 ms of `BF` velocity readings after enable are held at zero while the estimate
     settles. This also affects host plots, exported samples and the app's overspeed check.
     Firmware 1.2 checks the internal velocity from enable onward.
   - **Position control**: the sketch explicitly uses conservative cascaded-loop gains
     (`P_angle.P = 5`, velocity `P = 0.05`, `I = 0`, `D = 0`) instead of relying on library defaults.
     The velocity integrator is initially disabled to prevent persistent current saturation while tuning.
     Tune the position P gain only after stable low-current tests.
   - **Sensor**: uncomment the one you have and set its pins.
     The AS5047P is configured for a conservative 1 MHz SPI clock to improve noise
     tolerance; increase `SENSOR_SPI_CLOCK_HZ` only after stable operation is confirmed.
   - **Supply and sensors**. Without a voltage sensor the sketch reports the configured
     `SUPPLY_VOLTAGE`. Bus voltage and both temperature inputs are disabled by default.
     For a measured bus, verify the physical divider and input ratings across the entire operating
     and fault range. Both trip points must fit inside the [classic ESP32 ADC measurement range](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/adc.html)
     at 11 dB attenuation (150–3100 mV). The placeholder 11:1 divider would put 38 V at about
     3455 mV on the pin. Enabling that combination fails compilation. Check the hardware
     separately, including the thermistor type, divider and ADC pin assignments.
   - Set `BOARD_PINS_CHECKED` to 1 **only after verification**. The default 0 blocks compilation.
     Setting it to 1 acknowledges your review. It cannot verify the wiring.
4. Choose the board **ESP32 Dev Module**, the adapter's port, and upload. To flash, most ESP32 boards
   need GPIO0 held low while they reset (a BOOT button, a jumper, or an adapter that does it through
   DTR/RTS): follow the board's own instructions.
5. Open the Serial Monitor at **115200** baud and press the board's reset button. With the output free,
   the motor twitches while it aligns, then `MOT: Ready.` appears. If it says `MOT: Init FOC failed`,
   check the sensor wiring, the pole pairs and the alignment voltage. **Close the Serial Monitor** before
   connecting the app: only one program can use the port.

### Test the AS5047P by itself

To check encoder readings without initializing or driving the motor, open
`firmware/as5047p_encoder_test/as5047p_encoder_test.ino`, upload it to the ESP32, and open the Serial
Monitor at **115200** baud. Slowly turn the encoder magnet by hand: the sketch prints the 14-bit count
(0–16383) and angle in degrees every 100 ms. The count should change as the magnet turns and wrap near
one full revolution. This test uses CS GPIO 13 and the ESP32 default SPI pins (SCK/MISO/MOSI = GPIO
18/19/23).

## 3. Set up the app

In **Setup**, make a **new profile for this actuator** (Save as new profile…), so its calibration and
simulation model stay separate from your other actuators:

| Field | Example: BE4108 380 KV, direct drive |
|---|---|
| Motor driven by | SimpleFOC board |
| Motor command letter | M (the bench firmware's) |
| Motor KV | 380 |
| Pole pairs | 11 |
| Phase resistance / inductance | from the datasheet if you have them (the No-load speed test uses them) |
| Gear ratio | your actuator's (1 for direct drive) |
| Max motor current | at most the firmware's limit, shown on the Connect page |
| Max output speed | within the verified limits of the motor, gearbox, fixture and controller |

On **Connect**, choose **USB serial (Commander)**, the adapter's port (marked CP210x, CH340, FTDI…) and
the baud rate (115200 for the bench firmware), then **Connect**. The checklist shows what the board
can do, its current limit and any fault. Then measure as on the ODrive:
[Measuring an actuator for robot simulation](simulation-model.md).

## Several actuators

Make one profile per actuator, each with its own controller. A profile keeps its calibration and its
simulation-model results, so you can measure an ODrive actuator one day and a SimpleFOC one the next.
On **Overview and export**, export each profile's model (one JSON file each).

## What differs from the ODrive

- **Speed in torque mode.** Restrain the output. The app requests a `BO` trip at 1.2 × the
  motor speed limit plus 0.1 motor turns/s, converted to rad/s. Firmware 1.2 trips after 61
  consecutive loop readings above the threshold. The delay depends on loop rate. The host
  checks two consecutive samples and is the only check on a plain Commander sketch.
- **Watchdog.** The app sets `BW` when enabled in Setup and feeds it with `BK`. In firmware
  1.2, reading telemetry no longer renews the timeout. The worker can keep feeding it even
  when the GUI is unresponsive. On disconnect the app tries to restore the original limits,
  mode, trip and timeout. It restores the decimal setting when known and returns Commander
  to user-friendly output (`@2`).
- **Alignment.** Firmware 1.2 permits `BA` only while disabled, with the driver and current
  sensing initialized and no unrelated faults. It rejects Commander's direct alignment,
  characterization and automatic tuning commands (`MFR`, `MFP`, `MFC`). The app requires
  a `BA1` reply to confirm a fresh alignment. A board can already report ready before the request.
- **Top speed.** SimpleFOC applies at most its `voltage_limit` per phase, and space-vector modulation
  gives at most 1/√3 of the supply (sine modulation 1/2). The No-load speed test records both, and the
  export works the speeds out for your robot's battery voltage from them.
- **Motor constants.** The ODrive measures phase resistance and inductance in its motor calibration;
  SimpleFOC only knows them if the sketch sets them. Enter them in Setup otherwise.
- **Current range.** The current sensors read about ±1.65 V ÷ (shunt × gain): ±3.3 A with 0.01 Ω and a
  gain of 50. The firmware caps the requested current at the lower of `HARD_CURRENT_LIMIT`
  and 90% of this nominal range (**2.97 A with the example settings**). Check the actual
  sensor, ADC and power-stage limits independently.

## Troubleshooting

| Problem | What to do |
|---|---|
| No port appears | Try another cable or adapter. If the adapter still doesn't show up, install its maker's driver (Silicon Labs for CP210x, WCH for CH340). |
| "no answer like a SimpleFOC sketch" | Close the Serial Monitor. Check the baud rate, that TX and RX are crossed over, and that the sketch calls `command.run()` in `loop()`. |
| "has no Commander command 'M'" | The sketch registers the motor under another letter: enter that letter in Setup. |
| "controls the motor by voltage" | Use the bench firmware, or set `foc_current` and link the current sensors in your sketch. |
| Motor start-up failed | Free the output, check the sensor and phase wiring, then **Run motor calibration** on the Connect page (bench firmware) or reset the board. |
| Torque reads far too high or low | Check the shunt value and amplifier gain in the firmware, then do the weight calibration. |
| `WATCHDOG_EXPIRED` | Check USB, sleep and worker responsiveness. Resolve the interruption before clearing errors. |
| `OVERSPEED` | Check the fixture, load, encoder and requested torque before another run. |
| `INVALID_FEEDBACK` | Check configured ADC inputs for saturation, open or shorted sensors, and invalid control-loop values. Resolve the fault before clearing it while the motor is off. |
