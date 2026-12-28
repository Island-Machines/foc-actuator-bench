// SimpleFOC bench firmware for FOC Actuator Bench.
//
// A SimpleFOC sketch for an ESP32 FOC driver board (three half bridges with
// inline current sensing, e.g. the "ESP32 FOC 20A" boards with IR2104 gate
// drivers and INA240 amplifiers). The app drives the motor through SimpleFOC's
// standard Commander motor command ('M'). The 'B' command adds what a bench
// needs and plain Commander lacks:
//
//   BI          info: fw, board, pole pairs, current limits, sensors fitted
//   BF          iq;iq_setpoint;velocity;angle  (A, A, rad/s, rad at the motor)
//   BS          vbus;driver_temp;motor_temp;motor_status;faults;enabled
//   BW<s>       watchdog timeout in seconds (0 = off)
//   BK          feed the watchdog
//   BO<rad/s>   overspeed trip (0 = off)
//   BC          clear faults while off and reply with those remaining
//   BA          re-run alignment (the motor turns, keep the output free)
//
// Tested with the Arduino "Simple FOC" library 2.4.0 (Library Manager) and
// the ESP32 board package. Setup guide: docs/simplefoc.md in the app's folder.

#include <SimpleFOC.h>
#include <errno.h>

// ================================================================================================
// CONFIGURE FOR YOUR BOARD, MOTOR AND SENSOR
//
// Pin assignments below match the FOC_ESP32_V1.1 board documented at:
// https://community.simplefoc.com/t/does-anybody-has-schematics-and-code-example-on-this-20a-ali-board/6398/4
// Verify the PCB revision before flashing a different board.
// ================================================================================================
#ifndef BOARD_PINS_CHECKED
#define BOARD_PINS_CHECKED 0
#endif

#define BOARD_NAME "ESP32 FOC 20A V1.1"
#define SERIAL_BAUD 115200 // the app's Connect page must use the same rate

// --- Motor
// -------------------------------------------------------------------------------------
#define POLE_PAIRS 11            // BE4108: 22 magnets = 11 pole pairs
#define PHASE_RESISTANCE 0.193  // ohm, measured phase resistance
#define MOTOR_KV 380             // rpm/V, if you know it (else NOT_SET)
#define ALIGN_VOLTAGE 0.5 // V for sensor alignment. Review for your hardware before enabling.
// Low-pass filters for mechanical vibration and current-sense switching noise.
// Increase these values for more filtering, at the cost of response delay.
#define VELOCITY_FILTER_TF 0.01 // s: velocity feedback filter
#define CURRENT_FILTER_TF 0.005 // s: q/d current feedback filters; keep inner-loop lag low
// Conservative cascaded position-loop gains; tune upward only after stable testing.
#define POSITION_P_GAIN 5.0
#define VELOCITY_P_GAIN 0.05
#define VELOCITY_I_GAIN 0.0
#define VELOCITY_STARTUP_SETTLE_MS 500 // discard the encoder's first transient after enabling

// --- Power stage
// -------------------------------------------------------------------------------
#define PIN_PWM_A 16 // FOC_ESP32_V1.1 phase A
#define PIN_PWM_B 17 // FOC_ESP32_V1.1 phase B
#define PIN_PWM_C 5  // FOC_ESP32_V1.1 phase C
#define PIN_ENABLE 4 // Shared gate-driver enable
#define SUPPLY_VOLTAGE                                                         \
  24.0 // V: your power supply (also reported when PIN_VBUS isn't fitted)

// --- Current sensing (inline, phases A and B)
// --------------------------------------------------
#define SHUNT_OHM                                                              \
  0.01 // CHANGE: the shunt per phase (two R020 in parallel = 0.01)
#define AMP_GAIN 50.0 // INA240A1 = 20, A2 = 50, A3 = 100, A4 = 200
#define PIN_CS_A 39 // Phase A amplifier output (ADC1)
#define PIN_CS_B 36 // Phase B amplifier output (ADC1)
#define HARD_CURRENT_LIMIT                                                     \
  15.0 // A: the most the app may ask for (also capped by what the sensors read)

// --- Position sensor: uncomment one
// ------------------------------------------------------------
// #define SENSOR_AS5600               // I2C magnetic encoder
#define SENSOR_AS5047 // SPI magnetic encoder
#if defined(SENSOR_AS5600) && defined(SENSOR_AS5047)
#error "Select only one position sensor."
#endif
#if defined(SENSOR_AS5600)
#define PIN_SDA 21 // AS5600 SDA on P2
#define PIN_SCL 22 // AS5600 SCL on P2
#elif defined(SENSOR_AS5047)
#define PIN_SENSOR_CS 13 // AS5047P CS on P2; SPI uses SCK 18, MISO 19, MOSI 23
#define SENSOR_SPI_CLOCK_HZ 1000000L // conservative clock for longer/noisier sensor wiring
#endif

// --- Optional sensors (-1 = not fitted)
// --------------------------------------------------------
#define PIN_VBUS -1 // ADC pin on a divider from the supply
#define VBUS_DIVIDER                                                           \
  11.0 // placeholder only. Match the actual divider and both thresholds before enabling.
#define VBUS_MIN                                                               \
  10.0 // V: below this the motor is switched off (only if PIN_VBUS is fitted)
#define VBUS_MAX 38.0 // V: above this too
#define PIN_DRIVER_NTC                                                         \
  -1 // ADC pin of an NTC on the power stage (10k NTC to GND, 10k to 3.3 V)
#define PIN_MOTOR_NTC -1 // ADC pin of an NTC in the motor (same wiring)
#define NTC_BETA 3950.0
#define TEMP_LIMIT 90.0 // degC: above this the motor is switched off
// ================================================================================================

#if !BOARD_PINS_CHECKED
#error                                                                         \
    "Set your board's pins in the CONFIGURE block (see docs/simplefoc.md), then set BOARD_PINS_CHECKED to 1."
#endif

#define FIRMWARE_VERSION "1.2"

// Classic ESP32, 12-bit ADC at 11 dB attenuation. Check the board's actual range and
// divider independently. A saturated ADC cannot detect a higher supply voltage.
constexpr int ADC_MIN_MV = 150;
constexpr int ADC_MAX_MV = 3100;
static_assert(PIN_VBUS < 0 ||
              (VBUS_DIVIDER > 0 && VBUS_MIN < VBUS_MAX &&
               VBUS_MIN * 1000.0 > ADC_MIN_MV * VBUS_DIVIDER &&
               VBUS_MAX * 1000.0 < ADC_MAX_MV * VBUS_DIVIDER),
              "Check VBUS_DIVIDER and VBUS_MIN/MAX against the ESP32 ADC range.");

// Faults reported by BS (same bits as the app's controllers/simplefoc.py).
#define FAULT_WATCHDOG 0x01
#define FAULT_OVER_TEMPERATURE 0x02
#define FAULT_UNDER_VOLTAGE 0x04
#define FAULT_OVER_VOLTAGE 0x08
#define FAULT_OVER_CURRENT 0x10
#define FAULT_START_UP 0x20
#define FAULT_OVERSPEED 0x40
#define FAULT_INVALID_FEEDBACK 0x80

BLDCMotor motor = BLDCMotor(POLE_PAIRS, PHASE_RESISTANCE, MOTOR_KV);
BLDCDriver3PWM driver =
    BLDCDriver3PWM(PIN_PWM_A, PIN_PWM_B, PIN_PWM_C, PIN_ENABLE);
InlineCurrentSense current_sense =
    InlineCurrentSense(SHUNT_OHM, AMP_GAIN, PIN_CS_A, PIN_CS_B, _NC);

#if defined(SENSOR_AS5600)
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
#elif defined(SENSOR_AS5047)
MagneticSensorSPI sensor =
    MagneticSensorSPI(AS5047_SPI, PIN_SENSOR_CS, SENSOR_SPI_CLOCK_HZ);
#else
#error "Choose a position sensor in the CONFIGURE block."
#endif

Commander command = Commander(Serial);

// The amplifier's output swings about half the ADC range either way.
const float SENSE_RANGE_A = 1.65f / (SHUNT_OHM * AMP_GAIN);
const float MAX_CURRENT = min((float)HARD_CURRENT_LIMIT, 0.9f * SENSE_RANGE_A);

bool driver_ready = false;
bool current_sense_ready = false;
bool current_sense_aligned = false;
uint8_t faults = 0;
uint32_t watchdog_ms = 0; // 0 = off
uint32_t last_feed_ms = 0;
float overspeed_rad_s = 0.0f; // 0 = off
uint16_t overspeed_loops = 0;
uint16_t over_current_loops = 0;
uint16_t hard_oc_loops = 0;
uint32_t stall_high_v_since_ms = 0;
uint32_t enabled_at_ms = 0;
float vbus = SUPPLY_VOLTAGE;
float driver_temp = NAN;
float motor_temp = NAN;
uint32_t last_slow_ms = 0;

// --- output helpers
// ----------------------------------------------------------------------------
bool talking() { return command.verbose != VerboseMode::nothing; }

void number(float value) { Serial.print(value, (int)command.decimal_places); }

void reply_start(char sub) {
  // Commander has printed 'B' already in machine-readable mode; the sub-command
  // follows.
  if (command.verbose == VerboseMode::machine_readable)
    Serial.print(sub);
}

bool is_get(const char *value) {
  return value[0] == '\n' || value[0] == '\r' || value[0] == '\0';
}

// A bad value must never turn a protection off, as atof("bad") == 0 would.
bool parse_limit(const char *text, float &value) {
  char *end = nullptr;
  errno = 0;
  value = strtof(text, &end);
  return end != text && is_get(end) && errno != ERANGE &&
         isfinite(value) && value >= 0.0f;
}

// --- sensors
// -----------------------------------------------------------------------------------
float sensor_millivolts(int pin) {
  // Calibrated millivolts at full scale may be well below the 3.3 V supply.
  int raw = analogRead(pin);
  if (raw == 0 || raw >= 4095)
    return NAN;
  float mv = analogReadMilliVolts(pin);
  return mv > ADC_MIN_MV && mv < ADC_MAX_MV ? mv : NAN;
}

float read_ntc(int pin) {
  float mv = sensor_millivolts(pin);
  if (!isfinite(mv))
    return NAN;
  float r = 10000.0f * mv / (3300.0f - mv); // NTC to GND, 10k to 3.3 V
  return 1.0f / (logf(r / 10000.0f) / NTC_BETA + 1.0f / 298.15f) - 273.15f;
}

void read_slow_sensors() {
  if (PIN_VBUS >= 0)
    vbus = sensor_millivolts(PIN_VBUS) / 1000.0f * VBUS_DIVIDER;
  if (PIN_DRIVER_NTC >= 0)
    driver_temp = read_ntc(PIN_DRIVER_NTC);
  if (PIN_MOTOR_NTC >= 0)
    motor_temp = read_ntc(PIN_MOTOR_NTC);
}

// --- safety
// ------------------------------------------------------------------------------------
void reset_drive_values() {
  // With the motor disabled, loopFOC() and move() leave their previous values in place.
  motor.target = 0.0f;
  motor.current_sp = 0.0f;
  motor.current.q = motor.current.d = 0.0f;
  motor.voltage.q = motor.voltage.d = 0.0f;
}

void stop_output() {
  if (driver_ready)
    motor.disable();
  reset_drive_values();
}

void trip(uint8_t fault) {
  faults |= fault;
  stop_output();
}

uint8_t check_conditions() {
  uint8_t found = 0;
  if ((PIN_DRIVER_NTC >= 0 && !isfinite(driver_temp)) ||
      (PIN_MOTOR_NTC >= 0 && !isfinite(motor_temp)) ||
      (PIN_VBUS >= 0 && !isfinite(vbus)))
    found |= FAULT_INVALID_FEEDBACK;
  if (PIN_VBUS >= 0 && vbus < VBUS_MIN)
    found |= FAULT_UNDER_VOLTAGE;
  if (PIN_VBUS >= 0 && vbus > VBUS_MAX)
    found |= FAULT_OVER_VOLTAGE;
  if (driver_temp > TEMP_LIMIT || motor_temp > TEMP_LIMIT)
    found |= FAULT_OVER_TEMPERATURE;
  return found;
}

bool ready_to_run() {
  return driver_ready && current_sense_ready && current_sense_aligned &&
         motor.motor_status == FOCMotorStatus::motor_ready;
}

void safety() {
  uint32_t now = millis();
  if (now - last_slow_ms >= 50) {
    last_slow_ms = now;
    read_slow_sensors();
    uint8_t found = check_conditions();
    if (found && motor.enabled)
      trip(found);
  }
  if (!motor.enabled) {
    over_current_loops = 0;
    hard_oc_loops = 0;
    overspeed_loops = 0;
    stall_high_v_since_ms = 0;
    return;
  }
  // Only explicit BK heartbeats renew the configured timeout. Unsigned elapsed time
  // also works across the millis() rollover.
  if (watchdog_ms && now - last_feed_ms >= watchdog_ms) {
    trip(FAULT_WATCHDOG);
    return;
  }
  if (!isfinite(motor.shaft_velocity) || !isfinite(motor.shaft_angle)) {
    trip(FAULT_INVALID_FEEDBACK);
    return;
  }

  // The host has already included the overspeed margin in BO. Retain the noise debounce.
  // This check remains active immediately after enabling; startup filtering must not hide a runaway.
  if (overspeed_rad_s > 0 && fabsf(motor.shaft_velocity) > overspeed_rad_s) {
    overspeed_loops++;
    if (overspeed_loops > 60) {
      trip(FAULT_OVERSPEED);
      return;
    }
  } else {
    overspeed_loops = 0;
  }

  // Keep current sensing active even in voltage/dc_current modes so safety() is never blind
  if (motor.torque_controller != TorqueControlType::foc_current &&
      current_sense_aligned) {
    DQCurrent_s dq = current_sense.getFOCCurrents(motor.electrical_angle);
    motor.current.q = motor.LPF_current_q(dq.q);
    motor.current.d = motor.LPF_current_d(dq.d);
  }

  // Overcurrent: check full DQ current vector magnitude inside the actual ADC sense range
  const float over_current_trip =
      min(1.5f * MAX_CURRENT, 0.98f * SENSE_RANGE_A);
  const float i_mag = hypotf(motor.current.q, motor.current.d);
  if (!isfinite(i_mag) || !isfinite(motor.current_sp) ||
      !isfinite(motor.voltage.q) || !isfinite(motor.voltage.d)) {
    trip(FAULT_INVALID_FEEDBACK);
    return;
  }
  if (i_mag > over_current_trip) {
    over_current_loops++;
    if (over_current_loops > 80)
      trip(FAULT_OVER_CURRENT);
  } else {
    over_current_loops = 0;
  }
  if (i_mag > max(1.85f, 1.15f * SENSE_RANGE_A)) {
    hard_oc_loops++;
    if (hard_oc_loops > 15)
      trip(FAULT_OVER_CURRENT);
  } else {
    hard_oc_loops = 0;
  }
  // Low-speed high-voltage stall guard (catches open-loop/voltage-mode locked-rotor stalls)
  if (fabsf(motor.voltage.q) > 3.5f && fabsf(motor.shaft_velocity) < 5.0f) {
    if (!stall_high_v_since_ms)
      stall_high_v_since_ms = now;
    else if (now - stall_high_v_since_ms > 100)
      trip(FAULT_OVER_CURRENT);
  } else {
    stall_high_v_since_ms = 0;
  }

}

// --- commands
// ----------------------------------------------------------------------------------
void do_motor(char *cmd) {
  if (cmd[0] == 'E' && !is_get(cmd + 1)) {
    // Only an explicit ME1 can enable the gate driver. Re-read the sensors even
    // if the last 50 ms poll was good. A failed driver must not receive PWM calls.
    bool enable = cmd[1] == '1' && is_get(cmd + 2);
    if (enable) {
      read_slow_sensors();
      faults |= check_conditions();
      if (!ready_to_run())
        faults |= FAULT_START_UP;
      if (watchdog_ms && (uint32_t)(millis() - last_feed_ms) >= watchdog_ms)
        faults |= FAULT_WATCHDOG;
    }
    if (!enable || faults) {
      stop_output();
      if (talking()) {
        reply_start('E');
        Serial.println(0);
      }
      return;
    }
    enabled_at_ms = millis();
  }
  // Commander's blocking routines bypass the bench interlocks. FC (tuning)
  // can also start motor characterisation if the inductance is unknown.
  if (cmd[0] == 'F' && (cmd[1] == 'R' || cmd[1] == 'P' || cmd[1] == 'C')) {
    if (talking()) {
      reply_start('F');
      reply_start(cmd[1]);
      Serial.println("err");
    }
    return;
  }
  if (cmd[0] == 'L' && cmd[1] == 'C' && !is_get(cmd + 2)) {
    float requested;
    if (!parse_limit(cmd + 2, requested) || requested <= 0.0f) {
      trip(FAULT_INVALID_FEEDBACK);
      if (talking()) {
        reply_start('L');
        reply_start('C');
        Serial.println("err");
      }
      return;
    }
    if (requested > MAX_CURRENT) {
      motor.updateCurrentLimit(MAX_CURRENT);
      char query[] = "LC\n";
      command.motor(&motor, query);
      return;
    }
  }
  command.motor(&motor, cmd);
  // Commander also accepts a current limit as an extra velocity/angle argument.
  if (!isfinite(motor.target) || !isfinite(motor.current_limit) ||
      motor.current_limit <= 0.0f) {
    trip(FAULT_INVALID_FEEDBACK);
  } else if (motor.current_limit > MAX_CURRENT) {
    motor.updateCurrentLimit(MAX_CURRENT);
  }
}

void do_bench(char *cmd) {
  char sub = cmd[0];
  const char *value = cmd + 1;
  if (!talking())
    return;
  reply_start(sub);
  if (sub != 'W' && sub != 'O' && !is_get(value)) {
    Serial.println("err");
    return;
  }
  switch (sub) {
  case 'I':
    Serial.print("fw=" FIRMWARE_VERSION ";board=" BOARD_NAME ";pp=");
    Serial.print(POLE_PAIRS);
    Serial.print(";imax=");
    number(MAX_CURRENT);
    Serial.print(";isense=");
    number(SENSE_RANGE_A);
    Serial.print(PIN_VBUS >= 0 ? ";vbus=measured" : ";vbus=set");
    Serial.print(PIN_DRIVER_NTC >= 0 ? ";temp=1" : ";temp=0");
    Serial.print(PIN_MOTOR_NTC >= 0 ? ";mtemp=1" : ";mtemp=0");
#if defined(ESP32)
    Serial.print(";id=");
    Serial.print((uint32_t)(ESP.getEfuseMac() >> 32), HEX);
    Serial.print((uint32_t)ESP.getEfuseMac(), HEX);
#endif
    Serial.println();
    break;
  case 'F':
    number(motor.current.q);
    Serial.print(';');
    number(motor.current_sp);
    Serial.print(';');
    number(motor.enabled && (uint32_t)(millis() - enabled_at_ms) < VELOCITY_STARTUP_SETTLE_MS
               ? 0.0f : motor.shaft_velocity);
    Serial.print(';');
    number(motor.shaft_angle);
    Serial.println();
    break;
  case 'S':
    number(vbus);
    Serial.print(';');
    number(driver_temp);
    Serial.print(';');
    number(motor_temp);
    Serial.print(';');
    Serial.print((int)motor.motor_status);
    Serial.print(';');
    Serial.print((int)faults);
    Serial.print(';');
    Serial.println((int)motor.enabled);
    break;
  case 'W':
    if (!is_get(value)) {
      float seconds;
      if (!parse_limit(value, seconds) || (seconds > 0 && seconds < 0.001f) ||
          round(seconds * 1000.0) > UINT32_MAX) {
        Serial.println("err");
        break;
      }
      watchdog_ms = (uint32_t)round(seconds * 1000.0);
      last_feed_ms = millis();
    }
    number(watchdog_ms / 1000.0f);
    Serial.println();
    break;
  case 'K':
    last_feed_ms = millis();
    Serial.println(1);
    break;
  case 'O':
    if (!is_get(value)) {
      float speed;
      if (!parse_limit(value, speed)) {
        Serial.println("err");
        break;
      }
      overspeed_rad_s = speed;
    }
    number(overspeed_rad_s);
    Serial.println();
    break;
  case 'C':
    read_slow_sensors();
    if (!motor.enabled) {
      faults = check_conditions();
      if (!ready_to_run())
        faults |= FAULT_START_UP;
      reset_drive_values();
    }
    Serial.println((int)faults);
    break;
  case 'A': {
    read_slow_sensors();
    faults |= check_conditions();
    if (!driver_ready || !current_sense_ready)
      faults |= FAULT_START_UP;
    if (motor.enabled || !current_sense_ready || !driver_ready ||
        (faults & ~FAULT_START_UP)) {
      Serial.println(0);
      break;
    }
    stop_output();
    // Let SimpleFOC determine the sensor direction relative to the phase order.
    // Encoder rotation direction alone is not sufficient for safe commutation.
    motor.sensor_direction = Direction::UNKNOWN;
    motor.zero_electric_angle = NOT_SET;
    SimpleFOCDebug::enable(NULL);
    // Only skip current-sense alignment if it has already succeeded; avoid double gain inversion.
    motor.linkCurrentSense(current_sense_aligned ? nullptr : &current_sense);
    motor.enable(); // re-enable gate driver so initFOC() can actually energize the phases
    int ok = motor.initFOC();
    motor.linkCurrentSense(&current_sense);
    stop_output();
    if (ok)
      current_sense_aligned = true;
    SimpleFOCDebug::enable(&Serial);
    read_slow_sensors();
    faults = check_conditions();
    if (!ok || !ready_to_run())
      faults |= FAULT_START_UP;
    Serial.println(faults ? 0 : 1);
    break;
  }
  default:
    Serial.println("err");
  }
}

// --- setup and loop
// ----------------------------------------------------------------------------
void setup() {
  // The documented board has an active-high gate enable.
  pinMode(PIN_ENABLE, OUTPUT);
  digitalWrite(PIN_ENABLE, LOW);
  Serial.begin(SERIAL_BAUD);
  SimpleFOCDebug::enable(&Serial);
  // Keep diagnostics available even after a failed initialisation.
  command.add('M', do_motor, "motor");
  command.add('B', do_bench, "bench");
  read_slow_sensors();
  faults = check_conditions();
  if (faults) {
    faults |= FAULT_START_UP;
    return;
  }

#if defined(SENSOR_AS5600)
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  sensor.init(&Wire);
#else
  SPI.begin(18, 19, 23, PIN_SENSOR_CS);
  sensor.init(&SPI);
#endif
  motor.linkSensor(&sensor);

  driver.voltage_power_supply = SUPPLY_VOLTAGE;
  driver.voltage_limit = SUPPLY_VOLTAGE;
  driver_ready = driver.init() != 0;
  if (!driver_ready) {
    digitalWrite(PIN_ENABLE, LOW);
    faults |= FAULT_START_UP;
    return;
  }
  motor.linkDriver(&driver);
  current_sense.linkDriver(&driver);

  motor.torque_controller = TorqueControlType::foc_current;
  motor.controller = MotionControlType::torque;
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.voltage_limit =
      SUPPLY_VOLTAGE / _SQRT3; // all that space-vector PWM can give
  motor.voltage_sensor_align = ALIGN_VOLTAGE;
  motor.current_limit = min(
      1.0f, MAX_CURRENT); // the app sets its own when it switches the motor on
  motor.velocity_limit = 20.0f;
  motor.LPF_velocity.Tf = VELOCITY_FILTER_TF;
  motor.P_angle.P = POSITION_P_GAIN;
  motor.PID_velocity.P = VELOCITY_P_GAIN;
  motor.PID_velocity.I = VELOCITY_I_GAIN;
  motor.PID_velocity.D = 0.0f;

  // Current control PI gains and filters (lowered for low-resistance BLDC to prevent buzzing/oscillation)
  motor.PID_current_q.P = 0.05f;
  motor.PID_current_q.I = 10.0f;
  motor.PID_current_d.P = 0.05f;
  motor.PID_current_d.I = 10.0f;
  motor.LPF_current_q.Tf = CURRENT_FILTER_TF;
  motor.LPF_current_d.Tf = CURRENT_FILTER_TF;

  if (!motor.init()) {
    trip(FAULT_START_UP);
    return;
  }
  current_sense_ready = current_sense.init() != 0;
  read_slow_sensors();
  faults |= check_conditions();
  if (!current_sense_ready || faults) {
    trip(FAULT_START_UP);
    return;
  }
  motor.linkCurrentSense(&current_sense);
  motor.sensor_direction = Direction::UNKNOWN;
  current_sense_aligned = motor.initFOC() != 0;
  stop_output();
  if (!ready_to_run())
    faults |= FAULT_START_UP;
  read_slow_sensors();
  faults |= check_conditions();
  last_feed_ms = millis();
}

void loop() {
  if (driver_ready && current_sense_ready) {
    motor.loopFOC();
    motor.move(); // Commander supplies the target
    safety();
  }
  command.run();
}
