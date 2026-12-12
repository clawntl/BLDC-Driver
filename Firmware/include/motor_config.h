#pragma once

// The motor: defaults for a board that has none in its settings (an iFlight
// GM3506 gimbal motor). Each board keeps its own values in its settings,
// measured by `motor id` (src/motor_id.h) or set with `set pp|r|l|kv|ilimit`;
// see docs/firmware.md#motor-firmware-111 and docs/motors.md.
// Pole pairs: magnet pole pairs on the rotor (count magnets, divide by 2).
#define MOTOR_POLE_PAIRS 11
#define MOTOR_POLE_PAIRS_MAX 60
// Phase resistance, per phase (GM3506; its datasheet's 5.6 is line to line).
#define MOTOR_PHASE_RESISTANCE 2.8f    // ohm
// Phase inductance and Kv: 0 = not measured (nothing needs them by default).
#define MOTOR_PHASE_INDUCTANCE 0.0f    // H
#define MOTOR_KV               0.0f    // rpm/V, SimpleFOC's convention (see docs)

// Motor and control settings. Board hardware (pins, sensors, current sense,
// supply sensing) is in boards/<name>/board_config.h, see docs/firmware.md#boards.

// Supply voltage feeding the DRV8316, in Volts. Used only as a FALLBACK: the
// actual value is measured at startup by the board's supply sensor (see
// hw/supply.h) and used if it falls within the sanity range below.
#define MOTOR_VOLTAGE_POWER_SUPPLY 12.0f

// A measured VIN outside this range is treated as a bad reading (e.g. board
// powered from USB only) and MOTOR_VOLTAGE_POWER_SUPPLY is used instead.
// DRV8316 operating range is 4.5-35 V.
#define SUPPLY_VOLTAGE_MIN  6.0f
#define SUPPLY_VOLTAGE_MAX  30.0f

// Phase voltage range, in Volts: the PWM outputs swing between 0 and this
// (driver.voltage_limit). It is set from the supply as the supply changes
// (see MOTOR_MAX_DUTY), and never above MOTOR_VOLTAGE_LIMIT.
//
// How much of it reaches the motor depends on the modulation. With Space
// Vector PWM (used since firmware 1.5) the largest undistorted q-axis
// voltage is this / sqrt(3), which is also what the current loop may ask
// for (motor.voltage_limit). With Sine PWM (before 1.5) it was only this / 2:
// 5 V with the old fixed 10 V limit, which capped a GM3506 at about 137
// rad/s with no current left at all, and full current only to ~20 rad/s.
//
// A cap for higher-voltage supplies; with a 3S pack (9.6-12.6 V) the duty
// limit below is what applies.
#define MOTOR_VOLTAGE_LIMIT 12.0f

// Largest PWM duty used: driver.voltage_limit = MOTOR_MAX_DUTY x the supply
// voltage (measured live, filtered). The DRV8316's current-sense amplifiers
// measure through the low-side FETs, so every phase needs some low-side on
// time in each PWM period for the current to be sampled. At 20 kHz, 0.92
// leaves 4 us. The q-axis voltage available is then
// 0.92 x supply / sqrt(3): 6.7 V at 12.6 V, 5.9 V at 11.1 V, 5.1 V at 9.6 V.
#define MOTOR_MAX_DUTY 0.92f

// How often the supply voltage is followed while FOC runs, in milliseconds,
// and the time constant of the filter on it, in seconds.
#define SUPPLY_TRACK_INTERVAL_MS 20
#define SUPPLY_TRACK_FILTER_S    0.5f

// Battery monitoring (src/battery.h; the battery type and cell count are
// board settings). The supply voltage is filtered with this time constant
// before it is compared with the battery's thresholds, so the short sag when
// the motors accelerate doesn't count; it is sampled this often.
#define BATTERY_FILTER_S            2.0f
#define BATTERY_SAMPLE_INTERVAL_MS  50
// A state is only left again once the voltage is this far (per cell) back on
// the other side of its threshold, so a voltage sitting on a threshold
// doesn't make the flags flicker.
#define BATTERY_HYSTERESIS_V_PER_CELL 0.05f
// Above full charge by more than this fraction = MISMATCH (wrong cell count
// or type set, e.g. a 4S pack on a board set to 3S).
#define BATTERY_MISMATCH_MARGIN     0.03f
// Below this per cell = no battery connected (e.g. the board runs from USB):
// no flags, and FOC may start (it then runs from whatever supply there is).
#define BATTERY_ABSENT_V_PER_CELL   1.5f

// RGB LEDs (boards with RGB_LED, see docs/firmware.md#rgb-leds). Brightness
// scales every colour, 0-255 (the WS2812B-2020s are bright at 255). The
// colours are worked out this often and only sent when they change.
#define RGB_LED_BRIGHTNESS          40
#define RGB_LED_UPDATE_MS           20
// The LEDs following the notes (CMD_SOUND with SOUND_LIGHTS): a note dims to about a
// third over DECAY, fades to dark over FADE after it ends, and the LEDs show the
// status again HOLD after the last note.
#define RGB_LED_MUSIC_DECAY_MS      400
#define RGB_LED_MUSIC_FADE_MS       150
#define RGB_LED_MUSIC_HOLD_MS       1000

// Motor phase current limit, in Amps (default; `set ilimit`). The most it
// can be set to is 90 % of the current sense range (2.75 A on the
// BLDC-Driver v0.2, 11 A on the MiniFOC Mk2), at most MOTOR_CURRENT_LIMIT_MAX.
#define MOTOR_CURRENT_LIMIT 2.0f
#define MOTOR_CURRENT_LIMIT_MAX 8.0f   // the DRV8316's peak rating

// Current (torque) loop: the q and d axis PI controllers and the filter on
// the measured currents. These are the defaults; each board keeps its own
// values in its settings (`set curp/curi/curtf` over USB, PARAM_CURRENT_* over
// CAN) and they can be changed while the motor runs. The defaults are
// SimpleFOC's own, which suit a low-resistance motor: on a GM3506 gimbal
// motor (2.8 ohm per phase, 5.6 line-to-line) the loop then follows a step in
// about 20 ms and lags behind back-EMF when the wheel speeds up. Raising I
// speeds it up (closed-loop time constant roughly (R + P) / I); see
// docs/firmware.md#current-loop.
#define CURRENT_LOOP_P_DEFAULT   3.0f      // V per A
#define CURRENT_LOOP_I_DEFAULT   300.0f    // V per A per s
#define CURRENT_LOOP_TF_DEFAULT  0.00053f  // s, = 1 / (2 pi 300 Hz)
// Accepted ranges.
#define CURRENT_LOOP_P_MAX       50.0f
#define CURRENT_LOOP_I_MAX       100000.0f
#define CURRENT_LOOP_TF_MAX      0.01f

// Anti-cogging (see src/cogging.h and docs/firmware.md#anti-cogging).
// Calibration: the position loop that turns the rotor (defaults; `cog cal`
// takes others), how fast, the most current it may use, and when it gives
// up. Worked out in a simulation of a GM3506 wheel (inertia 1.4e-5 kg m^2,
// Kt 0.054 N m/A) with a 2 ms current loop: much stiffer and the loop
// oscillates, much softer and the rotor snaps from one cogging step to the
// next instead of following.
#define COG_CAL_KP             20.0f   // A/rad
#define COG_CAL_KD             0.08f   // A/(rad/s)
#define COG_CAL_SPEED          0.25f   // rad/s: one turn each way takes ~26 s
#define COG_CAL_CURRENT_LIMIT  1.0f    // A
#define COG_CAL_STALL_RAD      0.2f    // position error that counts as "not following"
// During a calibration the current loop's I is raised to at least this (the
// position loop needs the current within ~2 ms) and the velocity filter is
// shortened to this; both go back afterwards.
#define COG_CAL_CURRENT_I      3000.0f // V/(A s)
#define COG_CAL_VELOCITY_TF    0.001f  // s
// A host current command bigger than this aborts a calibration.
#define COG_HOST_ABORT_A       0.05f   // A
// The table keeps harmonics 1..COG_HARMONICS per turn (plus 264 and 528,
// the slot/pole cogging of a 24-slot 22-pole motor); the rest of each bin is
// measurement noise. The GM3506s measured so far cog mostly at 2, 22-26 and
// 42-48 per turn.
#define COG_HARMONICS          64
// "Slots only" compensation (cogComp 2) leaves out harmonics 1..this.
#define COG_LOW_HARMONICS      3
// Compensation: the table is read ahead of the rotor by the current loop's
// response time, (phase resistance + P) / I (1.9 ms with P 3, I 3000),
// and fades out between these shaft speeds (at 15 rad/s the 48-per-turn
// component comes round 115 times a second, more than the current loop can
// follow).
#define COG_FADE_START         6.0f    // rad/s
#define COG_FADE_END           15.0f   // rad/s

// Voltage applied during sensor alignment at startup, in Volts: at most
// this, and at most the phase resistance x MOTOR_ALIGN_CURRENT (so a
// low-resistance motor doesn't get tens of amps).
#define MOTOR_VOLTAGE_SENSOR_ALIGN 3.0f
#define MOTOR_ALIGN_CURRENT        1.2f   // A

// Motor identification (`motor id`, src/motor_id.h): the largest current
// it uses (also at most half the current limit), how fast it turns the
// rotor, and the current loop it suggests: P = L / tau, I = R / tau.
#define MOTOR_ID_CURRENT      1.0f    // A
#define MOTOR_ID_SPEED_LOW    10.0f   // rad/s, Kv measured between these speeds
#define MOTOR_ID_SPEED_HIGH   25.0f   // rad/s
#define CURRENT_LOOP_AUTO_TAU 0.002f  // s

// How often the shaft velocity is broadcast over CAN, in microseconds.
#define SHAFT_VELOCITY_TELEMETRY_INTERVAL_US 10'000

// If no current command (in this node's current frame) arrives for this long while FOC
// is running, the target current is forced to 0 A (motor freewheels) until
// commands resume. Protects against a crashed host or unplugged CAN cable.
#define COMMAND_TIMEOUT_MS 100

// How often the CMD_DRIVER_STATUS heartbeat is sent over CAN, in milliseconds.
// It also carries the live supply voltage (see hw/supply.h).
#define CAN_STATUS_INTERVAL_MS 100

// How often the DRV8316 fault status is polled over SPI while FOC runs.
#define DRV_STATUS_POLL_INTERVAL_MS 500

// Independent watchdog timeout, in microseconds. Started once FOC is running
// (initFOC() blocks for seconds, so it can't be running before that) and
// reloaded every loop(). Once started it cannot be stopped until reset.
#define WATCHDOG_TIMEOUT_US 250'000

// At boot, wait up to this long for a serial terminal to open so the startup
// messages aren't missed. Continues immediately once a terminal connects.
// On the robot (no USB host) it always waits the full time; `config` and
// `status` show the same information later anyway.
#define BOOT_SERIAL_WAIT_MS 500

// After changing the DRV8316 buck voltage (3.3 V power-on default -> 5 V),
// wait this long for the 5 V rail (CAN transceiver, 3.3 V LDO) to settle.
// The buck itself settles in well under a millisecond. Only waited when the
// voltage actually changes, not on every FOC start.
#define DRV8316_BUCK_SETTLE_MS 10

// SimpleFOC's BLDCMotor::init() waits 500 ms before and 500 ms after
// enabling the driver; this replaces both (see FastInitBLDCMotor).
#define MOTOR_INIT_SETTLE_MS 10

// Current-sense zero offset calibration at FOC start: this many readings,
// 1 ms apart (SimpleFOC's own LowsideCurrentSense takes 2000, i.e. 2 s).
// 250 averages the ADC noise to well under 1 mA.
#define CURRENT_SENSE_OFFSET_ROUNDS 250
