# Firmware guide

The firmware is a [PlatformIO](https://platformio.org/) project in [`Firmware/`](../Firmware). It uses the STM32duino Arduino core, [SimpleFOC](https://github.com/simplefoc/Arduino-FOC) 2.4.0 and [SimpleFOCDrivers](https://github.com/simplefoc/Arduino-FOC-drivers) 1.0.9. Library versions are pinned in `platformio.ini`.

The same source tree builds for several boards that share the STM32G431 + DRV8316 design but differ in pins and parts. Each board has its own build environment (see [Boards](#boards)).

One firmware image serves every board of a type. Per-board settings are stored in flash and changed over the USB serial console or CAN, so you don't need a separate build for each motor. These settings are the board's node ID (and so its CAN IDs), direction inversion, and a stored FOC alignment.

## Build environments

| Environment | Board | Purpose |
|---|---|---|
| `bldc_driver_v02` (default) | BLDC-Driver v0.2 | The real firmware: FOC current control commanded over CAN |
| `bldc_driver_v02_test` | BLDC-Driver v0.2 | Bench and bring-up firmware, driven from the USB serial console only (no CAN) |
| `minifoc_mk2` | MiniFOC Mk2 | The real firmware |
| `minifoc_mk2_test` | MiniFOC Mk2 | Bench and bring-up firmware |
| `bldc_driver_v02_boot`, `minifoc_mk2_boot` | | The CAN bootloader (firmware 1.12), written to `boards/<name>/bootloader.bin` |

Every board has a `<name>`, a `<name>_test` and a `<name>_boot` environment, defined in `boards/<name>/board.ini`.

In the rest of this guide, "`driver`" means a board's firmware environment and "`motor_test`" its `_test` environment.

```bash
cd Firmware
```

```bash
pio run -e bldc_driver_v02                 # build
```

```bash
pio run -e bldc_driver_v02 -t upload       # flash over USB DFU (bootloader + firmware)
```

```bash
pio device monitor                # serial console, 115200 baud
```

## Flashing

`upload_protocol = dfu` is the default. It uses the STM32 ROM bootloader over USB-C, so no programmer is needed. You can enter DFU mode in several ways:

- Hold **BOOT** while you press **RST** or plug in USB.
- Type `dfu` in the serial console (works in both firmwares). From firmware 1.12 the board resets and the CAN bootloader starts the ST bootloader, from the reset state (a direct jump from the running firmware no longer brings up USB DFU now that the firmware starts at `0x08001000`).
- BLDC-Driver only: press the **USER** button (PB12) while the `driver` firmware is running. (On MiniFOC the BOOT button is the CAN RX pin and can't be read by the firmware.)

To use an ST-Link on the SWD header instead, switch to `upload_protocol = stlink` in `platformio.ini`.

**What a USB upload writes (firmware 1.12).** The firmware sits after a 4 KB CAN bootloader (see [Flash layout](#flash-layout)). Each build writes `.pio/build/<env>/<env>-<version>-full.bin` (bootloader and firmware), and `-t upload` writes that file at `0x08000000`, so a USB upload always installs the bootloader too. PlatformIO's log still says "Uploading firmware.bin"; the next line names the image actually sent. dfu-util ends with "Error during download get_status" because the board restarts as soon as the image is written; `scripts/dfu_upload.py` takes "File downloaded successfully" as the result, so Upload reports SUCCESS. Don't flash `firmware.bin` on its own: it is linked for `0x08001000`. With another tool (`dfu-util`, STM32CubeProgrammer), flash the `-full.bin` at `0x08000000`.

**Over CAN (firmware 1.12).** Once a board has the CAN bootloader, it can be updated over the bus with `<env>-<version>.bin` (the update image), from CAN Bench (**Firmware…** on a motor card) or from the robot's controller. See [Firmware update over CAN](firmware-update.md).

> [!NOTE]
> A DFU upload erases only the flash pages it writes, so the saved board settings survive a reflash. A **full-chip erase** (for example from STM32CubeProgrammer) wipes them, and the board then comes back up unconfigured.

## First-time setup

A freshly flashed board is **unconfigured**: CAN stays off, and the LED blinks quickly. Open the serial monitor and run:

```text
set node 1           # 1-15. Selects the CAN IDs (see can-protocol.md); `set side left|right` = node 1 / 2
set invert on|off    # optional
save                 # write to flash, verify, reboot
```

### Storing the FOC alignment (optional)

By default, every FOC start runs SimpleFOC's sensor alignment, which nudges the motor for 1–3 seconds. To skip the alignment on later boots:

1. Start FOC once with `start` in the console or `CMD_START_FOC` over CAN.
2. Type `cal store`, then `save`.

From then on, the stored sensor direction and zero electric angle are used, and the status heartbeat sets `STATUS_FLAG_CALIBRATION_USED`.

> [!WARNING]
> If you remount the motor, magnet or encoder, run `cal clear` and then `save`. Otherwise FOC runs with the wrong electrical angle.

### Another motor (optional)

The board starts with an iFlight GM3506's values (11 pole pairs, 2.8 Ω). For any other motor, run `motor id` once before the first `start`, then `save`. See [Motor](#motor-firmware-111).

## Serial console reference (`driver`)

The console runs at 115200 baud. Lines end in LF or CR, and commands are case-insensitive.

| Command | Description |
|---|---|
| `help`, `?` | List commands |
| `config`, `status` | Show the firmware, board and serial number, active and pending settings, driver state, CAN IDs, supply voltage, battery, commanded current |
| `set node 1-15` | Set the board's CAN node ID (sets its CAN IDs) |
| `set side left\|right` | Shorthand for node 1 / node 2 |
| `set invert on\|off` | Flip the sign of commanded current and reported velocity |
| `set curp <V/A>` | Current loop P (default 3). Applies at once |
| `set curi <V/(A·s)>` | Current loop I (default 300). Applies at once |
| `set curtf <ms>` | Current filter time constant, in ms (default 0.53). Applies at once |
| `set cells 2-5\|off` | Battery cells in series (default `off`). Applies at once |
| `set battery lipo\|lihv\|liion\|dc\|off` | Power source: a battery type; `dc` = a DC power supply; `off` = not set (the default). No battery checks for `dc` and `off`. Applies at once |
| `battery` | Battery state and the pack voltage of each threshold |
| `motor` | The last motor identification's results |
| `motor id` | Identify the motor: resistance, inductance, pole pairs and Kv (~20 s; FOC not started since boot, wheel free). See [Motor](#motor-firmware-111) |
| `motor abort` | Stop an identification |
| `set pp <n>` | Motor pole pairs (default 11). Used from the next start; a change also clears the stored alignment and the anti-cogging table |
| `set r <Ω>` / `set l <mH>` / `set kv <rpm/V>` | Motor phase resistance / inductance / Kv (what `motor id` measures) |
| `set ilimit <A>` | Current limit (default 2 A). Applies at once |
| `led test` | RGB LEDs (MiniFOC Mk2): each LED red, green, blue and white in turn, 1 s per step, to check the chain and colour order by eye |
| `led <r> <g> <b>` / `led auto` | RGB LEDs: hold one colour (0-255 each, scaled by `RGB_LED_BRIGHTNESS`) until `led auto`; not saved |
| `cur` | Show the current loop in use and the FOC loop rate |
| `cur defaults` | Current loop back to the defaults (applies at once) |
| `cur auto` | Current loop from the motor's R and L: P = L / 2 ms, I = R / 2 ms (applies at once) |
| `cal store` | Keep this boot's FOC alignment (FOC must already be running) |
| `cal clear` | Forget the stored alignment |
| `cog` | Anti-cogging status |
| `cog on\|slots\|off` | Anti-cogging compensation: on, slots only (the lowest harmonics left out), off. Applies at once |
| `cog cal [kp kd speed]` | Measure the cogging (FOC running, wheel free, ~55 s). Optional position loop gains (A/rad, A/(rad/s)) and sweep speed (rad/s) |
| `cog refine [kp kd speed]` | Measure again with the table applied and add what is left |
| `cog abort` / `cog clear` | Stop a calibration / forget the table |
| `cog dump` | Print the table (and the last calibration's forward and backward curves) as CSV. Over CAN: `COG_READ` / `COG_INFO` |
| `tone <Hz> [ms] [vol%] [square] [q] [lights]` | Play a note through the motor (FOC running; defaults 500 ms, 50 %, sine, d axis; `q`: on the q axis, louder; `lights`: the RGB LEDs show it, and volume 0 lights them without sound or FOC). `tone stop` silences it. See [Sound](#sound-firmware-113) |
| `save` | Stop the motor, write settings to flash, verify and reboot |
| `revert` | Discard unsaved changes |
| `start` | Start FOC from the console (bench use; normally sent over CAN) |
| `reboot` | Reset the MCU |
| `dfu` | Reboot into the USB DFU bootloader |

`set` and `cal` only change the **pending** settings. Nothing takes effect until `save`, with some exceptions that also apply at once: the current loop (`set curp/curi/curtf`, `cur defaults`, `cur auto`), so it can be tuned on a running motor; anti-cogging on/off; the battery (`set cells`, `set battery`); and the current limit. The motor's pole pairs are used from the next `start`, also before `save`. `save` keeps them all, and `revert` goes back to the saved values. The same parameters can be set over CAN (`PARAM_CURRENT_*`, `PARAM_COG_COMP`, `PARAM_BATTERY_*`, `PARAM_POLE_PAIRS` … `PARAM_CURRENT_LIMIT`; see the [CAN protocol](can-protocol.md)).

### Current loop

The board runs SimpleFOC's FOC current control: a PI controller per axis turns the error between the commanded and the measured current into a voltage. Its defaults (P = 3 V/A, I = 300 V/(A·s), filter 0.53 ms) suit low-resistance motors. On a higher-resistance gimbal motor the loop is slow: with R = 2.8 Ω per phase (GM3506; its datasheet's 5.6 Ω is line-to-line) the actual current follows a step in the command with a time constant of roughly (R + P) / I ≈ 20 ms, and it falls behind whenever the motor speeds up, because the back-EMF rises faster than the integral can follow. A balancing robot sees that as torque lag.

**From the motor (firmware 1.11).** `motor id` sets P = L / τ and I = R / τ with τ = 2 ms (`CURRENT_LOOP_AUTO_TAU`); `cur auto` does the same from the stored R and L. The PI controller's zero then cancels the motor's own L/R time constant, and the loop follows a step with time constant τ. On the GM3506 that gives P ≈ 0.12, I ≈ 1440. The values can still be changed by hand afterwards.

Raising **I** speeds the loop up roughly in proportion; that's the main knob. **P** adds a direct response, but too much for the motor's inductance and the FOC loop rate makes it ring. A starting point for a 5–6 Ω motor is P = 3 and I = 1500–3000 (about 3–6 ms). Check the FOC loop rate with `cur`: keep the loop's response well below it (I / (R + P) under about a tenth of the loop rate in rad/s). Settings saved by firmware 1.0–1.3 are kept when updating; the current loop then starts at the defaults.

### Motor voltage (firmware 1.5)

The drivers use **Space Vector PWM**. The PWM scaling follows the **live supply voltage** (filtered over about 0.5 s), not just the reading at boot.

**Phase voltage range.** The phases swing between 0 and `MOTOR_MAX_DUTY` × the supply, capped at `MOTOR_VOLTAGE_LIMIT`. The 0.92 duty limit leaves the DRV8316's low-side current-sense amplifiers 4 µs of low-side on-time per 20 kHz period.

**Motor voltage.** The most the motor gets on the q axis without distortion is the range / √3. That's also the current loop's output limit.

| Supply | q-axis voltage | GM3506 (Ke ≈ 0.042 V/(rad/s), measured with `motor id`): no-current speed | full 1.5 A up to (R = 2.87 Ω) |
|---|---|---|---|
| 12.6 V (3S full) | 6.7 V | ~160 rad/s | ~57 rad/s |
| 11.1 V (3S nominal) | 5.9 V | ~140 rad/s | ~38 rad/s |
| 9.6 V (EBS-SBR cutoff) | 5.1 V | ~121 rad/s | ~19 rad/s |
| Firmware 1.4 (Sine PWM, fixed 10 V) | 5.0 V | ~119 rad/s | ~17 rad/s |

(Before firmware 1.11 this table used Ke ≈ 0.036, an estimate, and gave speeds ~15 % higher. A free GM3506 wheel tops out at 134 rad/s at 11.4 V, which matches 0.042.)

**Why it changed.** Sine PWM centres the phases on half the range and can only reach range / 2. Firmware 1.4 also scaled the PWM by the supply measured at boot, so as the battery ran down the real voltages fell below the commanded ones. The serial console's `status` shows the supply in use and the motor voltage.

### Anti-cogging (firmware 1.7)

A gimbal motor's magnets pull towards the stator teeth, so even with no current the rotor has preferred positions: on a 24-slot, 22-pole motor such as the GM3506, 264 of them per turn (every 1.36°). That **cogging** torque acts like a bumpy spring. A balancing robot holding still sits right in it, and its controller sees the bumps as disturbances: a small stick-slip sway. Motors differ, and new ones tend to cog more.

Anti-cogging measures the cogging once and then cancels it: each FOC loop adds the current that counters the cogging at the rotor's angle.

**Calibration** (`cog cal`, or `CMD_COGGING` calibrate). With FOC running and the wheel free to turn (robot on its back or on a stand), the board turns the rotor slowly with its own stiff position loop, one turn forwards and one back (~55 s), and records the average current that loop needs in each of 1920 angle bins (0.19° each). Friction pushes against the motion in each direction, so the mean of the two passes is the cogging and half their difference the friction.

Only the repeatable part goes into the table: the harmonics 1–64 per turn, plus 264 and 528 (the slot/pole cogging of a 24-slot, 22-pole motor). On the first GM3506s measured (robot e4a7d0), each bin's value also carried ~20 mA of noise that differed between passes, while the cogging itself was almost all at 2, 22–26 and 42–48 per turn, and hardly anything at 264; the bump you feel turning the wheel by hand is the 24-per-turn one, every 15°. Without the filter the compensation played that noise back as fake cogging. The calculation takes ~25 ms at the end, with the rotor standing still.

The result is reported as:

- **peak-to-peak**: the size of the cogging, in mA;
- **friction**: what it took to keep turning, in mA;
- **agreement**: how alike the forward and backward curves are over the kept harmonics (above ~85 % is good; low means the rotor slipped, or friction that changes with the angle);
- **noise left out**: rms of what the filter removed (shown after a calibration, until reboot);
- **largest position error**: how far the rotor lagged its set point. Above ~5 mrad the cogging is strong compared with the position loop, and part of it gets smoothed away; run `cog refine` afterwards (it measures again with the table applied and adds what is left), or calibrate with a larger kp.

During a calibration the current loop's I is raised to at least 3000 V/(A·s) and the velocity filter shortened to 1 ms; both go back afterwards. A current command over 50 mA from the host aborts it. The new table is pending until `save` (which reboots), and `revert` brings the stored one back.

**Compensation** (`cog on`, `PARAM_COG_COMP`; off by default, a tuning setting like the current loop). The table is read ahead of the rotor by the time the current loop takes to follow, (`MOTOR_PHASE_RESISTANCE` + P) / I (1.9 ms with P 3, I 3000; 3.9 ms with I 1500), and fades out between 6 and 15 rad/s: by then the 48-per-turn part comes round more than 100 times a second, faster than the current loop can follow, and the wheel's inertia smooths it out anyway. The measured current reported in the velocity telemetry includes the compensation, so turn it off for spin tests.

**Slots only** (`cog slots`, `PARAM_COG_COMP` 2) leaves harmonics 1–3 per turn out of the compensation. On e4a7d0, full compensation halved the 0.3–1 Hz sway while standing (tilt 0.17° → 0.09° rms in that band), but the robot started to wander slowly (position 0.02 → 0.15 rad rms below 0.3 Hz). The likely cause is the large 2-per-turn part (~25 mA): it probably depends on the load on the bearings, which differs between lying down (where it's measured) and standing. The bumps that cause the sway are the 20–48-per-turn ones.

**Storage.** The table (1920 bytes and a 28-byte header with its own CRC) is kept in the settings flash page, after the settings. It belongs to the motor and magnet it was measured with: recalibrate after changing either (or after the stored FOC alignment changes direction, which the board detects: the table is then not applied).

**How the numbers were chosen.** The defaults (kp 20 A/rad, kd 0.08 A/(rad/s), 0.25 rad/s) come from a simulation of a GM3506 wheel (inertia 1.4×10⁻⁵ kg·m², Kt 0.054 N·m/A, 1.5 mN·m friction) with a 2 ms current loop and the AS5048A's 14-bit resolution; the firmware's calibration code was run against the same model. With cogging of 3 mN·m amplitude at 264 per turn the compensation cut the cogging current from 42 to 3.8 mA rms (2.6 after a refine) and the speed ripple of a PI speed loop at 1 rad/s from 66 % to 10 %; with the shape measured on e4a7d0, from 36 to 0.3 mA rms and from 110 % to 2 %. (The model doesn't have the real measurement noise; the filter is what deals with that.) Much stiffer position loops oscillate; much softer ones let the rotor snap from step to step instead of following.

### Battery (firmware 1.8)

Tell the board which battery feeds it, and it reports when the battery runs low:

```text
set cells 3        # cells in series, 2-5 (off = not set)
set battery lipo   # lipo, lihv or liion
battery            # check: the state and the thresholds as pack voltages
save
```

A board powered from a **DC supply** (a bench supply, or another application's DC rail) has no battery to check: `set battery dc` (and `save`) says so, and the battery checks, flags and the low-battery start refusal stay off. `set battery off` goes back to not set, the default, which also checks nothing. The checks only run with a battery type **and** a cell count set.

The board compares the supply voltage with the battery's per-cell thresholds times the cell count:

| Type | Absolute minimum | Safe cutoff | Storage | Full charge |
|---|---|---|---|---|
| `lipo` (default) | 3.0 V | 3.3 V | 3.8 V | 4.2 V |
| `lihv` | 3.0 V | 3.3 V | 3.85 V | 4.35 V |
| `liion` | 2.5 V | 3.0 V | 3.7 V | 4.2 V |

| State | When | What happens |
|---|---|---|
| not set | The default (`set battery off`), or no cell count | No checks |
| DC supply | `set battery dc` | No checks |
| no battery | Below 1.5 V per cell, e.g. the board runs from USB | No flags; FOC may start |
| OK | Between the cutoff and full charge | — |
| LOW | Below the safe cutoff | `BATTERY_LOW` flag in the heartbeat. **FOC won't start** (`ERR_BATTERY_LOW`) |
| CRITICAL | Below the absolute minimum | `BATTERY_LOW` and `BATTERY_CRITICAL` flags. FOC won't start |
| MISMATCH | More than 3 % above full charge | `BATTERY_MISMATCH` flag: the cell count or type is probably set wrong (e.g. a 4S pack on a board set to 3S) |

- **Report only.** The board **never stops a running motor** for the battery: cutting a balancing robot's motors makes it fall over. The host (the robot's controller) sees the flags and decides how to stop safely.
- **Messages.** Each state change is also printed on USB serial, for example `Battery: 3S LiPo, 9.84 V (3.28 V/cell), LOW (below the safe cutoff; FOC won't start)`.
- **Filtering.** The voltage is filtered over 2 s (`BATTERY_FILTER_S`), so the short sag when the motors accelerate doesn't count. A flag only clears once the voltage is 0.05 V per cell back past its threshold (`BATTERY_HYSTERESIS_V_PER_CELL`), so a voltage sitting on a threshold doesn't make it flicker.
- **Voltage under load.** The voltage sags under load and recovers at rest, so a pack near its cutoff can read LOW while driving and OK again when stopped. The thresholds are meant for the resting voltage.
- **Updating.** A board updated from 1.7 keeps its settings, with the battery not set. From 1.8–1.10, a board with a cell count set keeps its battery; one without becomes "not set" (before 1.11 the type said LiPo even then).

**Bench test.** With a lab supply instead of the battery, set the board to `cells 3` and `battery lipo`. Turn the supply down slowly while watching `battery` or the heartbeat flags:
- LOW below 9.9 V, CRITICAL below 9.0 V;
- back to LOW above 9.15 V and to OK above 10.05 V (the hysteresis);
- MISMATCH above 12.98 V.

Each change takes a couple of seconds to show, because of the 2 s filter. `start` while LOW is refused.

### Motor (firmware 1.11)

Each board keeps its motor's values in its settings: pole pairs, phase resistance R, phase inductance L, Kv and the current limit. A new board has an iFlight GM3506's (11 pole pairs, 2.8 Ω, L and Kv not measured, 2 A). For another motor, let the board measure it:

```text
reboot             # only if FOC has been started since boot
motor id           # ~20 s; the motor must be free to turn (it spins up to 25 rad/s)
save               # keeps the results (revert discards them)
start              # then `cal store` + `save` if the alignment was cleared
```

Or over CAN: **Identify motor…** in CAN Bench's Settings window, or [`CMD_MOTOR_ID`](can-protocol.md#motor-identification-cmd_motor_id-protocol-10).

| Step | How | Takes |
|---|---|---|
| 1. Resistance | A d-axis voltage at a fixed angle (the rotor lines up with it) is raised until 1 A flows (at most half the current limit, `MOTOR_ID_CURRENT`) or the voltage limit is reached, held, then halved and held. R = ΔV / ΔI between the two, so the driver's dead time and voltage drops cancel out | ~3 s |
| 2. Inductance | A 2 kHz sine on top of the lower voltage. Its current gives the impedance \|Z\| = √(R² + (ωL)²) | 0.5 s (a short beep) |
| 3. Pole pairs | The voltage's angle is turned 3 electrical turns forwards and back, and the rotor follows: pole pairs = 3 / the encoder's turns. This also finds the sensor direction and zero electric angle, the alignment `start` would find | ~8 s |
| 4. Kv | With that alignment, a q-axis voltage spins the rotor up to 10 rad/s, then 25 rad/s. The back-EMF is the voltage not taken up by R and L; its rise with speed is the flux linkage | ~6 s |

**Results.** They go into the pending settings, and the current loop is set from R and L (see [Current loop](#current-loop)). `motor` shows them again:

```text
Motor ID: done
  R 2.875 ohm per phase (1.58 V 0.443 A, 3.16 V 0.993 A)
  L 0.239 mH per phase (|Z| 4.16 ohm at 2 kHz)
  Pole pairs 11 (11.08), sensor direction 1, zero electric angle 2.4532
  Kv 131.3 rpm/V, flux linkage 3.817 mWb, torque constant 0.0630 N m/A
  Current limit 2.00 A (`set ilimit`); this supply drives at most 2.11 A through it at standstill
  Current loop from R and L: P 0.120, I 1437.4
```

- **Alignment and anti-cogging.** If the pole pairs changed, or the measured alignment differs from the stored one by more than 0.2 electrical rad (another motor, or the magnet moved), the stored alignment and the anti-cogging table are cleared (pending until `save`). The next `start` aligns again; keep it with `cal store`, and recalibrate anti-cogging. The same happens when `set pp` changes the pole pairs.
- **Current limit.** It is your choice: `motor id` doesn't change it. It reports the most current the supply can drive through the motor at standstill (the q-axis voltage / R); above that the limit makes no difference. The limit can be set up to 90 % of the board's current sense range (2.47 A on the BLDC-Driver v0.2, 8 A on the MiniFOC Mk2).
- **What uses the values.** Pole pairs: FOC, from the next `start`. R: the alignment voltage (at most R × 1.2 A, so a low-resistance motor isn't overloaded) and the anti-cogging lead. R and L: `cur auto`. Kv is reported for reference.
- **Conventions.** R and L are **per phase** (half the line-to-line value a meter shows). Kv is SimpleFOC's (rpm per volt, `KV_rating`): Kv = 60 / (2π √3 λ × pole pairs), with λ the flux linkage. The torque constant is 1.5 × pole pairs × λ, in N·m per amp of q-axis current.
- **Failures** are reported with a reason: no current (motor not connected?), inconsistent readings (current sense?), the encoder saw no movement (rotor blocked?), the rotor didn't follow the field evenly (load on the wheel?), test speed not reached, or over 1.5 × the current limit.
- **Updating from 1.10.** A board updated from an older firmware keeps its settings, with the motor at the GM3506 defaults: it behaves as before.
- Known motors and their measured values: [docs/motors.md](motors.md).

### Sound (firmware 1.13)

A board can play notes through its motor while FOC runs. The note is an audio-frequency voltage added after the current loop's PI (SimpleFOC's `feed_forward_voltage`). The current loop is tuned to about 80 Hz and hardly reacts at audio frequencies.

- **d axis (default for `tone`):** no torque. Only the windings vibrate, so it's quiet.
- **q axis (`CMD_SOUND` wave `| 0x10`, `tone … q`):** a small torque at the note's frequency. It shakes the whole wheel, which makes it louder. It averages out, so the wheel doesn't turn. On a balancing robot it adds a little vibration that the IMU may see.
- **Volume:** 100 % is 4 V (`SOUND_MAX_VOLTS` in `src/sound.h`), and never more than the current limit × phase resistance. On the SBR Mk2 (GM3506, 11.4 V), the q axis at 30 % was loud enough and full volume shook too much. Long loud tunes warm the motor.
- **Timing:** one note at a time, replacing the one before. Each note ends by itself, with 2 ms attack and 6 ms release ramps, so notes don't click. The host does the timing (one CAN frame per note), so the boards of a robot play together.
- **Not played:** without FOC running, or during an anti-cogging calibration. A note is also silenced when FOC stops.
- **Lights:** with `SOUND_LIGHTS` (wave `| 0x20`, `tone … lights`) the RGB LEDs show the notes, see [RGB LEDs and music](#rgb-leds-and-music-firmware-113).
- **Cost:** silent, one flag test per FOC loop (no measurable change). Playing, about 1 µs per loop: on a MiniFOC Mk2, 15.15 kHz silent and 14.93 kHz while a note plays.
- **Build switch:** `-D SOUND=0` leaves it out, saving about 1.4 KB of flash. `CMD_SOUND` is then NACKed, `CAP_SOUND` is clear, and `tone` says it isn't built.

To play tunes or MIDI files over CAN, see [`tools/sound`](../Firmware/tools/sound/README.md): `music_gui.py` (a window with play, pause and seek) and `play_notes.py` (command line).

## Runtime behaviour

1. **Boot.** The firmware waits up to 0.5 s for a serial terminal, loads settings, starts CAN (if the board is configured), measures VIN and configures the DRV8316. The motor is **not** energised yet.
2. **Idle.** The board waits for `CMD_START_FOC` over CAN (or `start` on the console) and sends a status heartbeat every 100 ms, which includes the live supply voltage.
3. **Start.** The board writes the DRV8316 registers again, in case the board booted on USB power before the motor supply was connected. It then runs `motor.init()`, current-sense initialisation and `initFOC()`. With a stored alignment this takes about 0.3 s on the v0.2 and about 3 s on the MiniFOC Mk2: the sensor alignment is skipped, and on the DRV8316 board so is SimpleFOC's current-sense check (`driverAlign()`, which pulses phases A and B for ~2.2 s and twitches the wheel). The phase-to-ADC wiring is fixed on the PCB, so instead the zero-current offsets are checked against `CURRENT_SENSE_OFFSET_MIN_V`/`_MAX_V`. Without a stored alignment both checks run, which takes a few seconds and turns the wheel. The serial console prints how long each part of the start took. CAN frames received during the start are discarded. The result is reported as a `CMD_START_FOC` reply, and a `CMD_ERROR` frame is sent on failure. A failed start can be retried. With a battery set, the start is refused while the battery is LOW (see [Battery](#battery-firmware-18)).
4. **Running.** The board runs FOC current (torque) control. Target current comes from the board's current frame and is clamped to ±`MOTOR_CURRENT_LIMIT`. Shaft velocity is sent every 10 ms. The FOC loop runs as fast as `loop()` goes round: about 17 kHz on the BLDC-Driver v0.2 and 15–16 kHz on the MiniFOC Mk2 (firmware 1.9+; `config` or `cur` shows it, CAN `PARAM_FOC_LOOP_HZ` reads it). Nothing in `loop()` may block: see [`CLAUDE.md`](../CLAUDE.md).

**CAN format (firmware 1.9).** The board talks classic CAN, or CAN FD with a 5 Mbit/s data phase, whichever the host uses: every frame it sends goes out in the format of the host's last frame to it, and after 1 s without one it goes back to classic. See [CAN FD](can-protocol.md#can-fd-protocol-9).

### Safety features

| Feature | Behaviour |
|---|---|
| Command timeout | If no current command arrives for 100 ms while running, the target drops to 0 A (the motor freewheels) until commands resume |
| Watchdog | Independent watchdog (250 ms), started once FOC is running |
| DRV8316 fault polling | Status is read every 500 ms. A new fault is printed, reported over CAN (`ERR_DRIVER_FAULT`) and cleared |
| CAN bus-off recovery | The firmware detects bus-off and rejoins the bus automatically |
| Input validation | NaN or Inf current commands are ignored (NaN = "no command for this node"), and short current frames are rejected |
| Battery | With a battery set: heartbeat flags when it's low, critical or doesn't match the setting; no FOC start on a low battery. A running motor is not stopped (see [Battery](#battery-firmware-18)) |

### Status LED

On boards with [RGB LEDs](#rgb-leds-firmware-110) this LED stays off.

| Pattern | Meaning |
|---|---|
| Fast blink (5 Hz) | Unconfigured: set a node ID and save |
| Short blip every second | Idle, waiting for `CMD_START_FOC` |
| Solid on | FOC running |
| Double blink every second | FOC start failed (send `CMD_START_FOC` to retry) |

### RGB LEDs (firmware 1.10)

Boards with RGB LEDs (the MiniFOC Mk2's two WS2812B-2020s, `RGB_LED` in the board header) show the state on all of them, and the plain status LED stays off. The first row that applies wins:

| Colour | Meaning |
|---|---|
| Red | The DRV8316 reports a fault |
| Red, fast blink | Battery CRITICAL |
| Amber, slow blink | Battery LOW: FOC won't start |
| Magenta, slow blink | Battery MISMATCH: above full charge, check the cell count and type |
| Magenta, breathing | Anti-cogging calibration running |
| The note's colour | Music with `SOUND_LIGHTS`, see below |
| Green | FOC running, current commands arriving |
| Amber | FOC running, but no current command for `COMMAND_TIMEOUT_MS` (0 A applied) |
| Green, breathing | Idle, waiting for `CMD_START_FOC` |
| Red, double blink | FOC start failed (send `CMD_START_FOC` to retry) |
| Blue, fast blink | Unconfigured: set a node ID and save |

The bits go out by DMA into a timer's compare register (TIM2 channel 4 on PA3; DMA1 channel 6), so sending takes no CPU time and no interrupts. The colours are worked out every `RGB_LED_UPDATE_MS` (20 ms); the frame is sent again and again, back to back (every ~0.4 ms), even when nothing changed, because the 3.3 V data line into the 5 V LEDs is below their input threshold (0.7 x VDD = 3.5 V) and now and then a frame is read wrongly: resent, a bad frame lasts 0.4 ms instead of showing as a flash. (A board revision should drive the data line at 5 V, e.g. a 74AHCT1G125 buffer, or power the first LED through a diode.) On a MiniFOC Mk2 running FOC, the loop rate is the same with the LEDs as without them (15,625 Hz with firmware 1.10; 15.4–16.1 kHz without the LEDs). `RGB_LED_BRIGHTNESS` scales every colour. `led test` checks the LEDs by eye.

#### RGB LEDs and music (firmware 1.13)

Notes sent with `SOUND_LIGHTS` (`CMD_SOUND` wave `| 0x20`, `tone … lights`; the [music player](../Firmware/tools/sound/README.md) sets it) light the LEDs with the music. The colour comes from the note on the same frame, so the light can't drift from the sound:

- **Colour:** the note's pitch class round the colour wheel, 30° per semitone: C red, D yellow, E green, F♯ cyan, G♯ blue, A♯ magenta. Octaves share a colour.
- **Brightness:** full as the note starts, dimming to about a third over `RGB_LED_MUSIC_DECAY_MS` (400 ms), then fading to dark over `RGB_LED_MUSIC_FADE_MS` (150 ms) when it ends. Dark in rests. A new note updates the LEDs at once rather than at the next 20 ms step.
- **Back to the status** `RGB_LED_MUSIC_HOLD_MS` (1 s) after the last note ends, or at once on `SOUND_STOP`, or when FOC stops. A note without the flag also gives the LEDs back to the status.
- **Warnings first:** a driver fault, battery problems and an anti-cogging calibration still show over the music.
- **Lights only:** a note at volume 0 lights the LEDs without any sound, and doesn't need FOC running.
- **Cost:** none in the FOC loop. The colour is worked out in `loop()` with the rest of the LED state, and a silent note skips the sound path. On a MiniFOC Mk2 running FOC with a light note every 150 ms: 15,152 Hz (66 µs), the same as without. About 150 B of flash.

## Configuration (`Firmware/include/motor_config.h`)

| Define | Default | Description |
|---|---|---|
| `MOTOR_POLE_PAIRS` / `MOTOR_PHASE_RESISTANCE` | 11 / 2.8 Ω | The motor values a board starts with (GM3506). Each board keeps its own in its settings: `motor id` or `set pp/r/l/kv`, see [Motor](#motor-firmware-111) |
| `MOTOR_PHASE_INDUCTANCE` / `MOTOR_KV` | 0 / 0 | Not measured by default |
| `MOTOR_CURRENT_LIMIT` | 2.0 A | Default current limit (`set ilimit`); the most it can be set to is `MOTOR_CURRENT_LIMIT_MAX` (8 A) and 90 % of the board's current sense range |
| `MOTOR_ID_CURRENT` / `MOTOR_ID_SPEED_LOW` / `_HIGH` | 1 A / 10 / 25 rad/s | Motor identification: its largest current (at most half the limit) and the Kv test speeds |
| `CURRENT_LOOP_AUTO_TAU` | 2 ms | Current loop time constant `motor id` and `cur auto` set: P = L / τ, I = R / τ |
| `MOTOR_VOLTAGE_LIMIT` | 12.0 V | Cap on the phase voltage range (driver.voltage_limit). With a 3S pack the duty limit below applies instead |
| `MOTOR_MAX_DUTY` | 0.92 | Largest PWM duty: the phase voltage range is this × the supply, followed live. Leaves low-side on-time for the DRV8316's current sense |
| `SUPPLY_TRACK_INTERVAL_MS` / `SUPPLY_TRACK_FILTER_S` | 20 ms / 0.5 s | How the supply voltage is followed while FOC runs |
| `MOTOR_VOLTAGE_SENSOR_ALIGN` / `MOTOR_ALIGN_CURRENT` | 3.0 V / 1.2 A | Voltage used during sensor alignment: at most this, and at most R × the current |
| `MOTOR_VOLTAGE_POWER_SUPPLY` | 12.0 V | Fallback when the VIN measurement is out of range |
| `SUPPLY_VOLTAGE_MIN` / `_MAX` | 6 / 30 V | Sanity window for the measured VIN |
| `BATTERY_FILTER_S` / `BATTERY_SAMPLE_INTERVAL_MS` | 2 s / 50 ms | Filter on the supply voltage for the battery checks |
| `BATTERY_HYSTERESIS_V_PER_CELL` | 0.05 V | How far past a threshold the voltage must come back before a battery flag clears |
| `BATTERY_MISMATCH_MARGIN` | 3 % | Above full charge by more than this = `BATTERY_MISMATCH` |
| `BATTERY_ABSENT_V_PER_CELL` | 1.5 V | Below this per cell = no battery connected |
| `RGB_LED_BRIGHTNESS` / `RGB_LED_UPDATE_MS` | 40 (of 255) / 20 ms | RGB LED brightness, and how often their colours are worked out (boards with RGB LEDs) |
| `SHAFT_VELOCITY_TELEMETRY_INTERVAL_US` | 10 000 | Velocity telemetry period |
| `COMMAND_TIMEOUT_MS` | 100 | Current command timeout |
| `CAN_STATUS_INTERVAL_MS` | 100 | Heartbeat period |
| `DRV_STATUS_POLL_INTERVAL_MS` | 500 | DRV8316 fault poll period |
| `WATCHDOG_TIMEOUT_US` | 250 000 | Watchdog timeout |
| `BOOT_SERIAL_WAIT_MS` | 500 | How long to wait for a serial terminal at boot |
| `DRV8316_BUCK_SETTLE_MS` | 10 | Wait after changing the DRV8316 buck voltage (only when it changes) |
| `MOTOR_INIT_SETTLE_MS` | 10 | Replaces SimpleFOC's 2 × 500 ms waits in `BLDCMotor::init()` |
| `CURRENT_SENSE_OFFSET_ROUNDS` | 250 | Current-sense offset readings at FOC start, 1 ms apart (SimpleFOC's default is 2000) |

The CAN IDs and bit rates are in [`Firmware/include/can_protocol.h`](../Firmware/include/can_protocol.h). From firmware 1.9 the board also talks CAN FD (5 Mbit/s data phase), answering in whatever format the host uses, see [CAN FD](can-protocol.md#can-fd-protocol-9). Hardware constants (pins, current-sense gain, `VSENS_CALIBRATION` and so on) are in the board headers, see [Boards](#boards).

## Boards

Each board is a folder in [`Firmware/boards/`](../Firmware/boards):

```
Firmware/boards/
  bldc_driver_v02/
    board_config.h      pins, parts and hardware constants
    board.ini    build environments bldc_driver_v02 and bldc_driver_v02_test
  minifoc_mk2/
    board_config.h
    board.ini
```

`platformio.ini` pulls in every `boards/*/board.ini`, and each board's environments add `-I boards/<name>`, so the code finds that board's header as `"board_config.h"`. Nothing outside the folder lists the boards: the CI workflow also builds whatever folders it finds.

| | [BLDC-Driver v0.2](boards/bldc_driver_v02.md) | [MiniFOC Mk2](boards/minifoc_mk2.md) |
|---|---|---|
| Folder | `bldc_driver_v02` | `minifoc_mk2` |
| Model / hardware rev | BLDC-Driver v0.2 / 2 | MiniFOC Mk2 / 2 |
| Encoder | AS5048A, 5 MHz SPI | AS5047P, 8 MHz SPI |
| Phase current sense | DRV8316 low-side CSAs, 600 mV/A | Inline 3 mΩ shunts + INA241A3 (50 V/V) |
| Supply sensing | V_SENS divider on ADC1 | INA226 on I2C1 (voltage and input current) |
| 5 V supply | DRV8316 buck | Separate AP63205 (DRV8316 buck off) |
| DFU button | USER (PB12) | None (BOOT is CAN RX) |
| Capabilities (`CMD_GET_BOARD_INFO`) | `CAP_MEASURES_SUPPLY_VOLTAGE` | `CAP_MEASURES_SUPPLY_VOLTAGE`, `CAP_MEASURES_INPUT_CURRENT` |

### Parts

Each kind of part has an interface in [`src/hw/`](../Firmware/src/hw) and one file per part in [`src/parts/`](../Firmware/src/parts):

| Interface | Parts | Selected by |
|---|---|---|
| `hw/encoder.h` | `encoder_as5048a.cpp`, `encoder_as5047p.cpp` | `ENCODER_AS5048A`, `ENCODER_AS5047P` |
| `hw/current_sense.h` | `current_drv8316_lowside.cpp`, `current_inline.cpp` | `CURRENT_SENSE_DRV8316_LOWSIDE`, `CURRENT_SENSE_INLINE` |
| `hw/supply.h` | `supply_vsens.cpp`, `supply_ina226.cpp` | `SUPPLY_SENSE_ADC_DIVIDER`, `SUPPLY_SENSE_INA226` |
| `hw/rgb_led.h` | `rgb_ws2812.cpp` (WS2812B on a TIM2_CH4 pin, sent by DMA; does nothing without `RGB_LED`) | `RGB_LED` (optional) |

Every part file is compiled for every board, but its contents are inside `#if defined(<its macro>)`, so only the parts the board header selects end up in the build. Choosing no part of a kind gives an "undefined reference" link error, and choosing two gives a "multiple definition" error.

The rest of the firmware only uses the interfaces, so it never checks which board or part it has. The DRV8316 setup (`hw/drv8316_setup.cpp`) is shared too: it turns the DRV8316 buck on if the board defines `DRV8316_BUCK_VOLTAGE` and off otherwise, and asks the current-sense part for any settings it needs (the CSA gain for the DRV8316's own amplifiers).

### What a board header defines

- `BOARD_MODEL` (up to 30 characters) and `BOARD_HW_REV`. The host reads these with `CMD_GET_BOARD_INFO`.
- The pin map: `LED_BUILTIN`, SPI1, `DRV_CS`, `ENC_CS`, `CAN_EN`, `CAN_RX_BOOT0`, the six PWM pins and `SO_A/B/C`.
- One part of each kind, plus that part's constants:
  - an encoder with `ENCODER_SPI_HZ`;
  - a current sense, either `CURRENT_SENSE_MV_PER_A` and `DRV8316_CSA_GAIN`, or `CURRENT_SENSE_SHUNT_OHMS` and `CURRENT_SENSE_GAIN`, plus `CURRENT_SENSE_OFFSET_HINT` for `motor_test`;
  - a supply sensor with its pins and constants (`V_SENS`, `VSENS_*`, or `I2C1_*`, `INA226_*`).
- Optional: `DRV8316_BUCK_VOLTAGE`, `HAS_DFU_BUTTON` with `DFU_BUTTON`, and `RGB_LED` (a TIM2_CH4 pin) with `RGB_LED_COUNT` for WS2812B RGB LEDs.

Build flags that the STM32 core reads, rather than our code, go in `board.ini`: `USB_PRODUCT`, and on BLDC-Driver `ADC_SAMPLINGTIME`.

Each `board.ini` also sets the MCU and what depends on it:

- `board = genericSTM32G431CB`: the PlatformIO board, i.e. the MCU.
- `board_build.flash_offset = 0x1000`: the firmware starts after the 4 KB CAN bootloader (`APP_OFFSET` in `include/firmware_layout.h`).
- `board_upload.maximum_size`: where the firmware must end, the MCU's flash size minus the 2 KB settings page (129024 on the G431CB). The linker gets the space between the offset and that (124,928 bytes), so an oversized build fails at build time (see [Flash layout](#flash-layout)).
- `custom_no_i2c = yes` on boards without I2C parts; `custom_no_lowside = yes` on boards with inline current sense.

`platform` (the pinned STM32 core and toolchain) stays shared in `platformio.ini`, so every board builds with the same versions. Another MCU also needs its clock set-up (`src/clock_config.cpp`), the FDCAN driver (`lib/ACANFD_STM32_G431/`) and the HAL module flags checking.

### Variants

A variant that differs in a few values, such as other shunts, another encoder or one moved pin, is a new folder whose `board_config.h` includes the base board and overrides what changes:

```cpp
// boards/minifoc_mk2_2mohm/board_config.h
#pragma once
#include "../minifoc_mk2/board_config.h"

#undef  BOARD_MODEL
#define BOARD_MODEL "MiniFOC Mk2 2mOhm"
#undef  CURRENT_SENSE_SHUNT_OHMS
#define CURRENT_SENSE_SHUNT_OHMS 0.002f
```

Its `board.ini` is a copy of the base board's, with the folder name changed. Give a variant its own `BOARD_MODEL`, so a host can tell it from its base.

### Adding a board

1. Copy the folder of the closest board in `boards/`, or make it a variant as above.
2. Edit `board_config.h`: `BOARD_MODEL`, `BOARD_HW_REV`, pins, parts and constants.
3. Edit `board.ini`: rename both environments and the `-I boards/...` path, and set `USB_PRODUCT`. For another MCU, also `board` and `board_upload.maximum_size`.
4. If the board has a part the firmware doesn't know yet, add a file in `src/parts/` that implements the interface in `src/hw/`, guarded by a new macro (copy a similar part). If the part gives the host something new, such as an IMU, give it a capability bit in `can_protocol.h` and add it to `boardCapabilities()` in `hw/board_info.cpp`.
5. Build the new environments, then bring the board up with its `_test` environment and the [test routines](test-routines.md).
6. Outside the firmware, use the same folder name for the board's KiCad project (`Hardware/<name>/`), its pictures (`Images/<name>/`) and its page (`docs/boards/<name>.md`, copy an existing one). Add it to the boards table in the README.

The host tools need no changes: they show the model name and use the capability bits that the board reports.

## Source layout

| File | Responsibility |
|---|---|
| `src/main.cpp` | `setup()` / `loop()`, status LED |
| `src/motor_control.*` | SimpleFOC motor, driver, current sense and encoder; FOC start, command timeout, telemetry, fault polling |
| `src/can_bus.*` | FDCAN setup and filters, frame encoding and decoding, classic / FD (the host's format), heartbeat, bus-off recovery |
| `src/board_settings.*` | Per-board settings in flash (EEPROM emulation, CRC-32 and version checked) |
| `src/cogging.*` | Anti-cogging: calibration, the table (stored after the settings) and the compensation |
| `src/battery.*` | Battery thresholds per type, the battery state and flags (the threshold logic is checked by `static_assert`s at build time) |
| `src/rgb_status.*` | What the RGB LEDs show, and `led test` |
| `src/sound.*` | Notes played through the motor (`CMD_SOUND`, `tone`) |
| `src/serial_console.*` | Non-blocking USB serial command console |
| `src/hw/` | Part interfaces (`encoder.h`, `current_sense.h`, `supply.h`, `rgb_led.h`), the shared DRV8316 setup, `board_info` (capabilities, model) and the supply code every sensor shares |
| `src/parts/` | One file per part, compiled in when the board header selects it |
| `src/dfu.*` | Reboot into the ROM DFU bootloader (also with the watchdog running), DFU button; into the CAN bootloader (`CMD_FW_UPDATE`), its version |
| `src/bootloader/` | The CAN bootloader (`<name>_boot` environments; bare metal, 4 KB), see [Firmware update over CAN](firmware-update.md) |
| `include/firmware_layout.h` | Flash layout and image header, shared by the firmware, the bootloader and `scripts/firmware_image.py` |
| `src/clock_config.cpp` | 160 MHz clock tree from the 16 MHz HSE |
| `src/motor_test/` | Bench-test firmware (`_test` environments only) |
| `boards/<name>/` | Each board's `board_config.h` (pins, parts), `board.ini` (build environments), `bootloader_config.h` (board ID and the pins the bootloader uses) and `bootloader.bin` (the built bootloader) |
| `lib/ACANFD_STM32_G431/` | FDCAN driver, a fork of ACANFD-STM32 trimmed to this board |

### Flash layout

| Address | Size | What |
|---|---|---|
| `0x08000000` | 4 KB | CAN bootloader (firmware 1.12) |
| `0x08001000` | up to **122 KB** (124,928 bytes) | Firmware |
| `0x0801F800` | 2 KB | Settings (bytes 0–63) and the anti-cogging table (from byte 64) |

The firmware must end before the settings page. It checks this at boot and before every save, and prints an error if the image overlaps the settings page. `board_build.flash_offset` and `board_upload.maximum_size` (in each board's `board.ini`) make an oversized build fail at build time, and so does `scripts/firmware_image.py`. Before firmware 1.12 the firmware started at `0x08000000` and had 126 KB.

What keeps the image small. Firmware 1.7.2 (bldc_driver_v02, with anti-cogging) is 99,068 bytes, down from 127,692 in 1.7.1, leaving ~29 KB below the settings page (1.8.0: 101,908 bytes; 1.9.0: 103,124 bytes; 1.10.0: 103,704 bytes; 1.11.0: 110,984 bytes, ~18 KB left; MiniFOC Mk2 1.10.0: 106,536 bytes, 1.11.0: 113,796 bytes). Firmware 1.12.0 gave 4 KB to the CAN bootloader and made up for it: bldc_driver_v02 107,088 bytes, MiniFOC Mk2 100,272 bytes, with 17.4 / 24.1 KB left; 1.12.1: bldc_driver_v02 102,952 bytes, MiniFOC Mk2 97,868 bytes, with 21.5 / 26.4 KB left:

| | Saves (approx.) |
|---|---|
| `scripts/skip_unused_lib_sources.py` leaves SimpleFOCDrivers' `comms/` folder out of the build. `lib_archive = false` links every object file of every library, and some unused ones stay in the image because they create global objects at start-up. | 2.9 KB |
| `custom_no_i2c = yes` (both boards' board.ini): the same script also leaves out the Wire library and the library sources that use it (SimpleFOC's `MagneticSensorI2C`, SimpleFOCDrivers' AS5600 and I2C settings storage). The MiniFOC's INA226 is read through I2C1's registers instead (`src/parts/supply_ina226.cpp`, firmware 1.12), without Wire and without blocking the loop. | ~4.5 KB (MiniFOC: 9.8 KB) |
| `-D PIO_FRAMEWORK_ARDUINO_SERIAL_DISABLED`: no hardware UART and no UART HAL (the console is USB). Firmware before 1.12 used `-D HWSERIAL_NONE`, which kept ~2.9 KB of UART interrupt code. | ~11 KB |
| `-Wl,--defsym` in `platformio.ini` points SimpleFOC's stepper and hybrid-stepper current sense checks (`CurrentSense::alignStepperDriver`, `alignHybridDriver`), which a BLDC driver never runs, at a stub (`src/hw/simplefoc_trim.cpp`), so their code is dropped. | 2.1 KB |
| `SystemClock_Config()` (`src/clock_config.cpp`) sets the clocks through the RCC registers instead of `HAL_RCC_OscConfig()` and `HAL_RCC_ClockConfig()` (firmware 1.12.1). Same clock tree and steps as the CubeMX code. | 1.6 KB |
| The BLDC-Driver v0.2 reads its supply voltage divider (`src/parts/supply_vsens.cpp`) through ADC1's registers instead of `analogRead()`, which brought in most of the ADC HAL (firmware 1.12.1). The ADC is reset and its clock switched off after each burst, as `analogRead()` did. | 2.6 KB |
| `custom_no_lowside = yes` (MiniFOC Mk2's board.ini; inline current sense): `scripts/skip_unused_lib_sources.py` leaves out SimpleFOC's STM32G4 low-side current sense code (firmware 1.12.1). | 0.8 KB |
| No `PIO_FRAMEWORK_ARDUINO_NANOLIB_FLOAT_PRINTF`: nothing uses `printf` with `%f` (`Serial.print(float)` has its own code). Don't add `printf("%f")` without putting it back: it would print nothing. | ~5 KB |
| `parseFloat()` (`include/parse_float.h`) instead of `strtof()` in the consoles: decimal numbers only, no hex floats, inf or nan. | ~5–8 KB |
| `strtok_r()` instead of `strtok()` in the serial console. newlib's `strtok()` asserts, `assert()` prints with `fprintf(stderr)`, and that brought in stdio and, through the core's `_write()`, the UART HAL. Avoid `printf`/`puts`/`assert` for the same reason (use `Serial.print`). | 8.1 KB |
| Optional: `-D MOTOR_ID=0` (build_flags) leaves motor identification out. `motor id` and `CMD_MOTOR_ID` then answer that it isn't built; the motor settings (`set pp/r/l/kv/ilimit`) stay. | ~5.3 KB |
| Optional: `-D ANTI_COGGING=0` (build_flags) leaves the anti-cogging calibration and compensation out. The CAN and USB cogging commands then answer that it isn't built (`CMD_COGGING` and `PARAM_COG_COMP` get `CONFIG_ERR_UNKNOWN`), and a table already stored on the board is kept. | ~7 KB flash, ~15 KB RAM |

## Bench-test firmware (`motor_test`)

`motor_test` brings up a new board or motor one subsystem at a time. It shares the board header, `motor_config.h`, `src/hw/` and `src/parts/` (DRV8316 setup, encoder, current sense, VIN measurement), the clock configuration and DFU with the real firmware.

```bash
pio run -e bldc_driver_v02_test -t upload       # or minifoc_mk2_test
```

```bash
pio device monitor
```

Type `help` in the monitor. For a full step-by-step procedure with expected readings and troubleshooting for each step, see **[Test routines](test-routines.md)**. In summary:

| Step | Command | What it checks |
|---|---|---|
| 1 | `s`, `n [N]`, `w` | Encoder only (power stage off): angle, AGC, magnitude and field flags; noise and glitches at rest; angle while turning by hand |
| 2 | `drv` | Configures the DRV8316 and prints its register and fault status |
| 3 | `vin` | Supply voltage (on BLDC-Driver, run it before `cs`); input current too on MiniFOC |
| 4 | `v <volts>`, `ol <rad/s>` | Open-loop spin at a low voltage, compared against the sensor speed |
| 5 | `rev [n]` | Open-loop revolutions: verifies pole pairs and direction |
| 6 | `cs`, `hold [volts]` | Current-sense offsets, and DC phase currents with a locked field |
| 7 | `foc`, `t <volts>` | SimpleFOC alignment, then closed-loop voltage torque |

`x` or an empty line stops the motor, and every motor-on mode stops on its own after 30 s. The test voltage is capped at 4 V.

> [!CAUTION]
> Open-loop modes push current continuously even when the rotor is stalled. Keep the voltage low, keep wheels off the ground and use a current-limited supply.

When you've finished, type `dfu` and flash the board's firmware environment again.
