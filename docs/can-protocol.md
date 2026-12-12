# CAN protocol

The definitions live in [`Firmware/include/can_protocol.h`](../Firmware/include/can_protocol.h). To try the protocol from a PC, use [CAN Bench with this project's device profile](can-tools.md).

## Protocol versions

The protocol version is reported by `CMD_GET_INFO`, separately from the firmware version:

| Protocol | Firmware | Adds |
|---|---|---|
| 1 | 1.0 | Start FOC, current commands, velocity telemetry, status heartbeat, errors. Left/right boards |
| 2 | 1.1 | Configuration over CAN (`CMD_GET_INFO` … `CMD_REBOOT`); the supply voltage in the heartbeat |
| 3 | 1.2 | Node IDs 1–15 instead of left/right (the IDs below) |
| 4 | 1.3 | `CMD_GET_BOARD_INFO` (model name, capabilities); input current in the heartbeat on boards with `CAP_MEASURES_INPUT_CURRENT` |
| 5 | 1.4 | `CMD_GET_PARAM`; current loop tuning (`PARAM_CURRENT_P/I/TF`) and the FOC loop rate (`PARAM_FOC_LOOP_HZ`) |
| 6 | 1.6 | The measured q and d currents in `CMD_SHAFT_VELOCITY` (8 bytes) |
| 7 | 1.7 | Anti-cogging: `CMD_COGGING`, `PARAM_COG_COMP`; the board's serial number (`CMD_GET_BOARD_INFO` pages 6–7) |
| 8 | 1.8 | Battery type and cell count (`PARAM_BATTERY_CELLS`, `PARAM_BATTERY_TYPE`); battery flags in the heartbeat (status flag bits 4–6); `ERR_BATTERY_LOW` |
| 9 | 1.9 | CAN FD: the board answers in the format the host uses, up to FD with bit-rate switch at 5 Mbit/s (`CAP_CAN_FD`) |
| 10 | 1.11 | The motor: identification (`CMD_MOTOR_ID`) and its parameters (`PARAM_POLE_PAIRS` … `PARAM_CURRENT_LIMIT`); battery type 3 = DC supply and 4 = not set (the new default) |
| 11 | 1.12 | Firmware update over CAN: `CMD_FW_UPDATE` and the CAN bootloader (`BL_*`, driver state 4 = `BOOTLOADER`), `CAP_CAN_UPDATE`; the bootloader version in `CMD_GET_INFO` byte 6, the board ID in `CMD_GET_BOARD_INFO` page 0 byte 7. See [Firmware update over CAN](firmware-update.md) |
| 12 | 1.13 | Notes played through the motor: `CMD_SOUND`, `CAP_SOUND` |

## Basics


- **Bus:** standard 11-bit IDs, **1 Mbit/s**, 87.5 % sample point. Classic CAN 2.0 by default; CAN FD optional, see [CAN FD](#can-fd-protocol-9).
- **Floats:** IEEE-754 single precision, **big-endian** (most significant byte first).
- **Units:** current in amps, velocity in rad/s (shaft).
- Each board has a **node ID** from 1 to 15, so up to 15 boards can share a bus. A board starts CAN only after its node ID has been saved, over the [serial console](firmware.md#first-time-setup) or (once it has one) over CAN.

## CAN FD (protocol 9)

Firmware 1.9 can use CAN FD with a classic or an FD host, on the same IDs and with the same payloads (all frames are still at most 8 bytes, except the CAN bootloader's image data frames, up to 64):

- **Arbitration phase** 1 Mbit/s, 87.5 % (as before). **Data phase** of frames with bit-rate switch (BRS): **5 Mbit/s, 75 %** sample point, with transmitter delay compensation. Both boards' transceivers (TJA1051T/3, ATA6561) are rated for 5 Mbit/s.
- **The board answers in the host's format.** It starts in classic CAN and sends every frame (replies, heartbeat, telemetry, errors) in the format of the last frame the host sent to it: its current frame or its command ID. Classic in, classic out; FD with BRS in, FD with BRS out. A board never sends FD before it has received FD, so a classic CAN 2.0 host (EBS-SBR) works unchanged.
- **Back to classic after 1 s of silence.** When no frame from the host has arrived for 1 s, the board goes back to classic, so a host that is replaced by a classic one (or restarted in classic mode) is not met with FD frames it can't receive.
- A host that wants FD sends FD with BRS from its first frame on (a command, or the current frames). With current frames at a few hundred Hz the board stays in FD; when the host is idle the heartbeat drops to classic until the next command.
- Don't mix: a classic-only CAN 2.0 node treats every FD frame on the bus as an error. All nodes on an FD bus must be FD-capable (or FD-tolerant).
- The serial console's `config` shows the format the board is sending in.

An 8-byte frame takes about 110–130 µs of bus time in classic CAN at 1 Mbit/s and about 50 µs as FD with BRS at 5 Mbit/s (the arbitration and acknowledge bits stay at 1 Mbit/s), so FD carries a bit more than twice as many frames.

## Identifiers

For node *n*:

| ID | Direction | Content |
|---|---|---|
| `0x010 + (n−1)/2` | Host → boards | Target currents: 8 bytes = two floats, one for an odd node and one for the next even node |
| `0x020 + n` | Host → board | Command frame `[CMD][payload…]` |
| `0x100 + n` | Board → host | Telemetry, status and reply frames `[CMD][payload…]` |
| `0x300 + n` | Host → board | Image data for the CAN bootloader (protocol 11, [Firmware update over CAN](firmware-update.md)) |

(`(n−1)/2` is integer division.)

| Node | Current frame (bytes) | Commands | Telemetry |
|---|---|---|---|
| 1 | `0x010` (0–3) | `0x021` | `0x101` |
| 2 | `0x010` (4–7) | `0x022` | `0x102` |
| 3 | `0x011` (0–3) | `0x023` | `0x103` |
| 4 | `0x011` (4–7) | `0x024` | `0x104` |
| … | … | … | … |
| 15 | `0x017` (0–3) | `0x02F` | `0x10F` |

The current frames have the lowest IDs, so they win arbitration over every other frame on the bus. The hardware filter on each board accepts only its own current frame and its own command ID (and, in the CAN bootloader, its command and data IDs).

**Upgrading from firmware 1.0/1.1:** those versions used left/right instead of node IDs, with the currents on `0x020` and the right board's telemetry on `0x100`. A board saved as left comes up as node 1 and right as node 2 (the saved byte is the same). Host code needs the new current frame (`0x010`) and right telemetry (`0x102`) IDs.

## Host → board

### Target current, ID `0x010 + (n−1)/2` (8 bytes)

| Bytes | Content |
|---|---|
| 0–3 | Target current for the odd node (float, A) |
| 4–7 | Target current for the even node (float, A) |

- **NaN means "no command" for that node.** Use it to drive one node of a pair without touching the other: the board ignores it, and it doesn't count as a command for the timeout.
- Frames whose length isn't exactly 8 bytes are ignored, and so are NaN and Inf values.
- Values are clamped to ±`MOTOR_CURRENT_LIMIT` (2 A by default).
- If the board's `invert` setting is on, the sign is flipped on the driver.
- Send this frame **at least every 100 ms** while running. Otherwise the command timeout applies 0 A until frames resume.

### Configuration commands (protocol version 2 and later)

These are sent on the board's command ID (`0x021` or `0x022`). The reply comes back on its telemetry ID with the same command byte. Firmware 1.0 (protocol 1) ignores them and doesn't reply, so a host can use `CMD_GET_INFO` to find out which it's talking to.

| CMD | Name | Request | Reply |
|---|---|---|---|
| `0x20` | `CMD_GET_INFO` | `[0x20]` | `[0x20][protocol][fw major][fw minor][fw patch][image KB][bootloader version, 0 = none (protocol 11)][0]` |
| `0x21` | `CMD_GET_CONFIG` | `[0x21][0 = active, 1 = pending]` | `[0x21][which][node ID, 0 = not set][config flags][zero electric angle, float]` |
| `0x22` | `CMD_SET_PARAM` | `[0x22][param][float value]` | `[0x22][param][status][float value now]` |
| `0x23` | `CMD_CALIBRATION` | `[0x23][1 = store, 2 = clear]` | `[0x23][op][status]` |
| `0x24` | `CMD_SAVE` | `[0x24]` | `[0x24][status]`, then (if OK) the board stops the motor, writes flash and reboots |
| `0x25` | `CMD_REVERT` | `[0x25]` | `[0x25][status]`: unsaved changes discarded |
| `0x26` | `CMD_REBOOT` | `[0x26]` | `[0x26][status]`, then the board resets (the motor stops) |
| `0x27` | `CMD_GET_BOARD_INFO` (protocol 4) | `[0x27][page]` | see [Board description](#board-description-cmd_get_board_info-protocol-4) |
| `0x28` | `CMD_GET_PARAM` (protocol 5) | `[0x28][param]` | `[0x28][param][status][float value]`: saved parameters read the pending value, the others the value in use |
| `0x29` | `CMD_COGGING` (protocol 7) | `[0x29][op]` | see [Anti-cogging](#anti-cogging-cmd_cogging-protocol-7) |
| `0x2A` | `CMD_MOTOR_ID` (protocol 10) | `[0x2A][op]` | see [Motor identification](#motor-identification-cmd_motor_id-protocol-10) |
| `0x2B` | `CMD_FW_UPDATE` (protocol 11) | `[0x2B][0xB0][0x07]` | `[0x2B][status]`, then (if OK) the board stops the motor and restarts in its CAN bootloader. 1 = no CAN bootloader, 2 = wrong key bytes. See [Firmware update over CAN](firmware-update.md) |
| `0x2C` | `CMD_SOUND` (protocol 12) | `[0x2C][op]…` | see [Sound](#sound-cmd_sound-protocol-12) |
| `0x50`–`0x55` | `BL_*` (protocol 11) | | Answered only by the CAN bootloader; the firmware NACKs them. See [Firmware update over CAN](firmware-update.md#protocol) |
| | any other | | `[0xFE][command][1]` (`CMD_NACK`: not understood) |

**Parameters (`CMD_SET_PARAM`, `CMD_GET_PARAM`):**

| ID | Name | Values | Kind |
|---|---|---|---|
| 1 | `PARAM_NODE_ID` | 1–15 | Saved. **The board's CAN IDs change after the reboot.** Don't give two boards the same ID: they can then no longer be told apart (fix it over USB with `set node`) |
| 2 | `PARAM_INVERT` | 0 / 1 | Saved |
| `0x10` | `PARAM_VELOCITY_INTERVAL_MS` | 1–100 (default 10) | Runtime: applies at once and goes back to the default after a reset |
| `0x20` | `PARAM_CURRENT_P` | 0–50 V/A (default 3) | Tuning (protocol 5): current loop P, both axes |
| `0x21` | `PARAM_CURRENT_I` | 0–100 000 V/(A·s) (default 300) | Tuning: current loop I, both axes |
| `0x22` | `PARAM_CURRENT_TF` | 0–0.01 s (default 0.00053) | Tuning: time constant of the filter on the measured currents |
| `0x23` | `PARAM_COG_COMP` | 0 off (default), 1 on, 2 slots only | Tuning (protocol 7): anti-cogging compensation |
| `0x24` | `PARAM_BATTERY_CELLS` | 0 = not set (default), 2–5 | Tuning (protocol 8): cells in series. See [Battery](#battery-status-flag-bits-46-protocol-8) |
| `0x25` | `PARAM_BATTERY_TYPE` | 0 LiPo, 1 LiHV, 2 Li-Ion; 3 DC supply, 4 not set (default; 3 and 4 protocol 10) | Tuning (protocol 8): the power source. Before protocol 10 the default was 0 with the cells not set |
| `0x26` | `PARAM_POLE_PAIRS` | 1–60 (default 11) | Motor (protocol 10): used from the next `CMD_START_FOC`. A change clears the stored alignment and the anti-cogging table |
| `0x27` | `PARAM_PHASE_RESISTANCE` | 0.01–100 Ω per phase (default 2.8) | Motor |
| `0x28` | `PARAM_PHASE_INDUCTANCE` | 0–0.1 H per phase (default 0 = not measured) | Motor |
| `0x29` | `PARAM_MOTOR_KV` | 0–10 000 rpm/V (default 0 = not measured) | Motor: SimpleFOC's Kv convention |
| `0x2A` | `PARAM_CURRENT_LIMIT` | 0.05 A up to 90 % of the board's current sense range, at most 8 A (default 2) | Motor: applies at once (current commands are clamped to it) |
| `0x30` | `PARAM_FOC_LOOP_HZ` | read only | FOC loop rate while running, Hz (0 = not running). `CMD_SET_PARAM` answers status 1 |

**Motor** parameters are pending like saved ones (`CMD_GET_PARAM` reads the pending value, `CMD_SAVE` keeps them, `CMD_REVERT` discards them), but don't wait for the reboot: the pole pairs are used from the next start and the current limit at once. See [Motor](firmware.md#motor-firmware-111).

**Tuning** parameters apply at once (also while the motor runs) **and** change the pending settings: `CMD_SAVE` keeps them, `CMD_REVERT` goes back to the saved values. See [Current loop](firmware.md#current-loop) and [Battery](firmware.md#battery-firmware-18).

Saved parameters and `CMD_CALIBRATION` change the **pending** settings, exactly like the serial console's `set` and `cal`. They take effect after `CMD_SAVE`. `CMD_CALIBRATION` store needs FOC to be running (it keeps this boot's alignment); clear makes the next start run the sensor alignment.

**Status byte:** 0 = OK, 1 = unknown command, parameter or operation, 2 = value out of range, 3 = no alignment to store (FOC not running), 4 = flash: the firmware image overlaps the settings page, 5 = needs FOC running (protocol 7), 6 = busy: FOC has been started since boot, or an identification is running (protocol 10).

**Config flags (`CMD_GET_CONFIG`):** bit 0 = invert, bit 1 = an alignment is stored, bit 2 = stored sensor direction is CCW, bit 3 = unsaved changes (pending differs from active, or the anti-cogging table has been calibrated or cleared since the last save).

`CMD_SAVE` and `CMD_REBOOT` stop the motor. A host must not send them while the robot is balancing.

#### Re-running the sensor alignment

1. Send `CMD_CALIBRATION` clear, then `CMD_SAVE`. The board reboots.
2. Start FOC as normal. With no stored alignment it runs the sensor alignment, so the wheel moves a little.
3. Send `CMD_CALIBRATION` store, then `CMD_SAVE`. The board reboots and from then on uses the new alignment.

### `CMD_START_FOC`, `0x10`, on the board's command ID

Payload: `[0x10]` (any extra bytes are ignored).

This frame starts the motor: initialisation plus sensor alignment. It blocks for about 0.3 s with a stored alignment on the BLDC-Driver v0.2 (the alignment and current-sense checks are skipped), about 3 s on the MiniFOC Mk2 (its inline current sense still runs SimpleFOC's 2.2 s check), and up to ~7 s without a stored alignment. The driver replies with a `CMD_START_FOC` frame. Sending the command again while FOC is already running simply replies "ok" again.

#### Anti-cogging (`CMD_COGGING`, protocol 7)

See [Anti-cogging](firmware.md#anti-cogging-firmware-17) for what it does. `[0x29][op]`:

| op | Name | Does |
|---|---|---|
| 0 | `COG_STATUS` | Nothing; reports the status below |
| 1 | `COG_CALIBRATE` | Starts a calibration: the board turns the rotor slowly one turn each way (~55 s). FOC must be running (else status 5) and the wheel free. The reply comes straight away; poll `COG_STATUS` for progress |
| 2 | `COG_REFINE` | The same with the existing table applied, adding what is left to it. Status 2 without a table for this motor |
| 3 | `COG_ABORT` | Stops a calibration |
| 4 | `COG_CLEAR` | Forgets the table |
| 5 | `COG_RESULT` | Reports the last calibration's quality (below) |
| 6 | `COG_READ` | `[0x29][6][bin hi][bin lo]`: reads four table values (below) |
| 7 | `COG_INFO` | The table's scale (below) |

Reply to ops 0–4: `[0x29][op][status][state][progress % or failure][flags][table peak-to-peak, 4 mA units][friction, 2 mA units]`.

- **State:** 0 = idle (no calibration since boot), 1 = settling, 2 = forward pass, 3 = backward pass, 4 = done, 5 = failed.
- **Byte 4:** progress 0–100 % during and after a calibration; in state 5 the reason: 1 = FOC stopped, 2 = a current command arrived, 3 = the rotor didn't follow (wheel blocked?), 4 = aborted, 5 = angles missed in a pass, 6 = no table to refine.
- **Flags:** bit 0 = a table is loaded, bit 1 = compensation switched on (`PARAM_COG_COMP`), bit 2 = table unsaved, bit 3 = table measured with the other sensor direction (not applied: recalibrate), bit 4 = compensation being applied now, bit 5 = the table's last calibration was a refine, bit 6 = compensation is in "slots only" mode.

Reply to op 5: `[0x29][5][status][coverage %][forward/backward agreement %][largest position error, 0.1 mrad units, 255 = more][noise left out of the table, 0.5 mA units; 0 = no calibration since boot][0]`.

Reply to op 6: `[0x29][6][bin hi][bin lo][4 × int8 table counts, bins bin…bin+3]`; bin hi `0xFF` = no table or a bad bin. 480 requests read the whole table.

Reply to op 7: `[0x29][7][status][A per table count, float big-endian][bins / 16]`; status 2 without a table. A bin's current is its count × the scale; bin *b* covers 360° × *b* / bins to 360° × (*b* + 1) / bins of the encoder's raw angle, and the values are in the motor's own direction (not affected by the invert setting).

A current command above 50 mA aborts a calibration, so the host must send 0 A (or nothing) while it runs. A new table, and `COG_CLEAR`, are pending until `CMD_SAVE`; `CMD_REVERT` brings back the stored table.

#### Motor identification (`CMD_MOTOR_ID`, protocol 10)

Measures the motor's resistance, inductance, pole pairs and Kv (~20 s); see [Motor](firmware.md#motor-firmware-111). `[0x2A][op]`:

| op | Name | Does |
|---|---|---|
| 0 | `MID_STATUS` | Nothing; reports the status below |
| 1 | `MID_START` | Starts an identification. The motor must be free to turn: it is driven with up to 1 A and spins up to 25 rad/s. FOC must not have been started since boot (else status 6: send `CMD_REBOOT` first). The reply comes straight away; poll `MID_STATUS` |
| 2 | `MID_ABORT` | Stops an identification |

Reply: `[0x2A][op][status][step][progress % or failure]`.

- **Step:** 0 = idle (not run since boot), 1 = resistance, 2 = inductance, 3 = pole pairs, 4 = Kv, 5 = done, 6 = failed.
- **Byte 4:** progress 0–100 %; in step 6 the reason: 1 = FOC started since boot, 2 = power stage or current sense start failed, or the battery is low, 3 = no current (motor not connected?), 4 = inconsistent readings (current sense?), 5 = the encoder saw no movement (rotor blocked?), 6 = the rotor didn't follow the field evenly (load?), 7 = test speed not reached, 8 = over 1.5 × the current limit, 9 = aborted.

When it is done, the results are in the pending settings: read them with `CMD_GET_PARAM` (`0x26`–`0x29`), and the current loop it set (`0x20`, `0x21`). `CMD_SAVE` keeps them. `CMD_GET_CONFIG` shows whether the stored alignment was cleared (another motor). `CMD_START_FOC` is refused (reply 0) while an identification runs. Current commands are ignored during it.

#### Sound (`CMD_SOUND`, protocol 12)

Plays notes through the motor while FOC runs (boards with `CAP_SOUND`), and can light the RGB LEDs with them. See [Sound](firmware.md#sound-firmware-113).

| op | Request | Does |
|---|---|---|
| 1 `SOUND_NOTE` | `[0x2C][1][frequency, 0.1 Hz units, uint16 BE][length ms, uint16 BE][volume %, 0–100][wave]` | Plays the note **now**, replacing the one playing. It ends by itself after its length. Frequency 0 is a rest (silence that ends the note playing); otherwise 20–5000 Hz |
| 0 `SOUND_STOP` | `[0x2C][0]` | Silence at once; the RGB LEDs show the status again |

- **Wave byte:** 0 = sine, 1 = square (louder, buzzy). Add `0x10` (`SOUND_Q_AXIS`) to play on the q axis. That is a small audio-frequency torque which shakes the whole wheel: louder, and it averages out, so the wheel doesn't turn. Without it, the note is on the d axis: no torque, only the windings sound.
  Add `0x20` (`SOUND_LIGHTS`) to light the RGB LEDs with the note (boards without them ignore it): the colour is the note's pitch class, and it flashes as the note starts. See [RGB LEDs and music](firmware.md#rgb-leds-and-music-firmware-113).
- **Volume:** 100 % is a 4 V amplitude, and never more than the board's current limit × phase resistance. A silent note (volume 0, or a rest) with `SOUND_LIGHTS` works without FOC: lights only.
- **Reply:** `[0x2C][op][status]`. Status 2 means a value out of range or a short frame, 5 that FOC isn't running (for a note with sound), and 6 that an anti-cogging calibration is running. A build without sound NACKs the command.

One board plays one note at a time. The host does the timing: it sends each note when it starts, so several boards play together, one voice each. The frame is 8 bytes, so it works on classic CAN. A note every 100 ms is about 0.1 % of the bus. See [`tools/sound`](../Firmware/tools/sound/README.md) for a player.

## Driver → host

All frames are sent on the board's telemetry ID.

| CMD | Name | Payload | When |
|---|---|---|---|
| `0x02` | `CMD_SHAFT_VELOCITY` | float rad/s, then (protocol 6) the measured q current as int16 mA and the measured d current as int8 in 16 mA steps (±2.03 A) | Every 10 ms while FOC runs (`PARAM_VELOCITY_INTERVAL_MS` changes this) |
| `0x03` | `CMD_DRIVER_STATUS` | `[state][flags][supply mV, 2 bytes]`, then `[input mA, 2 bytes]` on boards with `CAP_MEASURES_INPUT_CURRENT` | Every 100 ms, in every state |
| `0x10` | `CMD_START_FOC` | float `1.0` = started, `0.0` = failed | After each start request |
| `0xFF` | `CMD_ERROR` | float error code | On an error |

These frames are 5 bytes long (one command byte plus four payload bytes), with two exceptions:
- the status frame of a board with `CAP_MEASURES_INPUT_CURRENT` is 7 bytes;
- the velocity frame is 8 bytes from protocol 6.

Hosts should check the length; anything past the bytes they know about can be ignored.

**Velocity frame currents (protocol 6).** These are the measured currents the current loop works with, after its filter. They are not the commands. The velocity and the q current follow the invert setting, so they have the same sign as the current commands; the d current is as measured. With a good current loop, q follows the command until the motor runs out of voltage and d stays near 0. A noisy or offset reading shows up here first. Configuration replies (see above) are also sent on the telemetry ID.

### Driver state (status byte 1)

| Value | State | Meaning |
|---|---|---|
| 0 | `UNCONFIGURED` | Never sent: CAN is off until the board is configured |
| 1 | `IDLE` | Waiting for `CMD_START_FOC` |
| 2 | `RUNNING` | FOC running and accepting current commands |
| 3 | `FAULT` | FOC start failed. Send `CMD_START_FOC` to retry |
| 4 | `BOOTLOADER` | In the CAN bootloader (protocol 11): heartbeat `[0x03][4][0][0][0]`, sent once at every reset and every 100 ms while it waits for an update ([Firmware update over CAN](firmware-update.md)) |

### Supply voltage (status bytes 3–4)

The driver's supply (battery) voltage in millivolts, as an unsigned 16-bit big-endian integer. `0` means there is no reading yet; firmware from before this field was added always sends `0`. Both drivers on a robot normally share one battery, so the host can average the two readings.

How it's measured depends on the board's supply sensor (see the [firmware guide](firmware.md#boards)). BLDC-Driver uses the V_SENS divider, low-pass filtered with a time constant of about 200 ms; its accuracy depends on `VSENS_CALIBRATION` in the board header. MiniFOC uses an INA226, read every 100 ms.

### Input current (status bytes 5–6, `CAP_MEASURES_INPUT_CURRENT` only)

The current the board draws from its supply in milliamps, as a signed 16-bit big-endian integer. It is positive when the board is drawing current and negative when the motor regenerates into the supply. `-32768` (`0x8000`) means there is no reading. Boards without `CAP_MEASURES_INPUT_CURRENT` send a 5-byte status frame without these bytes.

### Board description (`CMD_GET_BOARD_INFO`, protocol 4)

With this command a host can show and use any board without keeping its own list of boards. Send `[0x27][page]` to the board's command ID:

| Page | Reply |
|---|---|
| 0 | `[0x27][0][capabilities, uint32 big-endian][hardware rev][board ID (protocol 11): 1 = BLDC-Driver v0.2, 2 = MiniFOC Mk2]` |
| 1–5 | `[0x27][page][6 characters of the model name]`: characters 0–5, 6–11 and so on, NUL-padded after the end |
| 6–7 | `[0x27][page][6 bytes of the serial number]` (protocol 7): the MCU's 96-bit unique ID, bytes 0–5 then 6–11 (its three 32-bit words, each big-endian). Shown as 24 hex digits, as the serial console's `config` prints it |
| other | `[0xFE][0x27][2]` (bad value; also pages 6–7 before protocol 7) |

To read the model name, request pages 1, 2, … and stop at the first page that contains a NUL. A name is at most 30 characters.

Capability bits:

| Bit | Name | Meaning |
|---|---|---|
| 0 | `CAP_MEASURES_SUPPLY_VOLTAGE` | The heartbeat supply voltage is a measurement |
| 1 | `CAP_MEASURES_INPUT_CURRENT` | The heartbeat carries the input current (bytes 5–6) |
| 2 | `CAP_CAN_FD` | The board answers CAN FD frames in kind, with bit-rate switch at 5 Mbit/s ([CAN FD](#can-fd-protocol-9)) |
| 3 | `CAP_CAN_UPDATE` | The board has the CAN bootloader: `CMD_FW_UPDATE` works ([Firmware update over CAN](firmware-update.md)) |
| 4 | `CAP_SOUND` | The board plays notes: `CMD_SOUND` works ([Sound](#sound-cmd_sound-protocol-12)) |

New bits are added when a board gains something a host can use. A host should ignore bits it doesn't know. It should decide what to expect from the capability bits, never from the model name. Firmware before protocol 4 answers `CMD_GET_BOARD_INFO` with a NACK.

### Status flags (status byte 2)

| Bit | Flag | Meaning |
|---|---|---|
| 0 | `COMMAND_TIMEOUT` | No current command for 100 ms, so 0 A is applied |
| 1 | `CALIBRATION_USED` | The stored alignment was used and `initFOC` alignment was skipped |
| 2 | `INVERTED` | The direction invert setting is on |
| 3 | `DRIVER_FAULT` | The DRV8316 reported a fault at the last poll |
| 4 | `BATTERY_LOW` | Protocol 8: the battery is below its safe cutoff. Also set while `BATTERY_CRITICAL` is |
| 5 | `BATTERY_CRITICAL` | Protocol 8: the battery is below its absolute minimum. Stop now |
| 6 | `BATTERY_MISMATCH` | Protocol 8: the battery is above full charge, so the cell count or type is probably set wrong |

### Battery (status flag bits 4–6, protocol 8)

With a battery set (`PARAM_BATTERY_CELLS` 2–5 and `PARAM_BATTERY_TYPE`), the board compares its supply voltage with that battery's per-cell thresholds times the cell count:

| Type | Absolute minimum (`CRITICAL` below) | Safe cutoff (`LOW` below) | Storage | Full charge (`MISMATCH` 3 % above) |
|---|---|---|---|---|
| 0 LiPo | 3.0 V | 3.3 V | 3.8 V | 4.2 V |
| 1 LiHV | 3.0 V | 3.3 V | 3.85 V | 4.35 V |
| 2 Li-Ion | 2.5 V | 3.0 V | 3.7 V | 4.2 V |

- **Filtering:** the voltage is filtered over about 2 s, so the short sag when the motors accelerate doesn't set a flag.
- **Hysteresis:** a flag clears only once the voltage is 0.05 V per cell back past its threshold.
- **Not set, DC supply or no battery:** no flags are set while the battery is not set (type 4 or no cell count), on a DC supply (type 3), or while the supply reads below 1.5 V per cell, which means no battery is connected (for example, the board runs from USB).
- **Report only:** the board does **not** stop a running motor for the battery. It only reports, so the host can bring a balancing robot to rest first.
- **Start refused:** `CMD_START_FOC` is refused while `BATTERY_LOW` is set. The board replies `0.0` (failed), sends `ERR_BATTERY_LOW` and goes to state `FAULT`. Send `CMD_START_FOC` again once the battery is charged.

### Error codes (`CMD_ERROR` payload)

| Code | Name | Meaning |
|---|---|---|
| 1 | `ERR_MOTOR_INIT` | SimpleFOC `motor.init()` failed |
| 2 | `ERR_CURRENT_SENSE` | Current-sense initialisation failed |
| 3 | `ERR_FOC_INIT` | `initFOC()` failed (sensor or current-sense alignment) |
| 4 | `ERR_DRIVER_FAULT` | DRV8316 fault flag set (over-current, over-temperature, undervoltage and so on; the details are printed on the serial console) |
| 5 | `ERR_BATTERY_LOW` | Protocol 8: `CMD_START_FOC` refused because the battery is below its safe cutoff |

## Typical sequence

1. Wait for a `CMD_DRIVER_STATUS` frame with state `IDLE` from each board.
2. Send `[0x10]` to each board's command ID (`0x021`, `0x022`, …).
3. Wait for the `[0x10][1.0]` reply from each board.
4. Stream the current frames (`0x010` for nodes 1 and 2) with target currents (for example at 100–1000 Hz). Read `CMD_SHAFT_VELOCITY` for feedback.
5. To stop, send 0 A or stop sending. After 100 ms each driver applies 0 A on its own.

## Example host (Python, `python-can`)

This example uses Linux SocketCAN, set up first with `ip link set can0 up type can bitrate 1000000`.

```python
import struct
import time

import can

# Nodes 1 and 2: commands 0x020 + n, telemetry 0x100 + n, currents in frame 0x010.
LEFT_CMD, RIGHT_CMD, CURRENTS = 0x021, 0x022, 0x010
LEFT_TLM, RIGHT_TLM = 0x101, 0x102
CMD_SHAFT_VELOCITY, CMD_DRIVER_STATUS, CMD_START_FOC, CMD_ERROR = 0x02, 0x03, 0x10, 0xFF

bus = can.Bus(interface="socketcan", channel="can0")

def send(arbitration_id, data):
    bus.send(can.Message(arbitration_id=arbitration_id, data=data, is_extended_id=False))

# Start FOC on both drivers and wait for their replies.
send(LEFT_CMD, [CMD_START_FOC])
send(RIGHT_CMD, [CMD_START_FOC])
started = set()
deadline = time.time() + 5
while len(started) < 2 and time.time() < deadline:
    msg = bus.recv(timeout=0.1)
    if msg and msg.arbitration_id in (LEFT_TLM, RIGHT_TLM) and msg.data[0] == CMD_START_FOC:
        ok = struct.unpack(">f", bytes(msg.data[1:5]))[0] == 1.0
        print(hex(msg.arbitration_id), "started" if ok else "FAILED")
        started.add(msg.arbitration_id)

# Command 0.3 A on both motors at 200 Hz and print the velocities.
while True:
    send(CURRENTS, struct.pack(">ff", 0.3, 0.3))  # use float("nan") to leave a node alone
    msg = bus.recv(timeout=0.005)
    if msg and msg.data[0] == CMD_SHAFT_VELOCITY:
        side = "L" if msg.arbitration_id == LEFT_TLM else "R"
        print(side, struct.unpack(">f", bytes(msg.data[1:5]))[0], "rad/s")
    elif msg and msg.data[0] == CMD_DRIVER_STATUS:
        side = "L" if msg.arbitration_id == LEFT_TLM else "R"
        print(side, "supply", struct.unpack(">H", bytes(msg.data[3:5]))[0] / 1000, "V")
    time.sleep(0.005)
```
