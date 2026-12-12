# CAN tools

Use [CAN Bench](https://github.com/clawntl/can-bench) to drive and test boards over CAN from a PC. Load the device profile [`Firmware/tools/can-bench/bldc-driver.toml`](../Firmware/tools/can-bench/bldc-driver.toml), which covers CAN protocol 11 (firmware 1.12), in classic CAN or CAN FD. It works with any board running this firmware (BLDC-Driver, MiniFOC and later ones), because each board reports its own model name and capabilities.

> [!CAUTION]
> The motors **will** spin. Clamp them or lift the wheels before you start FOC or run a test.

The Python tools that came before (`cantest_gui.py`, `cantest.py`) are archived in [`Firmware/tools/archive/can_test`](../Firmware/tools/archive/can_test). They only speak protocol 4 and are no longer updated.

## Setup

1. Install CAN Bench from its [releases](https://github.com/clawntl/can-bench/releases). It works with CANable 2.5 adapters (Candlelight or Slcan firmware), such as a WeAct USB2CANFD v2.
2. On the **Device** page, press **Load…** and pick `Firmware/tools/can-bench/bldc-driver.toml`.
3. Press **Apply** to copy the profile's bus settings (1 Mbit/s, 87.5 % sample point; CAN FD data phase 5 Mbit/s, 75 %) to the CAN Terminal page. Then open the adapter there. With CAN FD ticked, CAN Bench (v0.3.5 or later) sends the profile's frames as FD with bit-rate switch and boards on firmware 1.9+ answer in FD; the **FD frames** switch on the Device page turns that off again. Untick CAN FD for boards with older firmware or a bus with classic-only nodes.

To try the profile without hardware, start CAN Bench with `--demo` and open the *Demo bus*. Two simulated boards answer. The simulated boards run protocol 4, so the battery, current loop and anti-cogging settings are refused there.

## The Device page

- **Left motor / Right motor**: one card per board. Pick its node ID in the title (default node 1 on the left, node 2 on the right). Each card shows:
  - the board's state, velocity, status flags and battery flags (`LOW`, `CRITICAL`, `MISMATCH`);
  - supply voltage, input current and power;
  - commanded and measured currents.

  It has **Start FOC**, **Send** and a current slider with presets. **Auto test** and **Bus-off test** run the test sequences, and **Info** reads the model, firmware, serial number and battery setting.
- **Both**: **Start FOC both**, **Link sliders + Send**, **Abort test**, and **STOP both** (or Esc), which sends 0 A to every board and stops all sending.
- **Velocity and current**: plots of velocity, commanded current, measured q current and supply voltage.
- **Log**: state and flag changes, replies, refused commands and test results.

A card with **Send** off sends NaN ("no command") for its node, so that board times out to 0 A.

To watch a bus that the robot's controller drives, don't tick **Send**. The cards then show what each board reports, and *current frames from another controller* shows the controller's command rate and any gaps longer than the 100 ms timeout. CAN Terminal's silent mode keeps the adapter from acknowledging frames.

## Settings

**Settings…** on a motor card opens that board's settings window. It reads everything when it opens; **Refresh** reads it again. Each row shows the setting's name, its value now, an input with units (a drop-down where there is a choice, such as the battery type) prefilled with the current value, **Set**, and when the change takes effect.

| Section | Rows | Takes effect |
|---|---|---|
| Board | Node ID, direction | After **Save & reboot** |
| | Battery (cells 2–5 and LiPo / LiHV / Li-Ion; or DC supply or not set: no battery checks), current limit | At once |
| Motor | Pole pairs, phase resistance (Ω), phase inductance (mH), Kv (rpm/V) | From the next Start FOC. Changing the pole pairs also forgets the stored alignment |
| Control | Current loop P (V/A), I (V/(A·s)) and filter (ms), anti-cogging off / on, velocity telemetry interval (ms) | At once; the telemetry interval goes back to 10 ms after a reset |
| | FOC loop rate | Read only: measured while FOC runs |
| Calibration | Sensor alignment: **Re-run…**, **Store this boot's**, **Clear** | After **Save & reboot** |
| | Motor identification: **Identify…** (FOC not started since boot; ~20 s, the wheel spins), **Abort** | It offers to save at the end |
| | Anti-cogging table: **Calibrate…** (first or refine), **Abort**, **Clear table** | It offers to save at the end |

The top row has **Save & reboot**, **Revert changes**, **Reboot**, **Refresh**, and shows whether the board has unsaved changes. Settings that apply at once are lost at the next reset unless they are saved. If the node ID changed, **Save & reboot** makes the card follow the board to its new ID. Long jobs show a progress bar at the bottom.

A board that has never been configured has CAN switched off, so give it its first node ID over USB serial (see the [firmware guide](firmware.md#first-time-setup)). Never give two boards on one bus the same node ID: their frames can't be told apart, and only USB serial can fix it. **Set** on the node ID refuses an ID that is already on the bus.

## Firmware

**Firmware…** on a motor card opens the board's firmware window: its board, firmware and CAN bootloader versions, and whether it runs its firmware or waits in its bootloader (**Check** reads them again). **Choose image and update…** installs a `<board>-<version>.bin` update image (firmware 1.12, or a board in its CAN bootloader) with a progress bar. The board restarts with the new firmware and keeps its settings. **Leave bootloader** starts the firmware of a board that waits in its bootloader. See [Firmware update over CAN](firmware-update.md).

## Test station (command line)

Sequences and single commands can also be run from the command line, which is handy at a test station and for scripts. The window still opens. Sequences that move the motor ask first in a dialog, unless `--yes` is given. With `--exit`, CAN Bench closes when the run ends. The exit code is 0 when every check passed, 1 when one failed, and 2 for a setup error (an unknown name or argument, the adapter not open after 5 s, the node not heard).

```bash
can-bench --profile Firmware/tools/can-bench/bldc-driver.toml --open --sequence "Auto test" --node 1 --exit
can-bench --profile … --open --sequence "Set battery" --node 1 --arg cells=3 --arg battery_type=Li-Ion --exit --yes
can-bench --profile … --open --command "Set invert" --node 1 --arg invert=1 --exit
can-bench --profile … --open --sequence "Settings report" --node 2 --exit
```

`--arg NAME=VALUE` (repeat it for each argument) takes a number in the units shown in the Settings window, or a drop-down's text. `--command` sends one command and passes if the board accepts it.

Sequences made for scripts:

| Sequence | What it does |
|---|---|
| **Settings report** | Logs everything the board has stored, in words, then one `SETTINGS node=1 model="…" firmware=1.12.1 … anti_cogging="on"` line of `key=value` pairs (see the [provisioning reference](../Firmware/tools/provisioning/README.md#the-settings-line)) |
| **Both motors test** | Reboots the nodes of both motor cards, starts them together, drives both at +0.3 A and −0.3 A, and checks the start, the speed, the FOC loop rate (above 10 kHz), faults and the battery flags. The motors spin |
| **Auto test**, **Identify motor**, **Anti-cogging calibration**, **Re-run alignment**, **Save & reboot**, **Update firmware** | As on the buttons |

To set up a whole robot in one go (battery, direction, identification, alignment, anti-cogging, tests and a report), use [provisioning](provisioning.md), which runs these for you.

> [!NOTE]
> **Auto test** also sends current to the board's partner node (the other half of its current frame: 1/2, 3/4, …) to check that the board ignores it. If the partner is on the bus with FOC started, its motor spins too, so reboot it first (or stop FOC on it).

## Editing the profile

The profile is plain TOML. CAN Bench's [profile reference](https://github.com/clawntl/can-bench/blob/main/profiles/README.md) describes every key. Keep the profile in step with [`can_protocol.h`](../Firmware/include/can_protocol.h) when the protocol changes, and change its `name` to the new protocol version. Click **⟳ Reload** on the Device page after saving; mistakes are reported at the top of the page.

## Older firmware

| Firmware (protocol) | What works |
|---|---|
| 1.11+ (10) | Everything |
| 1.8–1.10 (8–9) | Everything except the motor settings and identification; CAN FD needs 1.9 |
| 1.7 (7) | Also no battery settings and flags |
| 1.4–1.6 (5–6) | Also no anti-cogging or serial number; the measured currents need 1.6 |
| 1.2–1.3 (3–4) | Driving, tests, node ID, invert and alignment. 1.2 doesn't report its model name |
| 1.0–1.1 (1–2) | Update the firmware over USB: these use left/right CAN IDs or have no configuration over CAN |
