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

**Settings…** on a motor card opens that board's settings:

| Group | Contents | Takes effect |
|---|---|---|
| Change | Node ID, invert, store or clear the FOC alignment | After **Save & reboot** |
| Apply at once | **Set battery** (cells 2–5; type 0 LiPo, 1 LiHV, 2 Li-Ion; or type 3 = DC supply, 4 = not set: no battery checks), **Set current loop**, **Set anti-cogging**, **Anti-cogging calibration…** | At once; **Save & reboot** keeps them |
| The motor | **Set current limit**, **Identify motor…** (FOC not started since boot; ~20 s, the wheel spins), **Set pole pairs**, R, L, Kv | **Save & reboot** keeps them (Identify motor… offers to save at the end); pole pairs from the next Start FOC, the current limit at once |
| Runtime | Velocity telemetry interval | At once, back to 10 ms after a reset |
| Firmware | **Update firmware…** (pick a `<board>-<version>.bin` update image; firmware 1.12 or a board in its CAN bootloader), **Leave bootloader** | The board restarts with the new firmware; its settings stay. See [Firmware update over CAN](firmware-update.md) |

**Refresh** reads the active and pending settings and every parameter. **Revert** discards unsaved changes, and **Re-run alignment…** walks you through aligning again. If the node ID changed, **Save & reboot** makes the card follow the board to its new ID.

A board that has never been configured has CAN switched off, so give it its first node ID over USB serial (see the [firmware guide](firmware.md#first-time-setup)). Never give two boards on one bus the same node ID: their frames can't be told apart, and only USB serial can fix it. **Set node** refuses an ID that is already on the bus.

## Test station (command line)

Sequences can also be started from the command line (`--sequence`; with `--exit` CAN Bench closes when it ends), which is handy at a test station. The window still opens, and sequences that move the motor first ask in a dialog. The exit code is 0 when every check passed:

```bash
can-bench --profile Firmware/tools/can-bench/bldc-driver.toml --open --sequence "Auto test" --node 1 --exit
```

> [!NOTE]
> **Auto test** also sends current to the board's partner node (the other half of its current frame: 1/2, 3/4, …) to check that the board ignores it. Don't have that partner on the bus while it runs.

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
