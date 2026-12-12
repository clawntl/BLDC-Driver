# Provisioning a robot

This is how to take a robot's new motor drivers from blank boards to a tested, saved setup. One script, [`provision.py`](../Firmware/tools/provisioning/provision.py), does most of it over CAN, using CAN Bench. It also switches the bench power supply on and off. For every option, the output and the exit codes, see the [provisioning tools reference](../Firmware/tools/provisioning/README.md).

The steps:

1. Flash the firmware over USB and give each board its node ID (once per board, by hand).
2. Wire the boards to CAN, lift the wheels and connect the bench supply.
3. Run `provision.py`. It sets the battery and direction, identifies each motor, stores the sensor alignment, calibrates anti-cogging, runs the tests, checks what was stored and writes a report.

## What you need

| Item | Notes |
|---|---|
| Boards | BLDC-Driver v0.2 or MiniFOC Mk2. Their motors are mounted, and the wheels can turn freely |
| USB-C cable | For the first flash and the node ID only |
| CAN adapter | One that CAN Bench supports, connected to the robot's CAN bus. Terminate both ends of the bus |
| [CAN Bench](https://github.com/clawntl/can-bench/releases) v0.3.9 or later | Older versions have no `--arg` or `--command` options. Close any open CAN Bench window before running the script: only one program can hold the adapter |
| Python 3.8+ with `pyserial` | `pip install pyserial` |
| Power | The WeAct PD Power Mini V1 bench supply on the robot's battery input (switched by the script), or the robot's battery or another supply (run with `--no-psu`) |

## 1. Flash each board and give it a node ID

Do this with **one board at a time** on USB and **not** on the shared CAN bus. A new board has CAN switched off until it has a node ID. Two boards with the same ID on one bus can only be told apart again over USB.

```bash
cd Firmware
pio run -e minifoc_mk2 -t upload          # or -e bldc_driver_v02; installs the CAN bootloader too
python tools/provisioning/usb_console.py "set node 1" save
python tools/provisioning/usb_console.py config     # check: node 1, CAN on
```

Repeat for the second board with `"set node 2"`. On a two-wheeled robot, node 1 is the left motor and node 2 the right one. See the [firmware guide](firmware.md#first-time-setup) for the console commands.

Boards that already have firmware 1.12 or later with the CAN bootloader can skip the USB flash. `provision.py --firmware` updates them over CAN.

## 2. Set up the bench

1. Wire both boards to the CAN bus and the adapter.
2. **Lift the robot so that both wheels turn freely.** Motor identification, alignment, anti-cogging calibration and the tests all spin the motors.
3. Connect the bench supply to the battery input, set to the robot's battery voltage (11.4 V for 3S) with a **current limit of at least 0.5 A** (1 A is the usual setting). Motor identification drives the motor with up to 1 A. With a lower limit the supply sags, the boards flag the battery LOW / CRITICAL and identification fails with "inconsistent readings". If the limit is below 0.5 A, the script raises it to 1.0 A for the run (the voltage is unchanged) and puts it back at the end.
4. Close CAN Bench if it is open.

Check that the supply responds:

```bash
python tools/provisioning/psu.py          # status: input, setpoint, measured output, on/off
```

## 3. Run the provisioning

From `Firmware/`:

```bash
python tools/provisioning/provision.py --robot SBR-03 --nodes 1 2 --cells 3 --battery Li-Ion --invert 1
```

- `--robot` names the report.
- `--cells` and `--battery` give the robot's battery: `LiPo`, `LiHV`, `Li-Ion`, or `"DC supply"` for a robot run from a DC rail.
- `--invert` lists the nodes whose motor runs the other way round. On the SBR, the left motor (node 1) is mirrored, so it is inverted. With `--invert` given but empty, every node is set to normal. Without `--invert`, the direction is left as it is.
- To update the firmware over CAN first, add `--firmware minifoc_mk2-1.12.1.bin`, giving one image per board type. Use the update image from `.pio/build/<env>/`, not the `-full` one.

The script asks once whether the wheels are lifted, then takes about 5 minutes for two boards. It prints one line per step. This is a real run on the first SBR Mk2:

```text
01:02:53 bench supply: current limit 0.20 A -> 1.0 A for this run (restored at the end)
01:02:53 bench supply: switching on
01:02:55 bench supply: 11.40 V, 0.078 A
01:02:56 PASS  check node 1: MiniFOC Mk2, firmware 1.12.1, CAN bootloader v1, board ID 2
01:02:58 PASS  check node 2: MiniFOC Mk2, firmware 1.12.1, CAN bootloader v1, board ID 2
01:02:59 PASS  battery node 1: 3S Li-Ion
01:03:00 PASS  battery node 2: 3S Li-Ion
01:03:01 PASS  direction node 1: inverted
01:03:02 PASS  direction node 2: normal
01:03:26 PASS  identify node 1: 11 pole pairs, R 2.802 ohm, L 0.236 mH, Kv 130.1 rpm/V (current loop from R and L: P 0.118 V/A, I 1401.1 V/(A s); current limit 2.00 A (unchanged))
01:03:46 PASS  identify node 2: 11 pole pairs, R 2.794 ohm, L 0.236 mH, Kv 129.5 rpm/V (current loop from R and L: P 0.118 V/A, I 1397.0 V/(A s); current limit 2.00 A (unchanged))
01:04:06 PASS  align node 1: zero angle 2.4333 rad
01:04:23 PASS  align node 2: zero angle 3.0814 rad
01:05:25 PASS  cogging node 1: table 0.096 A peak-to-peak, friction 0.020 A; coverage 100 %, forward/backward agreement 96 %, noise left out 19.5 mA
01:06:27 PASS  cogging node 2: table 0.100 A peak-to-peak, friction 0.020 A; coverage 100 %, forward/backward agreement 97 %, noise left out 18 mA
01:06:49 PASS  test node 1: Auto test 21 passed
01:07:15 PASS  test node 2: Auto test 21 passed
01:07:35 PASS  test: Both motors test 14 passed: node 1 at 0.3 A: 133.6 rad/s, input 0.120 A, supply 11.34 V, FOC loop 15625 Hz | node 2 at 0.3 A: 133.1 rad/s, input 0.111 A, supply 11.34 V, FOC loop 16129 Hz | node 1 at -0.3 A: -134.2 rad/s, input 0.125 A, supply 11.34 V, FOC loop 15873 Hz | node 2 at -0.3 A: -136.3 rad/s, input 0.115 A, supply 11.34 V, FOC loop 16129 Hz
01:07:44 PASS  verify node 1: 3S Li-Ion, invert 1, 11 pole pairs, R 2.8022 ohm, L 0.2364 mH, Kv 130.10, aligned 1, anti-cogging on
01:07:45 PASS  verify node 2: 3S Li-Ion, invert 0, 11 pole pairs, R 2.7941 ohm, L 0.2357 mH, Kv 129.49, aligned 1, anti-cogging on
01:07:45 bench supply: current limit back to 0.20 A
01:07:45 bench supply: off
01:07:45 report: provision-reports/SBR-bench-20261212-010252.md (transcript provision-reports/SBR-bench-20261212-010252.log)
```

It stops at the first failure, switches the supply off again, writes the report and exits with code 1. Fix the cause, then run only the remaining steps with `--steps`:

```bash
python tools/provisioning/provision.py --robot SBR-03 --steps cogging,test,verify
```

### What each step does

| Step | What happens | Motors spin? |
|---|---|---|
| `check` | Reads each node's settings. Each node must answer, with the node ID it was given | No |
| `firmware` | Only with `--firmware`. Updates each board over CAN with the image built for its board ID | No |
| `battery` | Sets the cell count and type (applies at once) | No |
| `direction` | Sets invert on the nodes in `--invert` and normal on the others, then **Save & reboot** | No |
| `identify` | Motor identification after a fresh boot: R, L, pole pairs, Kv, and a current loop to match. It saves and reboots | Yes, ~20 s each |
| `align` | Clears any stored alignment, starts FOC (which aligns the sensor), stores the alignment and saves | Yes, briefly |
| `cogging` | Starts FOC, measures the anti-cogging table, turns anti-cogging on, saves | Yes, 1–2 min each |
| `test` | **Auto test** on each node, then **Both motors test** (both at once, ±0.3 A), then reboots | Yes |
| `verify` | Reads the stored settings back and compares them with what was asked for. There must be no unsaved changes | No |

### Expected values (SBR Mk2, MiniFOC Mk2 with iFlight GM3506-class motors, 3S Li-Ion)

These are from the first robot (December 2026). A second run on the same robot measured R, L and Kv within 3 % of these, so the identification is repeatable. A new robot with the same motors should land close to them:

| | Node 1 (left) | Node 2 (right) | Concern if |
|---|---|---|---|
| Direction | inverted | normal | wheels don't both drive the robot forwards for a positive command |
| Pole pairs | 11 | 11 | anything else for this motor |
| Phase resistance | 2.85 Ω | 2.83 Ω | more than ±15 % off, or the two differ by more than 10 % |
| Phase inductance | 0.230 mH | 0.232 mH | |
| Kv | 132 rpm/V | 132 rpm/V | |
| Current loop | P 0.115, I 1423 | P 0.116, I 1415 | |
| Anti-cogging | ~90–100 mA p-p, coverage 100 %, agreement ≥ 90 % | | coverage or agreement low: run `cogging` again |
| Both motors test | 132–137 rad/s at ±0.3 A, 0.11–0.12 A input each, FOC loop ~15.9 kHz | | FOC loop below 10 kHz |

The zero angle differs from board to board and only shows that the alignment is stored.

## 4. After provisioning

- Keep the report (`provision-reports/<robot>-<time>.md`, plus `.json` and the full `.log`) with the robot's records.
- Check the direction on the robot itself. A positive current on both nodes should drive it forwards. If one wheel runs backwards, run again with a different `--invert` and `--steps direction,verify`.
- Remount a motor, magnet or encoder, and its alignment is wrong. Run `--steps align,verify` for that node (`--nodes 2`).
- Change a motor and you must run `identify,align,cogging,test,verify` for its node.

## Troubleshooting

| Symptom | Cause and fix |
|---|---|
| `CAN Bench not found` | Install it, or give `--can-bench PATH` (or set `CAN_BENCH`) |
| `CAN Bench did not finish in … s` | Another CAN Bench window holds the adapter (close it), or CAN Bench is older than v0.3.9 |
| Exit code 2 with "adapter not open" | Adapter unplugged, or held by another program |
| `node N: no settings report` / `no status received` | Board unpowered, CAN not wired or not terminated, or the board has no node ID yet (step 1) |
| `node N reports node ID M` | The board has a different ID: give it the right one over USB (`usb_console.py "set node N" save`) |
| `bench supply not used (…)` | The supply isn't connected, or `pyserial` is missing. Power the boards yourself, or fix the connection |
| Identification fails with "inconsistent readings: current sense?", and the log shows the battery going LOW / CRITICAL | The supply sagged: its current limit is too low (with `--no-psu` the script can't raise it), or the battery is flat |
| `Start FOC failed` | Battery flags (supply below the low threshold for the cells set): check the supply voltage. A driver fault: check the motor wiring |
| Motor identification fails | The wheel wasn't free, or FOC had already run since boot (the script reboots first, so this means the reboot did not happen) |
| Auto test: "spins in the expected direction" fails | The invert setting is wrong for that node |
| Anti-cogging agreement low | The wheel was touched or the robot moved. Run `--steps cogging,verify` again |

Don't run WeAct's own example script for the supply (`com_pdpower.py`): its main does a factory reset of the supply.
