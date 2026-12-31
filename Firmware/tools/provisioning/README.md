# Provisioning tools

Scripts to set up and test a robot's motor drivers. The step-by-step procedure for a person is in [docs/provisioning.md](../../../docs/provisioning.md). This file is the reference: every script, option, output and rule, for people and for AI agents running them.

| File | Purpose |
|---|---|
| `provision.py` | Configures, calibrates, tests and checks every board of a robot over CAN, using CAN Bench, and writes a report |
| `psu.py` | Controls the WeAct PD Power Mini V1 bench supply: status, on, off, set the voltage and current limit. Also a module (`Psu`) |
| `usb_console.py` | Sends lines to a board's USB serial console: first node ID, `config`, anything the console takes |
| `../can-bench/bldc-driver.toml` | The CAN Bench profile that `provision.py` drives. Keep it identical to `profiles/bldc-driver.toml` in the can-bench repository |

Requirements: Python 3.8+, `pyserial`, CAN Bench v0.3.9 or later (for `--arg` and `--command`). The boards need firmware 1.12 or later for every step to work (`Settings report` needs protocol 10).

## Rules for running these (agents read this)

- **The motors spin** in `identify`, `align`, `cogging` and `test`. Run those steps only when the user has said the wheels are lifted. `--yes` skips the script's own question, so it is your job to have asked.
- Only one program can hold the CAN adapter. If CAN Bench is open (the user's window), `provision.py` times out or exits with code 2. Ask the user to close it; never kill a CAN Bench you did not start.
- **Bench supply:** never run WeAct's example `com_pdpower.py` (its main does a factory reset). Never save, reset or factory-reset the supply. Setting the voltage and current limit a test needs (`psu.py set`, e.g. 11.4 V / 1.0 A for a 3S robot) is fine, and so are `psu.py on` and `off`; check the setpoint (`psu.py`) before anything spins.
- Give node IDs over USB with one board connected (or `--serial` / `--port`) and that board **off the shared CAN bus**. Two boards with the same node ID on one bus can only be separated over USB.
- `provision.py` saves to the boards' flash (Save & reboot). Don't run it on a robot whose settings the user wants to keep unless they asked for it. Use `--steps check` to read the settings without changing anything, and `verify` to compare them.
- Keep the report files: they are the robot's record.

## provision.py

```text
python provision.py [--robot NAME] [--nodes N ...] [--cells 2-5] [--battery TYPE] [--invert [N ...]]
                    [--firmware IMAGE ...] [--steps LIST] [--can-bench PATH] [--profile TOML]
                    [--no-psu] [--keep-power] [--report-dir DIR] [--yes]
```

| Option | Default | Meaning |
|---|---|---|
| `--robot` | `robot` | Name used in the report file names |
| `--nodes` | `1 2` | Node IDs of the boards. On a two-wheeled robot, 1 = left and 2 = right |
| `--cells` | `3` | Cells in series, 2–5 (ignored for `DC supply` and `not set`) |
| `--battery` | `Li-Ion` | `LiPo`, `LiHV`, `Li-Ion`, `DC supply` or `not set` (case is ignored) |
| `--invert` | not given | Nodes to set to inverted; every other node is set to normal. Not given: direction unchanged. Given with no nodes: all normal |
| `--firmware` | none | Update images (`<env>-<version>.bin`, not `-full`) to install over CAN. Each board takes the image whose board ID matches. Adds the `firmware` step |
| `--steps` | all but `firmware` | Comma-separated: `check,firmware,battery,direction,identify,align,cogging,test,verify`. They always run in that order |
| `--can-bench` | auto | Path to `can-bench`. Otherwise `CAN_BENCH`, then `PATH`, then `%LOCALAPPDATA%\Programs` and `%ProgramFiles%`, there in `TidyCAN` or `CAN Bench`. TidyCAN is the new name of CAN Bench and is found first. Then `/Applications/CAN Bench.app` |
| `--profile` | `../can-bench/bldc-driver.toml` | CAN Bench profile |
| `--no-psu` | off | Don't touch the bench supply |
| `--keep-power` | off | Leave the supply on at the end (by default it is switched off if the script switched it on) |
| `--report-dir` | `provision-reports` | Where the reports go (relative to the current folder) |
| `--yes` | off | Don't ask before the motors spin |

**Exit codes:** `0` = every step passed; `1` = a step or check failed (the run stops at the first failure, the report says which); `2` = setup error (bad option, CAN Bench or profile not found, the wheels question answered no). `argparse` errors also exit with 2.

### Steps in detail

Each CAN Bench call is `can-bench --profile P --open --sequence|--command NAME --node N --exit --yes --no-update-check [--arg k=v ...] [--file F]`. A call passes when its exit code is 0 and it printed no `FAIL` line.

| Step | CAN Bench calls, per node | Checks |
|---|---|---|
| `check` (also run before `verify`) | sequence `Settings report` | The reply's `node_id` equals the node. With `firmware`, `bootloader` must be > 0 |
| `firmware` | `Settings report` (board ID); sequence `Update firmware --file IMAGE` | The image has `SBAP` at offset 0x1C, and its board ID (byte 0x28) matches the board |
| `battery` | sequence `Set battery --arg cells=C --arg battery_type=TYPE` | Passes |
| `direction` | command `Set invert --arg invert=0/1` | Accepted. Then sequence `Save & reboot` for every node changed by `battery` or `direction`, and a wait of 3 s |
| `identify` | command `Reboot` (unless just saved), sequence `Identify motor` | Passes. The sequence saves and reboots itself |
| `align` | if `aligned=1`: sequence `Re-run alignment` (clears, saves, reboots); command `Start FOC`; sequence `Re-run alignment` (stores, saves, reboots); `Settings report` | `Start FOC` replies `ok: 1`; `aligned=1` afterwards |
| `cogging` | command `Start FOC`; sequence `Anti-cogging calibration --arg refine=0`; command `Set anti-cogging --arg mode=on`; sequence `Save & reboot` | All pass |
| `test` | sequence `Auto test`, command `Reboot`; then once: sequence `Both motors test` (on the first node; it uses both motor cards' nodes); command `Reboot` on each | All pass |
| `verify` | sequence `Settings report` | Battery, invert, `aligned=1`, `anti_cogging=on` as asked for by the steps run; `unsaved=0` |

`Both motors test` runs on the nodes of the two motor cards in CAN Bench (1 and 2 unless changed on the Device page), not on `--nodes`.

### Output

The console gets one line per step and node: `HH:MM:SS PASS|FAIL  <step> [node N]: <detail>`. A failure is recorded as step `stopped`.

Three files go in `--report-dir`, named `<robot>-<YYYYmmdd-HHMMSS>`:

- `.md`: a readable report. It has the result, the options, a step table, and a table of the stored settings per node (from `verify`).
- `.json`: the same data for programs. Its fields: `robot`, `started`, `nodes`, `steps`, `battery` (e.g. `"3S Li-Ion"`), `invert`, `ok` (bool), `results` (a list of `{step, node, ok, detail}`), and `settings` (`{node: {key: value}}`, with the keys of the SETTINGS line, as strings).
- `.log`: every CAN Bench command line and its full output.

### The SETTINGS line

The profile's `Settings report` sequence logs readable lines, then one line for scripts:

```text
SETTINGS node=1 model="MiniFOC Mk2" board_id=2 firmware=1.12.1 protocol=11 bootloader=1 node_id=1 invert=1 aligned=1 zero_angle=2.4904 unsaved=0 cells=3S battery="Li-Ion" current_limit_a=… pole_pairs=11 r_ohm=2.8460 l_mh=0.2300 kv=132.20 current_p=0.1150 current_i=1423.00 current_filter_ms=… anti_cogging="on"
```

Values are `key=value`, or `key="value"` when they may contain spaces. Parse them with `(\w+)=("([^"]*)"|\S+)`. A parameter that couldn't be read is `?`.

| Key | Meaning |
|---|---|
| `node` | The node the report was asked for |
| `model`, `board_id` | Model name; board ID (1 = BLDC-Driver v0.2, 2 = MiniFOC Mk2) |
| `firmware`, `protocol`, `bootloader` | Firmware version, CAN protocol version, CAN bootloader version (0 = none) |
| `node_id`, `invert`, `aligned`, `zero_angle`, `unsaved` | Active node ID; 1 = inverted; 1 = sensor alignment stored; its zero electric angle (rad); 1 = pending changes not saved |
| `cells`, `battery`, `current_limit_a` | Battery cells (`2S`–`5S`, or `–` when not set), type (`LiPo`, `LiHV`, `Li-Ion`, `DC supply`, `not set`), current limit (A) |
| `pole_pairs`, `r_ohm`, `l_mh`, `kv` | Motor: pole pairs, phase resistance (Ω), phase inductance (mH), Kv (rpm/V) |
| `current_p`, `current_i`, `current_filter_ms`, `anti_cogging` | Current loop P (V/A), I (V/(A·s)), filter time constant (ms), anti-cogging `off`/`on` |

The same report is available by hand: `can-bench --profile … --open --sequence "Settings report" --node 1 --exit`.

### Examples

```bash
# a new SBR: 3S Li-Ion, left motor (node 1) inverted
python provision.py --robot SBR-03 --nodes 1 2 --cells 3 --battery Li-Ion --invert 1

# update the firmware over CAN first (one image per board type on the robot)
python provision.py --robot SBR-03 --invert 1 --firmware ../../.pio/build/minifoc_mk2/minifoc_mk2-1.12.1.bin

# read and report only (nothing changes, nothing spins)
python provision.py --robot SBR-03 --steps check,verify --no-psu

# a motor was replaced on node 2
python provision.py --robot SBR-03 --nodes 2 --steps identify,align,cogging,test,verify --invert 1
```

`--invert 1` on the last line keeps node 2 normal. Without it, `verify` doesn't check the direction.

## psu.py

WeAct PD Power Mini V1: a USB-C PD powered bench supply (1–20 V, 0.05–3 A) on a USB CDC port (VID 1A86, PID FE0C, found automatically). It keeps several output groups (preset voltage and current limit); the active one is picked on the front panel.

```text
python psu.py               status: identity, PD input, active group, its setpoint, measured output, on/off, CC
python psu.py on            output on
python psu.py off           output off
python psu.py set V A       set the ACTIVE group's voltage and current limit (output state unchanged)
--port COMx                 when auto-detection picks the wrong port
```

As a module (`provision.py` uses it this way):

```python
from psu import Psu
p = Psu()            # or Psu("COM7"); raises if the supply isn't found
p.is_on()            # bool
p.on(settle_s=2.0)   # switch on and wait for the output to settle
v, i = p.live()      # measured output: volts, amps
p.off()
p.close()
```

Other methods: `who_am_i()`, `input()` (state, input V, PD request V), `group()` (active group), `setpoint(gid)` (V, A), `state()` (output on, constant current), `output(on, settle_s)`, `set(gid, volts, amps)` (range-checked). The protocol is described at the top of `psu.py`. There is no CRC; numbers are little-endian. The module never saves, resets or factory-resets the supply.

On the SBR bench, the active group is set to 11.4 V / 1.0 A, which is a 3S Li-Ion pack at its nominal voltage. Motor identification drives up to 1 A, and with a limit below 0.5 A the supply sags and identification fails with "inconsistent readings". So when motors are to spin and the active group's limit is below 0.5 A, `provision.py` raises it to 1.0 A (same voltage) for the run and restores it at the end.

## usb_console.py

The firmware's console on the board's USB port (115200 baud). Boards are found by ST's VID 0x0483.

```text
python usb_console.py                          list boards on USB (port, USB serial number)
python usb_console.py config                   run one command on the only board connected
python usb_console.py "set node 2" save        several, in order (save reboots the board)
python usb_console.py --serial 005E0030 config pick a board by (the start of) its USB serial number
python usb_console.py --port COM20 config
--wait S                                       seconds to collect the output of each command (default 1.5)
```

Exit code 1 when no board is found, or more than one without `--serial` or `--port`. Console commands are listed in the [firmware guide](../../../docs/firmware.md#serial-console-reference-driver).
