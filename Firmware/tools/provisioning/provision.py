"""Provision a robot's motor drivers over CAN: battery, direction, motor identification, sensor
alignment, anti-cogging, then tests, a check of everything stored, and a report.

See docs/provisioning.md (the procedure) and README.md next to this file (reference).

  python provision.py --robot SBR-03 --nodes 1 2 --cells 3 --battery Li-Ion --invert 1

Needs: CAN Bench v0.3.9 or later (the --arg / --command options), the CAN adapter connected and
not open in another CAN Bench window, boards on firmware 1.12 or later with distinct node IDs, and
the wheels lifted. The WeAct PD Power bench supply is switched on and off when it is connected
(--no-psu to leave power to you).

Exit code: 0 everything passed, 1 a step or check failed (the run stops there), 2 setup error.
"""
import argparse
import datetime
import json
import os
import re
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_PROFILE = os.path.normpath(os.path.join(HERE, "..", "can-bench", "bldc-driver.toml"))
ALL_STEPS = ["check", "firmware", "battery", "direction", "identify", "align", "cogging", "test", "verify"]
BATTERY_TYPES = ["LiPo", "LiHV", "Li-Ion", "DC supply", "not set"]
MIN_PSU_LIMIT_A = 0.5   # motor identification drives up to 1 A; with less the supply sags and readings go wrong
RUN_PSU_LIMIT_A = 1.0   # what the limit is raised to for a run when it is lower
REBOOT_S = 3.0          # a board saving and rebooting is back on the bus well within this


class Failed(Exception):
    pass


# ---------------------------------------------------------------- CAN Bench
def find_can_bench(given):
    """CAN Bench is called TidyCAN after v0.3.9. An update keeps the folder with the old name."""
    cands = [given, os.environ.get("CAN_BENCH"), shutil.which("tidycan"), shutil.which("can-bench")]
    for exe in ("tidycan.exe", "can-bench.exe"):
        for base in (os.environ.get("LOCALAPPDATA"), os.environ.get("ProgramFiles")):
            for folder in ("TidyCAN", "CAN Bench"):
                if base:
                    cands.append(os.path.join(base, "Programs", folder, exe))
                    cands.append(os.path.join(base, folder, exe))
    cands.append("/Applications/CAN Bench.app/Contents/MacOS/can-bench")
    for c in cands:
        if c and os.path.isfile(c):
            return c
    return None


class Bench:
    """Runs one CAN Bench sequence or command per call and keeps the whole transcript."""

    def __init__(self, exe, profile, log):
        self.exe, self.profile, self.log = exe, profile, log

    def run(self, kind, name, node, args=None, file=None, timeout=240):
        cmd = [self.exe, "--profile", self.profile, "--open", "--" + kind, name, "--node", str(node),
               "--exit", "--yes", "--no-update-check"]
        for k, v in (args or {}).items():
            cmd += ["--arg", f"{k}={v}"]
        if file:
            cmd += ["--file", file]
        self.log.write(f"\n$ {' '.join(cmd)}\n")
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=timeout)
        except subprocess.TimeoutExpired:
            raise Failed(f"{name} (node {node}): CAN Bench did not finish in {timeout} s. Is the adapter open in "
                         f"another CAN Bench window, or is CAN Bench older than v0.3.9 (no --{kind})?")
        out = r.stdout + r.stderr
        self.log.write(out)
        self.log.flush()
        lines = out.splitlines()
        res = {
            "code": r.returncode,
            "lines": lines,
            "pass": [m.group(1) for l in lines if (m := re.search(r"\sPASS\s+(.*)$", l))],
            "fail": [m.group(1) for l in lines if (m := re.search(r"\sFAIL\s+(.*)$", l))],
        }
        if r.returncode == 2:
            raise Failed(f"{name} (node {node}): {out.strip()}")
        return res


def die(msg):
    """Setup error: nothing was run. Exit code 2."""
    print(msg, file=sys.stderr, flush=True)
    sys.exit(2)


def say(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


def expect(res, what):
    """A run must have passed: exit code 0 and no FAIL lines."""
    if res["code"] != 0 or res["fail"]:
        why = "; ".join(res["fail"]) or next((l.split("====")[1].strip() for l in res["lines"] if "stopped:" in l or "aborted" in l), f"exit code {res['code']}")
        raise Failed(f"{what}: {why}")


def settings(bench, node):
    """The board's stored settings, from the profile's Settings report (its SETTINGS line)."""
    res = bench.run("sequence", "Settings report", node, timeout=60)
    line = next((l for l in res["lines"] if "SETTINGS node=" in l), None)
    if res["code"] != 0 or line is None:
        raise Failed(f"node {node}: no settings report (is it on the bus? {'; '.join(res['lines'][-2:])})")
    return {m.group(1): (m.group(3) if m.group(3) is not None else m.group(2))
            for m in re.finditer(r'(\w+)=("([^"]*)"|\S+)', line[line.index("SETTINGS"):])}


def start_foc(bench, node):
    res = bench.run("command", "Start FOC", node, timeout=30)
    if res["code"] != 0 or not any('"ok": 1' in l for l in res["pass"]):
        raise Failed(f"node {node}: Start FOC failed ({'; '.join(res['pass'] + res['fail']) or 'no reply'})")


def save_reboot(bench, node):
    expect(bench.run("sequence", "Save & reboot", node, timeout=60), f"node {node}: Save & reboot")
    time.sleep(REBOOT_S)


def reboot(bench, node):
    bench.run("command", "Reboot", node, timeout=30)
    time.sleep(REBOOT_S)


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description="Provision a robot's BLDC-Driver / MiniFOC boards over CAN")
    ap.add_argument("--robot", default="robot", help="name for the report (e.g. SBR-03)")
    ap.add_argument("--nodes", type=int, nargs="+", default=[1, 2], help="node IDs of the boards (default 1 2)")
    ap.add_argument("--cells", type=int, default=3, help="battery cells in series (2-5; default 3)")
    ap.add_argument("--battery", default="Li-Ion", help=f"battery type: {', '.join(BATTERY_TYPES)} (default Li-Ion)")
    ap.add_argument("--invert", type=int, nargs="*", help="nodes whose direction is inverted (the others normal); omit to leave direction as it is")
    ap.add_argument("--firmware", nargs="+", metavar="IMAGE", help="update images (<board>-<version>.bin) to install over CAN first; each board takes the one built for it")
    ap.add_argument("--steps", default=",".join(s for s in ALL_STEPS if s != "firmware"),
                    help=f"comma-separated subset of {','.join(ALL_STEPS)} (default all but firmware; --firmware adds it)")
    ap.add_argument("--can-bench", help="path to can-bench(.exe) (default: CAN_BENCH, PATH, the usual install folders)")
    ap.add_argument("--profile", default=DEFAULT_PROFILE)
    ap.add_argument("--no-psu", action="store_true", help="don't touch the bench supply")
    ap.add_argument("--keep-power", action="store_true", help="leave the bench supply on at the end")
    ap.add_argument("--report-dir", default="provision-reports")
    ap.add_argument("--yes", action="store_true", help="don't ask before the motors spin")
    a = ap.parse_args()

    steps = [s.strip() for s in a.steps.split(",") if s.strip()]
    if a.firmware and "firmware" not in steps:
        steps.insert(1, "firmware")
    bad = [s for s in steps if s not in ALL_STEPS]
    if bad:
        die(f"unknown step(s) {bad}; steps are {ALL_STEPS}")
    if a.battery.lower() not in [b.lower() for b in BATTERY_TYPES]:
        die(f"--battery must be one of {BATTERY_TYPES}")
    battery = next(b for b in BATTERY_TYPES if b.lower() == a.battery.lower())
    if battery in ("LiPo", "LiHV", "Li-Ion") and not 2 <= a.cells <= 5:
        die("--cells must be 2-5")
    exe = find_can_bench(a.can_bench)
    if not exe:
        die("CAN Bench not found: install it, or give --can-bench PATH (or set CAN_BENCH)")
    if not os.path.isfile(a.profile):
        die(f"profile not found: {a.profile}")

    moving = {"identify", "align", "cogging", "test"} & set(steps)
    if moving and not a.yes:
        ans = input(f"The motors of nodes {a.nodes} WILL spin (motor identification, alignment, anti-cogging, tests).\n"
                    "Wheels lifted and free to turn? [y/N] ")
        if ans.strip().lower() not in ("y", "yes"):
            die("stopped: nothing was changed")

    os.makedirs(a.report_dir, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    base = os.path.join(a.report_dir, f"{a.robot}-{stamp}")
    log = open(base + ".log", "w", encoding="utf-8")
    bench = Bench(exe, a.profile, log)
    results = {"robot": a.robot, "started": stamp, "nodes": a.nodes, "steps": steps, "battery": f"{a.cells}S {battery}" if battery in ("LiPo", "LiHV", "Li-Ion") else battery,
               "invert": a.invert, "results": [], "settings": {}, "ok": False}

    def record(step, node, ok, detail):
        results["results"].append({"step": step, "node": node, "ok": ok, "detail": detail})
        say(f"{'PASS' if ok else 'FAIL'}  {step}{'' if node is None else f' node {node}'}: {detail}")

    psu = None
    psu_was_on = True
    restore_limit = None
    if not a.no_psu:
        try:
            import psu as psu_mod
            psu = psu_mod.Psu()
            g = psu.group()
            v_set, a_set = psu.setpoint(g)
            if moving and a_set < MIN_PSU_LIMIT_A:
                # identification drives up to 1 A: raise the limit for this run, put it back at the end
                psu.set(g, v_set, RUN_PSU_LIMIT_A)
                restore_limit = (g, v_set, a_set)
                if psu.setpoint(g)[1] < MIN_PSU_LIMIT_A:
                    raise IOError("the supply did not take the new current limit")
                say(f"bench supply: current limit {a_set:.2f} A -> {RUN_PSU_LIMIT_A:.1f} A for this run (restored at the end)")
            psu_was_on = psu.is_on()
            if not psu_was_on:
                say("bench supply: switching on")
                psu.on(settle_s=2.5)
            v, i = psu.live()
            say(f"bench supply: {v:.2f} V, {i:.3f} A")
        except Exception as e:      # no supply, or no pyserial: power is up to you
            say(f"bench supply not used ({e})")
            if restore_limit is not None:
                try:
                    psu.set(*restore_limit)
                except Exception:
                    pass
            psu = None

    code = 0
    try:
        # ---- check: every node answers, distinct node IDs, firmware version
        if "check" in steps or "verify" in steps:
            for n in a.nodes:
                s = settings(bench, n)
                if int(s["node_id"]) != n:
                    raise Failed(f"node {n} reports node ID {s['node_id']}")
                record("check", n, True, f"{s['model']}, firmware {s['firmware']}, CAN bootloader v{s['bootloader']}, board ID {s['board_id']}")
                if int(s["bootloader"]) == 0 and "firmware" in steps:
                    raise Failed(f"node {n} has no CAN bootloader: flash it once over USB")

        # ---- firmware: update over CAN with the image built for each board
        if "firmware" in steps:
            for n in a.nodes:
                bid = settings(bench, n)["board_id"]
                done = False
                for img in a.firmware:
                    data = open(img, "rb").read(0x2C)
                    # image header (include/firmware_layout.h): "SBAP" at 0x1C, board ID in the low byte at 0x28
                    if len(data) < 0x2C or data[0x1C:0x20] != b"SBAP":
                        raise Failed(f"{img} is not an update image (<board>-<version>.bin; not the -full one)")
                    if data[0x28] == int(bid):
                        res = bench.run("sequence", "Update firmware", n, file=os.path.abspath(img), timeout=120)
                        expect(res, f"node {n}: firmware update with {os.path.basename(img)}")
                        record("firmware", n, True, "; ".join(res["pass"]))
                        done = True
                        time.sleep(1.0)
                        break
                if not done:
                    raise Failed(f"node {n}: none of the images is for board ID {bid}")

        # ---- battery (applies at once) and direction (pending), then saved
        changed = set()
        if "battery" in steps:
            for n in a.nodes:
                res = bench.run("sequence", "Set battery", n, {"cells": a.cells, "battery_type": battery}, timeout=60)
                expect(res, f"node {n}: Set battery")
                record("battery", n, True, f"{a.cells}S {battery}")
                changed.add(n)
        if "direction" in steps and a.invert is not None:
            for n in a.nodes:
                inv = 1 if n in a.invert else 0
                expect(bench.run("command", "Set invert", n, {"invert": inv}, timeout=30), f"node {n}: Set invert")
                record("direction", n, True, "inverted" if inv else "normal")
                changed.add(n)
        for n in sorted(changed):
            save_reboot(bench, n)

        # ---- motor identification (needs a fresh boot; saves and reboots)
        if "identify" in steps:
            for n in a.nodes:
                if n not in changed:
                    reboot(bench, n)
                res = bench.run("sequence", "Identify motor", n, timeout=120)
                expect(res, f"node {n}: motor identification")
                current = next((l for l in res["lines"] if "current loop from R and L" in l), "")
                record("identify", n, True, "; ".join(res["pass"]).replace("Identify motor — ", "") + (f" ({current.split('  ', 1)[-1].strip()})" if current else ""))
                time.sleep(REBOOT_S)

        # ---- sensor alignment: clear the stored one, align on Start FOC, store it
        if "align" in steps:
            for n in a.nodes:
                if settings(bench, n)["aligned"] == "1":
                    bench.run("sequence", "Re-run alignment", n, timeout=60)   # clears it and saves (reboots)
                    time.sleep(REBOOT_S)
                start_foc(bench, n)
                bench.run("sequence", "Re-run alignment", n, timeout=60)       # FOC running, none stored: store and save
                time.sleep(REBOOT_S)
                s = settings(bench, n)
                if s["aligned"] != "1":
                    raise Failed(f"node {n}: the alignment was not stored")
                record("align", n, True, f"zero angle {s['zero_angle']} rad")

        # ---- anti-cogging: measure the table with FOC running, switch it on, save
        if "cogging" in steps:
            for n in a.nodes:
                start_foc(bench, n)
                res = bench.run("sequence", "Anti-cogging calibration", n, {"refine": 0}, timeout=200)
                expect(res, f"node {n}: anti-cogging calibration")
                q = next((l.split("  ", 1)[-1].strip() for l in res["lines"] if "coverage" in l), "")
                expect(bench.run("command", "Set anti-cogging", n, {"mode": "on"}, timeout=30), f"node {n}: Set anti-cogging")
                save_reboot(bench, n)
                record("cogging", n, True, "; ".join(res["pass"]).replace("Anti-cogging calibration — ", "") + (f"; {q}" if q else ""))

        # ---- tests
        if "test" in steps:
            for n in a.nodes:
                res = bench.run("sequence", "Auto test", n, timeout=120)
                expect(res, f"node {n}: Auto test")
                record("test", n, True, f"Auto test {len(res['pass'])} passed")
                reboot(bench, n)    # FOC stopped again: the next node's Auto test drives this one as its partner
            if len(a.nodes) >= 2:
                res = bench.run("sequence", "Both motors test", a.nodes[0], timeout=120)
                expect(res, "Both motors test")
                info = [l.split("  ", 1)[-1].strip() for l in res["lines"] if " A: " in l and "rad/s" in l]
                record("test", None, True, f"Both motors test {len(res['pass'])} passed: " + " | ".join(info))
            for n in a.nodes:
                reboot(bench, n)    # leave FOC stopped

        # ---- verify what is stored against what was asked for
        if "verify" in steps:
            for n in a.nodes:
                s = settings(bench, n)
                results["settings"][n] = s
                problems = []
                chem = battery in ("LiPo", "LiHV", "Li-Ion")
                if "battery" in steps and (s["battery"] != battery or (chem and s["cells"] != f"{a.cells}S")):
                    problems.append(f"battery {s['cells']} {s['battery']}, expected {f'{a.cells}S ' if chem else ''}{battery}")
                if a.invert is not None and s["invert"] != ("1" if n in a.invert else "0"):
                    problems.append(f"invert={s['invert']}")
                if "align" in steps and s["aligned"] != "1":
                    problems.append("no stored alignment")
                if "cogging" in steps and s["anti_cogging"] != "on":
                    problems.append(f"anti-cogging {s['anti_cogging']}")
                if s["unsaved"] != "0":
                    problems.append("unsaved changes")
                if problems:
                    raise Failed(f"node {n}: stored settings differ: {', '.join(problems)}")
                record("verify", n, True, f"{s['cells']} {s['battery']}, invert {s['invert']}, {s['pole_pairs']} pole pairs, "
                       f"R {s['r_ohm']} ohm, L {s['l_mh']} mH, Kv {s['kv']}, aligned {s['aligned']}, anti-cogging {s['anti_cogging']}")
        results["ok"] = True
    except Failed as e:
        record("stopped", None, False, str(e))
        code = 1
    except KeyboardInterrupt:
        record("stopped", None, False, "interrupted (Ctrl+C)")
        code = 1
    finally:
        if psu is not None and restore_limit is not None:
            try:
                psu.set(*restore_limit)
                say(f"bench supply: current limit back to {restore_limit[2]:.2f} A")
            except Exception as e:
                say(f"bench supply: could not restore the current limit ({e})")
        if psu is not None and not a.keep_power and not psu_was_on:
            try:
                psu.off()
                say("bench supply: off")
            except Exception as e:
                say(f"bench supply: could not switch off ({e})")
        log.close()
        write_report(base, results, exe, a)
        say(f"report: {base}.md (transcript {base}.log)")
    sys.exit(code)


def write_report(base, r, exe, a):
    with open(base + ".json", "w", encoding="utf-8") as f:
        json.dump(r, f, indent=2)
    L = [f"# Provisioning report: {r['robot']}", "",
         f"- Started: {r['started']}",
         f"- Result: **{'PASSED' if r['ok'] else 'FAILED'}**",
         f"- Nodes: {r['nodes']}; battery {r['battery']}; inverted: {r['invert'] if r['invert'] is not None else 'unchanged'}",
         f"- Steps: {', '.join(r['steps'])}",
         f"- CAN Bench: {exe}; profile: {a.profile}", "",
         "| Step | Node | Result | Detail |", "|---|---|---|---|"]
    for x in r["results"]:
        L.append(f"| {x['step']} | {'' if x['node'] is None else x['node']} | {'PASS' if x['ok'] else 'FAIL'} | {x['detail'].replace('|', '/')} |")
    if r["settings"]:
        L += ["", "## Stored settings", ""]
        keys = list(next(iter(r["settings"].values())).keys())
        L.append("| Setting | " + " | ".join(f"node {n}" for n in r["settings"]) + " |")
        L.append("|---|" + "---|" * len(r["settings"]))
        for k in keys:
            if k == "node":
                continue
            L.append(f"| {k} | " + " | ".join(str(s.get(k, '')) for s in r["settings"].values()) + " |")
    L += ["", f"Full CAN Bench transcript: `{os.path.basename(base)}.log`; machine-readable: `{os.path.basename(base)}.json`.", ""]
    with open(base + ".md", "w", encoding="utf-8") as f:
        f.write("\n".join(L))


if __name__ == "__main__":
    sys.path.insert(0, HERE)
    main()
