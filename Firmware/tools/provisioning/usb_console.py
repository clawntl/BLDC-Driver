"""Send lines to a board's USB serial console and print what comes back.

The firmware's console runs on the board's USB port (115200 baud, any line ending). Typical
use while provisioning: give a new board its node ID before it goes on the shared CAN bus.

  python usb_console.py                       list the boards on USB
  python usb_console.py config                run one command (on the only board connected)
  python usb_console.py "set node 2" save     several commands in order (save reboots the board)
  python usb_console.py --serial 005E0030 config   pick a board by (the start of) its USB serial
  python usb_console.py --port COM20 config
  --wait S   seconds to collect output after each command (default 1.5)

Exit code 1 when no board (or more than one, without --serial/--port) is connected.
"""
import argparse
import sys
import time

import serial
import serial.tools.list_ports as lp

STM32_VID = 0x0483


def boards():
    return [p for p in lp.comports() if p.vid == STM32_VID]


def main():
    ap = argparse.ArgumentParser(description="Send lines to a board's USB console")
    ap.add_argument("commands", nargs="*")
    ap.add_argument("--port")
    ap.add_argument("--serial", help="the board's USB serial number, or its start")
    ap.add_argument("--wait", type=float, default=1.5)
    a = ap.parse_args()

    if a.port:
        port = a.port
    else:
        found = boards()
        if a.serial:
            found = [p for p in found if (p.serial_number or "").upper().startswith(a.serial.upper())]
        if not a.commands:
            for p in found:
                print(p.device, p.serial_number, p.description)
            if not found:
                print("no board on USB")
            sys.exit(0 if found else 1)
        if len(found) != 1:
            print("found %d boards on USB: %s; pick one with --serial or --port"
                  % (len(found), [(p.device, p.serial_number) for p in found]))
            sys.exit(1)
        port = found[0].device

    s = serial.Serial(port, 115200, timeout=0.1)

    def drain(t):
        end = time.time() + t
        while time.time() < end:
            d = s.read(4096)
            if d:
                sys.stdout.write(d.decode(errors="replace"))
                sys.stdout.flush()

    drain(0.3)
    for c in a.commands:
        print(f">>> {c}")
        s.write((c + "\n").encode())
        drain(a.wait)


if __name__ == "__main__":
    main()
