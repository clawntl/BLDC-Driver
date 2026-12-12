"""Bench power supply control: WeAct PD Power Mini V1 (USB CDC, VID 1A86 PID FE0C).

The supply makes a fixed output (1-20 V, 0.05-3 A) from a USB-C PD charger. It keeps several
output "groups" (preset voltage + current limit); the front panel selects the active one.

This module only reads the supply's state, switches the output on and off, and (only when
asked to, `set`) changes one group's voltage and current limit. It never saves, resets or
factory-resets anything. Do NOT run WeAct's own example script com_pdpower.py: its main
does a factory reset.

Protocol (no CRC): a request is [register (| 0x80 to read), payload..., 0x0A]; a read reply is
[register, payload...]. Multi-byte numbers are little-endian.

  0x01 WHO      read: identity text
  0x02 STATE    read: bit 0 output on, bit 1 constant current (limit reached)
                write [0x02, 1|0, 0x0A]: output on / off
  0x03 OUT_ID   read: active group number
  0x04 OUT_DATA read [0x84, group, 0x0A] -> group, mV (2), mA (2)
                write [0x04, group, mV (2), mA (2), 0x0A]
  0x05 DISPLAY  read: measured output mV (2), mA (2)
  0x0A INPUT    read: state, input mV (2), PD request in 0.1 V (2)

Command line:
  python psu.py            status (identity, input, active group, setpoint, measured, state)
  python psu.py on | off   switch the output
  python psu.py set V A    set the ACTIVE group's voltage and current limit (the output state
                           is not changed)
  --port COMx              when auto-detection (by USB VID/PID) picks the wrong port
"""
import argparse
import sys
import time

import serial
import serial.tools.list_ports as lp

END = 0x0A
READ = 0x80
WHO, EN_STATE, OUT_ID, OUT_DATA, OUT_DISPLAY, INPUT = 0x01, 0x02, 0x03, 0x04, 0x05, 0x0A
VID, PID = 0x1A86, 0xFE0C


def find_port():
    """The supply's COM port, found by its USB VID/PID; None if it isn't connected."""
    for p in lp.comports():
        if p.vid == VID and p.pid == PID:
            return p.device
    return None


class Psu:
    def __init__(self, port=None):
        port = port or find_port()
        if port is None:
            raise IOError("WeAct PD Power supply not found (USB VID 1A86 PID FE0C); is it plugged in?")
        self.port = port
        self.s = serial.Serial(port, 115200, timeout=0.05)
        time.sleep(0.1)
        self.s.reset_input_buffer()

    def close(self):
        self.s.close()

    def _read(self, req, n):
        """Send a read request; return the n payload bytes of the reply."""
        self.s.reset_input_buffer()
        self.s.write(bytes(req))
        buf = bytearray()
        end = time.time() + 1.0
        while time.time() < end and len(buf) < n + 2:
            buf += self.s.read(64)
        if len(buf) < n + 2 or (buf[0] & 0x7F) != (req[0] & 0x7F):
            raise IOError(f"bad reply to {bytes(req).hex()}: {bytes(buf).hex()}")
        return buf[1:1 + n]

    def who_am_i(self):
        self.s.reset_input_buffer()
        self.s.write(bytes([WHO | READ, END]))
        buf = bytearray()
        end = time.time() + 1.0
        while time.time() < end:
            buf += self.s.read(64)
            if len(buf) > 1 and buf.endswith(b"\n"):
                break
        return bytes(buf[1:-1]).decode(errors="replace")

    def input(self):
        """(state, input V, PD request V)"""
        d = self._read([INPUT | READ, END], 5)
        return d[0], (d[1] | d[2] << 8) / 1000, (d[3] | d[4] << 8) / 10

    def group(self):
        """The active output group."""
        return self._read([OUT_ID | READ, END], 1)[0]

    def setpoint(self, gid):
        """(V, A) of a group."""
        d = self._read([OUT_DATA | READ, gid, END], 5)
        return (d[1] | d[2] << 8) / 1000, (d[3] | d[4] << 8) / 1000

    def live(self):
        """(V, A) measured at the output."""
        d = self._read([OUT_DISPLAY | READ, END], 4)
        return (d[0] | d[1] << 8) / 1000, (d[2] | d[3] << 8) / 1000

    def state(self):
        """bit 0 output on, bit 1 constant current"""
        return self._read([EN_STATE | READ, END], 1)[0]

    def is_on(self):
        return bool(self.state() & 1)

    def output(self, on, settle_s=0.0):
        """Switch the output on or off; wait settle_s afterwards (boards boot, rails settle)."""
        self.s.write(bytes([EN_STATE, 1 if on else 0, END]))
        time.sleep(max(0.05, settle_s))

    def on(self, settle_s=2.0):
        self.output(True, settle_s)

    def off(self, settle_s=0.3):
        self.output(False, settle_s)

    def set(self, gid, volts, amps):
        """Change a group's voltage and current limit (not saved by this module)."""
        mv, ma = int(round(volts * 1000)), int(round(amps * 1000))
        if not (1000 <= mv <= 20000 and 50 <= ma <= 3000):
            raise ValueError("the supply takes 1-20 V and 0.05-3 A")
        self.s.write(bytes([OUT_DATA, gid, mv & 0xFF, mv >> 8, ma & 0xFF, ma >> 8, END]))
        time.sleep(0.05)


def status(p):
    g = p.group()
    st = p.state()
    print("supply:  ", p.who_am_i(), "on", p.port)
    print("input:    state %d, %.2f V, PD request %.1f V" % p.input())
    print("group:   ", g, "setpoint %.2f V, limit %.2f A" % p.setpoint(g))
    print("output:  ", "ON" if st & 1 else "off", "(current limit reached)" if st & 2 else "",
          "- measured %.3f V, %.3f A" % p.live())


def main():
    ap = argparse.ArgumentParser(description="WeAct PD Power Mini bench supply: status, on, off, set V A")
    ap.add_argument("action", nargs="?", default="status", choices=["status", "on", "off", "set"])
    ap.add_argument("values", nargs="*", type=float, help="for set: volts amps")
    ap.add_argument("--port", help="COM port (default: found by USB VID/PID)")
    a = ap.parse_args()
    try:
        p = Psu(a.port)
    except IOError as e:
        sys.exit(str(e))
    if a.action == "on":
        p.on()
    elif a.action == "off":
        p.off()
    elif a.action == "set":
        if len(a.values) != 2:
            sys.exit("usage: psu.py set VOLTS AMPS")
        p.set(p.group(), a.values[0], a.values[1])
    status(p)


if __name__ == "__main__":
    main()
