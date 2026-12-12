"""Sending notes to the boards (CMD_SOUND) and playing tunes with play / pause / seek.

Used by play_notes.py (command line) and music_gui.py. See README.md.
"""
import os
import struct
import sys
import threading
import time

from music import midi_hz

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "archive", "can_test"))
import cantest  # noqa: E402  (adapter backends: Candlelight (CANable 2.5 firmware), python-can)

COMMAND_ID_BASE, TELEMETRY_ID_BASE = 0x020, 0x100
CMD_START_FOC, CMD_GET_INFO, CMD_GET_BOARD_INFO, CMD_SOUND, CMD_NACK = 0x10, 0x20, 0x27, 0x2C, 0xFE
SOUND_STOP, SOUND_NOTE = 0, 1
WAVES = {"square": 0x01, "sine": 0x00}
Q_AXIS = 0x10                                   # added to the wave byte (SOUND_Q_AXIS)
LIGHTS = 0x20                                   # added to the wave byte (SOUND_LIGHTS): the RGB LEDs show the notes
CAP_SOUND = 1 << 4
STATUS_TEXT = {0: "OK", 1: "unknown", 2: "bad value", 5: "FOC not running (Start FOC first, or volume 0 for lights only)",
               6: "busy (anti-cogging calibration)"}
MAX_NOTE_S = 65.535


def wave_byte(wave, axis, lights=True):
    return WAVES[wave] | (Q_AXIS if axis == "q" else 0) | (LIGHTS if lights else 0)


# ---------------------------------------------------------------- the adapter
def open_adapter(backend="elmue", device=0, interface="slcan", channel=None, fd=False):
    """Opens the CAN adapter at the boards' bit rate (1 Mbit/s; CAN FD 5 Mbit/s data)."""
    class A:
        pass
    a = A()
    a.backend, a.device, a.interface, a.channel = backend, device, interface, channel
    a.bitrate, a.sample_point, a.fd = cantest.DRIVER_BITRATE, cantest.DRIVER_SAMPLE_POINT, fd
    a.data_bitrate, a.data_sample_point = 5_000_000, 75.0
    return cantest.open_bus(a, cantest.settings_from_args(a))


class FakeBus:
    """No adapter: answers like two boards with sound, for trying the player."""

    def __init__(self):
        self.out = []
        self.lock = threading.Lock()
        self.sent = 0

    def send(self, can_id, data):
        node = can_id - COMMAND_ID_BASE
        cmd = data[0]
        with self.lock:
            self.sent += 1
            if cmd == CMD_GET_INFO:
                self.out.append((TELEMETRY_ID_BASE + node, bytes([CMD_GET_INFO, 12, 1, 13, 0, 99, 1, 0])))
            elif cmd == CMD_GET_BOARD_INFO:
                self.out.append((TELEMETRY_ID_BASE + node, bytes([CMD_GET_BOARD_INFO, 0, 0, 0, 0, 0x1F, 0, 2])))
            elif cmd == CMD_START_FOC:
                self.out.append((TELEMETRY_ID_BASE + node, bytes([CMD_START_FOC]) + struct.pack(">f", 1.0)))
            elif cmd == CMD_SOUND:
                self.out.append((TELEMETRY_ID_BASE + node, bytes([CMD_SOUND, data[1], 0])))

    def recv(self, timeout_s):
        with self.lock:
            if self.out:
                return self.out.pop(0)
        time.sleep(timeout_s)
        return None

    def close(self):
        pass


# ---------------------------------------------------------------- the boards
class Boards:
    """Command / reply traffic with the boards. A thread keeps reading the
    adapter: with FOC running every board sends ~200 frames/s of telemetry,
    and an adapter that isn't read overflows its USB buffer."""

    def __init__(self, bus, nodes):
        self.bus, self.nodes = bus, list(nodes)
        self.errors = {}
        self.replies = []                 # (node, data) of command replies, oldest first
        self.lock = threading.Lock()
        self.send_lock = threading.Lock()
        self.running = True
        self.failure = None
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def _reader(self):
        while self.running:
            try:
                r = self.bus.recv(0.01)
            except Exception as e:        # adapter gone or overflowed: reported to the caller
                self.failure = e
                return
            if r is None:
                continue
            cid, data = r
            node = cid - TELEMETRY_ID_BASE
            if not 1 <= node <= 15 or not data or data[0] in (0x02, 0x03):   # velocity / heartbeat
                continue
            if data[0] == CMD_SOUND and len(data) >= 3 and data[2] != 0:
                self.errors.setdefault(node, STATUS_TEXT.get(data[2], f"status {data[2]}"))
            if data[0] == CMD_NACK and len(data) >= 2 and data[1] == CMD_SOUND:
                self.errors.setdefault(node, "this firmware has no sound (needs 1.13+, built with SOUND)")
            with self.lock:
                self.replies.append((node, data))
                del self.replies[:-50]

    def close(self):
        self.running = False
        self.thread.join(1.0)

    def check(self):
        if self.failure:
            raise RuntimeError(f"CAN adapter: {self.failure}")

    def send(self, node, data):
        self.check()
        with self.send_lock:
            self.bus.send(COMMAND_ID_BASE + node, bytes(data))

    def note(self, node, hz, seconds, volume, wave):
        tenths = 0 if hz is None else int(round(hz * 10))
        ms = max(1, min(65535, int(round(seconds * 1000))))
        self.send(node, [CMD_SOUND, SOUND_NOTE, tenths >> 8, tenths & 0xFF, ms >> 8, ms & 0xFF, volume, wave])

    def stop(self, nodes=None):
        for n in nodes or self.nodes:
            self.send(n, [CMD_SOUND, SOUND_STOP])

    def request(self, node, data, reply_cmd, timeout):
        with self.lock:
            self.replies = [r for r in self.replies if r[0] != node]
        self.send(node, data)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                for n, r in self.replies:
                    if n == node and r[0] in (reply_cmd, CMD_NACK):
                        return r
            time.sleep(0.005)
        self.check()
        return None

    def info(self, node):
        """'firmware 1.13.0, protocol 12' and whether it has sound; (None, False) if no reply."""
        r = self.request(node, [CMD_GET_INFO], CMD_GET_INFO, 0.5)
        if r is None or r[0] != CMD_GET_INFO or len(r) < 5:
            return None, False
        page = self.request(node, [CMD_GET_BOARD_INFO, 0], CMD_GET_BOARD_INFO, 0.5)
        caps = struct.unpack(">I", page[2:6])[0] if page and page[0] == CMD_GET_BOARD_INFO and len(page) >= 6 else 0
        return f"firmware {r[2]}.{r[3]}.{r[4]}, protocol {r[1]}", bool(caps & CAP_SOUND)

    def start_foc(self, node):
        """True if the board started FOC (or was running)."""
        r = self.request(node, [CMD_START_FOC], CMD_START_FOC, 10.0)
        return r is not None and r[0] == CMD_START_FOC and len(r) >= 5 and struct.unpack(">f", r[1:5])[0] == 1.0


# ---------------------------------------------------------------- playback
class Player:
    """Plays voices (one per node) with play / pause / stop / seek. Each note
    goes out on CAN when it starts; the board ends it after its length.
    volume and wave are read at each note, so changes apply as it plays."""

    def __init__(self, boards, on_end=None):
        self.boards = boards
        self.on_end = on_end
        self.events = []          # (start s, node, Hz or None, length s), by start
        self.duration = 0.0
        self.volume, self.wave = 30, wave_byte("square", "q")
        self.gap = 0.02           # s of silence before the next note
        self._pos = 0.0           # position while stopped / paused
        self._t0 = None           # perf_counter() at position 0 while playing
        self._stop = threading.Event()
        self._thread = None
        self.error = None         # an exception that stopped the playback

    # ---- the tune
    def load(self, voices_by_node):
        """voices_by_node: {node: [(start s, length s, MIDI note or None), ...]}."""
        playing = self.playing
        pos = self.position()
        self.pause()
        ev = []
        for node, notes in voices_by_node.items():
            for s, ln, m in notes:
                if m is not None and ln > 0:
                    ev.append((s, node, midi_hz(m), ln))
        ev.sort(key=lambda e: e[0])
        self.events = ev
        self.duration = max((e[0] + e[3] for e in ev), default=0.0)
        self._pos = min(pos, self.duration)
        if playing:
            self.play()

    # ---- transport
    @property
    def playing(self):
        return self._thread is not None and self._thread.is_alive()

    def position(self):
        if self._t0 is not None and self.playing:
            return min(self.duration, time.perf_counter() - self._t0)
        return self._pos

    def play(self):
        if self.playing or not self.events:
            return
        if self._pos >= self.duration:
            self._pos = 0.0
        self._stop.clear()
        self.error = None
        self._thread = threading.Thread(target=self._run, args=(self._pos,), daemon=True)
        self._thread.start()

    def pause(self):
        if not self.playing:
            return
        self._pos = self.position()
        self._stop.set()
        self._thread.join(1.0)
        self._thread = None
        self._t0 = None
        self._silence()

    def stop(self):
        self.pause()
        self._pos = 0.0

    def seek(self, seconds):
        playing = self.playing
        self.pause()
        self._pos = max(0.0, min(self.duration, seconds))
        if playing:
            self.play()

    def _silence(self):
        try:
            self.boards.stop()
        except Exception:
            pass

    def _run(self, start):
        t0 = time.perf_counter() + 0.05 - start
        self._t0 = t0
        try:
            # Notes already sounding at the start position: their remaining part.
            for s, node, hz, ln in self.events:
                if s < start < s + ln - 0.05:
                    self.boards.note(node, hz, min(MAX_NOTE_S, s + ln - start - self.gap), self.volume, self.wave)
            for s, node, hz, ln in self.events:
                if s < start:
                    continue
                while True:
                    left = t0 + s - time.perf_counter()
                    if left <= 0:
                        break
                    if self._stop.wait(min(left, 0.01) if left > 0.003 else 0):
                        return
                    if left <= 0.003:
                        while t0 + s > time.perf_counter():
                            pass
                        break
                self.boards.note(node, hz, min(MAX_NOTE_S, max(0.02, ln - self.gap)), self.volume, self.wave)
            while time.perf_counter() < t0 + self.duration:
                if self._stop.wait(0.01):
                    return
            self._pos = self.duration
            self._t0 = None
            if self.on_end:
                self.on_end()
        except Exception as e:
            self.error = e
            self._t0 = None
            if self.on_end:
                self.on_end()
