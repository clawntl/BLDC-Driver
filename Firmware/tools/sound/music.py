"""Tunes for the motors: the text format, MIDI files and splitting into voices.

A note here is (start s, length s, MIDI note number or None for a rest).
A voice is a list of notes that never overlap: one board plays one voice.
"""
import struct

FREQ_MIN, FREQ_MAX = 20.0, 5000.0      # what the firmware plays (sound.h)

# ---------------------------------------------------------------- built-in tunes
# Text format (see README.md): "tempo <bpm>", then one "voice" line per voice
# with notes NAME[OCTAVE][:BEATS] (C4 = middle C, # or b for sharp / flat,
# R = rest, beats default 1). All public domain, or written for this.
TUNES = {
    "ode": ("Ode to Joy (Beethoven), melody and bass", """
tempo 132
voice E5 E5 F5 G5  G5 F5 E5 D5  C5 C5 D5 E5  E5:1.5 D5:0.5 D5:2
      E5 E5 F5 G5  G5 F5 E5 D5  C5 C5 D5 E5  D5:1.5 C5:0.5 C5:2
      D5 D5 E5 C5  D5 E5:0.5 F5:0.5 E5 C5  D5 E5:0.5 F5:0.5 E5 D5  C5 D5 G4:2
      E5 E5 F5 G5  G5 F5 E5 D5  C5 C5 D5 E5  D5:1.5 C5:0.5 C5:2
voice C4:4 G3:4 C4:4 G3:4  C4:4 G3:4 C4:4 G3:2 C4:2
      G3:4 G3:2 C4:2 G3:4 C4:2 G3:2
      C4:4 G3:4 C4:4 G3:2 C4:2
"""),
    "twinkle": ("Twinkle Twinkle Little Star, melody and bass", """
tempo 110
voice C5 C5 G5 G5 A5 A5 G5:2  F5 F5 E5 E5 D5 D5 C5:2
      G5 G5 F5 F5 E5 E5 D5:2  G5 G5 F5 F5 E5 E5 D5:2
      C5 C5 G5 G5 A5 A5 G5:2  F5 F5 E5 E5 D5 D5 C5:2
voice C4:2 E4:2 F4:2 E4:2  D4:2 C4:2 G3:2 C4:2
      E4:2 D4:2 C4:2 G3:2  E4:2 D4:2 C4:2 G3:2
      C4:2 E4:2 F4:2 E4:2  D4:2 C4:2 G3:2 C4:2
"""),
    "scale": ("C major scale up and down", """
tempo 200
voice C5 D5 E5 F5 G5 A5 B5 C6:2 B5 A5 G5 F5 E5 D5 C5:2
"""),
    "startup": ("Short start-up jingle", """
tempo 240
voice C5 E5 G5 C6:3
voice C4 G4 E5 G5:3
"""),
}

NOTE_INDEX = {"C": 0, "D": 2, "E": 4, "F": 5, "G": 7, "A": 9, "B": 11}
NOTE_NAMES = ["C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"]

# General MIDI instrument families (program number // 8).
GM_FAMILIES = ["Piano", "Chromatic percussion", "Organ", "Guitar", "Bass", "Strings", "Ensemble", "Brass",
               "Reed", "Pipe", "Synth lead", "Synth pad", "Synth effects", "Ethnic", "Percussive", "Sound effects"]


def midi_hz(m):
    return 440.0 * 2 ** ((m - 69) / 12)


def note_name(m):
    return f"{NOTE_NAMES[m % 12]}{m // 12 - 1}"


def note_midi(name):
    """'C#4' -> MIDI note number (C4 = 60); 'R' -> None."""
    n = name.strip()
    if n.upper() == "R":
        return None
    i = NOTE_INDEX.get(n[0].upper())
    if i is None:
        raise ValueError(f"bad note {name!r}")
    rest = n[1:]
    while rest[:1] in ("#", "b"):
        i += 1 if rest[0] == "#" else -1
        rest = rest[1:]
    if not rest.lstrip("-").isdigit():
        raise ValueError(f"bad note {name!r} (octave missing?)")
    return 12 * (int(rest) + 1) + i


def parse_text_tune(text):
    """Text tune -> list of voices."""
    tempo = 120.0
    voices = []
    for raw in text.splitlines():
        # '#' starts a comment at the start of a line or after a space ('C#4' is a note)
        line = raw.strip()
        if line.startswith("#") or not line:
            continue
        line = line.split(" #", 1)[0]
        words = line.split()
        if words[0].lower() == "tempo":
            tempo = float(words[1])
            continue
        if words[0].lower() == "voice":
            voices.append([])
            words = words[1:]
        if not voices:
            raise ValueError("notes before the first 'voice' line")
        for w in words:
            name, _, beats = w.partition(":")
            voices[-1].append((note_midi(name), float(beats) if beats else 1.0))
    beat = 60.0 / tempo
    out = []
    for v in voices:
        t, notes = 0.0, []
        for m, b in v:
            notes.append((t, b * beat, m))
            t += b * beat
        out.append(notes)
    return out


# ---------------------------------------------------------------- MIDI files
class Part:
    """The notes of one MIDI channel (or one voice of a text tune)."""

    def __init__(self, key, label, notes):
        self.key, self.label, self.notes = key, label, notes

    def __repr__(self):
        return f"Part({self.key!r}, {self.label!r}, {len(self.notes)} notes)"


def _varlen(d, i):
    v = 0
    while True:
        b = d[i]
        i += 1
        v = (v << 7) | (b & 0x7F)
        if not b & 0x80:
            return v, i


def read_midi(path):
    """Standard MIDI file -> list of Parts, one per channel that has notes, in
    channel order. Labels give the channel, its instrument family and the name
    of the track it came from. Channel 10 is the drum kit (no pitches to play)."""
    d = open(path, "rb").read()
    if d[:4] != b"MThd":
        raise ValueError("not a MIDI file")
    hlen, fmt, ntrk, div = struct.unpack(">IHHH", d[4:14])
    if div & 0x8000:
        raise ValueError("SMPTE-timed MIDI files are not supported")
    i = 8 + hlen
    events, tempos = [], [(0, 500000)]          # tempo in us per quarter note
    programs, track_of = {}, {}
    for trk in range(ntrk):
        if d[i:i + 4] != b"MTrk":
            raise ValueError("bad track header")
        ln = struct.unpack(">I", d[i + 4:i + 8])[0]
        j, end, tick, status, name = i + 8, i + 8 + ln, 0, 0, ""
        while j < end:
            dt, j = _varlen(d, j)
            tick += dt
            b = d[j]
            if b == 0xFF:
                typ = d[j + 1]
                ml, j = _varlen(d, j + 2)
                if typ == 0x51 and ml == 3:
                    tempos.append((tick, int.from_bytes(d[j:j + 3], "big")))
                elif typ == 0x03:
                    name = d[j:j + ml].decode("latin-1").strip()
                j += ml
                continue
            if b in (0xF0, 0xF7):
                ml, j = _varlen(d, j + 1)
                j += ml
                continue
            if b & 0x80:
                status = b
                j += 1
            hi, ch = status & 0xF0, status & 0x0F
            n = 1 if hi in (0xC0, 0xD0) else 2
            a = d[j:j + n]
            j += n
            if hi == 0xC0:
                programs.setdefault(ch, a[0])
            elif hi in (0x80, 0x90):
                events.append((tick, ch, a[0], hi == 0x90 and a[1] > 0))
                if name:
                    track_of.setdefault(ch, name)
        i = end
    tempos.sort(key=lambda x: x[0])     # stable: the default stays before a tempo at tick 0

    def seconds(tick):
        t, last_tick, us = 0.0, 0, 500000
        for tt, tempo in tempos:
            if tt > tick:
                break
            t += (tt - last_tick) * us / div / 1e6
            last_tick, us = tt, tempo
        return t + (tick - last_tick) * us / div / 1e6

    events.sort(key=lambda e: (e[0], e[3]))          # offs before ons at the same tick
    open_notes, by_channel = {}, {}
    for tick, ch, note, on in events:
        key = (ch, note)
        if on:
            open_notes.setdefault(key, []).append(tick)
        elif open_notes.get(key):
            start = open_notes[key].pop(0)
            s = seconds(start)
            by_channel.setdefault(ch, []).append((s, seconds(tick) - s, note))
    parts = []
    for ch in sorted(by_channel):
        notes = sorted(by_channel[ch])
        if ch == 9:
            what = "Drums"
        else:
            what = GM_FAMILIES[programs.get(ch, 0) // 8]
        label = f"Ch {ch + 1}: {what}"
        if track_of.get(ch):
            label += f" ({track_of[ch]})"
        lo, hi = min(n[2] for n in notes), max(n[2] for n in notes)
        label += f", {len(notes)} notes, {note_name(lo)}-{note_name(hi)}"
        parts.append(Part(ch + 1, label, notes))
    return parts


def parts_from_text(text):
    return [Part(i + 1, f"Voice {i + 1}, {sum(1 for n in v if n[2] is not None)} notes", v)
            for i, v in enumerate(parse_text_tune(text))]


def split_voices(notes, count):
    """Polyphonic notes -> `count` monophonic voices: at each start the highest
    notes take the free voices (voice 0 first), so voice 0 carries the melody.
    Returns (voices, number of notes left out)."""
    voices = [[] for _ in range(count)]
    busy_until = [0.0] * count
    dropped = 0
    for s, ln, m in sorted((n for n in notes if n[2] is not None), key=lambda n: (round(n[0], 4), -n[2])):
        free = [v for v in range(count) if busy_until[v] <= s + 0.005]
        if not free:
            dropped += 1
            continue
        v = free[0]
        voices[v].append((s, ln, m))
        busy_until[v] = s + ln
    return voices, dropped


def monophonic(notes):
    """One voice from any notes: the highest note wins where they overlap."""
    return split_voices(notes, 1)[0][0]


def fit_note(m, transpose=0):
    """Transposes, then moves a note outside 20-5000 Hz into range by octaves."""
    if m is None:
        return None
    m += transpose
    while midi_hz(m) > FREQ_MAX:
        m -= 12
    while midi_hz(m) < FREQ_MIN:
        m += 12
    return m
