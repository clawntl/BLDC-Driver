#!/usr/bin/env python3
"""Play music through the motors: notes sent over CAN (CMD_SOUND, firmware 1.13+).

Each board plays one note at a time, so each motor is one voice: with two
boards a tune can have a melody and a bass line. The notes go out over CAN as
they start (one 8-byte frame per note). See README.md next to this file; for
a window with play / pause / seek, use music_gui.py.

  python play_notes.py --list                         built-in tunes
  python play_notes.py ode --start                    Ode to Joy on nodes 1 and 2 (starts FOC first)
  python play_notes.py twinkle --nodes 2 --volume 50
  python play_notes.py song.mid --start               a MIDI file: its top voices, one per node
  python play_notes.py song.mid --channels 1 2        only these MIDI channels
  python play_notes.py tune.txt                       a text tune (format in README.md)
  python play_notes.py --tone 440 --duration 1        one note (Hz, s)
  python play_notes.py ode --volume 0                 lights only: no sound, no FOC needed

The RGB LEDs (MiniFOC Mk2) light with each note, its colour from the pitch
(--no-lights: they keep showing the status). FOC must be running on the boards
for sound (--start sends Start FOC first). The wheels don't turn, but lift them
anyway: Start FOC may align the sensor.

Adapter: the CANable 2.5 firmware's Candlelight interface (e.g. WeAct USB2CANFD,
default), or any python-can interface (--backend python-can --interface ...
--channel ...). Close CAN Bench first: only one program can hold the adapter.
Exit code: 0 played, 1 a board refused or didn't answer, 2 bad arguments.
"""
import argparse
import math
import os
import sys
import time

import music
import player


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("tune", nargs="?", help="built-in tune name, a .txt tune or a .mid file")
    ap.add_argument("--list", action="store_true", help="list the built-in tunes")
    ap.add_argument("--nodes", type=int, nargs="+", default=[1, 2], help="node IDs, one voice each (default 1 2)")
    ap.add_argument("--volume", type=int, default=30, help="0-100 %% (default 30; 0 = lights only, no FOC needed)")
    ap.add_argument("--wave", choices=list(player.WAVES), default="square", help="square (louder, default) or sine (softer)")
    ap.add_argument("--axis", choices=["q", "d"], default="q",
                    help="q: a tiny torque shakes the whole wheel (louder, default); d: only the windings buzz (quieter, no torque)")
    ap.add_argument("--no-lights", action="store_true",
                    help="leave the RGB LEDs showing the status (default: they light with the notes)")
    ap.add_argument("--transpose", type=int, default=0, help="semitones up (+) or down (-)")
    ap.add_argument("--speed", type=float, default=1.0, help="tempo factor (2 = twice as fast)")
    ap.add_argument("--channels", type=int, nargs="+", help="MIDI: only these channels (1-16); default all but drums (10)")
    ap.add_argument("--gap", type=float, default=0.02, help="silence before each next note, s (default 0.02)")
    ap.add_argument("--tone", type=float, help="play one note of this frequency (Hz) instead of a tune")
    ap.add_argument("--duration", type=float, default=1.0, help="--tone: length in s (default 1)")
    ap.add_argument("--start", action="store_true", help="send Start FOC to the nodes first")
    ap.add_argument("--fake", action="store_true", help="no adapter: pretend (to try the options)")
    player.cantest.add_bus_args(ap, player.HERE)
    a = ap.parse_args()

    if a.list:
        for k, (desc, _) in music.TUNES.items():
            print(f"  {k:10s} {desc}")
        return 0
    if not 0 <= a.volume <= 100:
        ap.error("--volume must be 0-100")
    if a.tone is None and not a.tune:
        ap.error("give a tune (see --list), a file, or --tone HZ")

    if a.tone is not None:
        if not music.FREQ_MIN <= a.tone <= music.FREQ_MAX:
            ap.error(f"--tone must be {music.FREQ_MIN:.0f}-{music.FREQ_MAX:.0f} Hz")
        m = 69 + 12 * math.log2(a.tone / 440.0)
        voices = [[(0.0, a.duration, m)] for _ in a.nodes]
        gap = 0.0
    else:
        if a.tune in music.TUNES:
            voices = music.parse_text_tune(music.TUNES[a.tune][1])
        elif a.tune.lower().endswith((".mid", ".midi")):
            parts = music.read_midi(a.tune)
            chosen = [p for p in parts if (p.key in a.channels if a.channels else p.key != 10)]
            notes = [n for p in chosen for n in p.notes]
            voices, dropped = music.split_voices(notes, len(a.nodes))
            if dropped:
                print(f"{dropped} notes left out (more notes at once than nodes)")
        elif os.path.isfile(a.tune):
            voices = music.parse_text_tune(open(a.tune, encoding="utf-8").read())
        else:
            ap.error(f"no built-in tune or file {a.tune!r} (see --list)")
        voices = [[(s / a.speed, ln / a.speed, music.fit_note(m, a.transpose)) for s, ln, m in v] for v in voices]
        gap = a.gap
        if len(voices) > len(a.nodes):
            print(f"the tune has {len(voices)} voices; playing the first {len(a.nodes)} (one per node)")

    nodes = a.nodes[:len(voices)]
    bus = player.FakeBus() if a.fake else player.cantest.open_bus(a, player.cantest.settings_from_args(a))
    boards = player.Boards(bus, nodes)
    p = player.Player(boards)
    p.volume, p.wave, p.gap = a.volume, player.wave_byte(a.wave, a.axis, not a.no_lights), gap
    try:
        for n in nodes:
            text, sound = boards.info(n)
            print(f"node {n}: {text or 'no reply (powered, on the bus, right node ID?)'}"
                  f"{'' if sound or not text else ' - NO SOUND (needs 1.13+)'}")
            if not sound:
                return 1
        if a.start:
            for n in nodes:
                ok = boards.start_foc(n)
                print(f"node {n}: Start FOC {'OK' if ok else 'failed'}")
                if not ok:
                    return 1
        p.load(dict(zip(nodes, voices)))
        print(f"playing {len(p.events)} notes, {p.duration:.1f} s (Ctrl+C stops)")
        p.play()
        while p.playing:
            boards.check()
            time.sleep(0.05)
    except KeyboardInterrupt:
        print("stopped")
    finally:
        p.pause()
        try:
            boards.stop()
            time.sleep(0.05)
        finally:
            boards.close()
            bus.close()
    for n, why in boards.errors.items():
        print(f"node {n}: {why}")
    return 1 if boards.errors else 0


if __name__ == "__main__":
    sys.exit(main())
