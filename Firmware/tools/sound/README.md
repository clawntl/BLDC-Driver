# Motor music

Play tunes and MIDI files through the motors. Each board plays one note at a time, so each motor is one voice: a two-wheeled robot plays a melody and a bass line. The notes go over CAN with `CMD_SOUND` (firmware 1.13, protocol 12). One 8-byte frame per note is sent when the note starts, and the board ends the note itself. On boards with RGB LEDs (MiniFOC Mk2) the LEDs light with each note, in a colour from its pitch. How the board makes the sound is described in the [firmware guide](../../../docs/firmware.md#sound-firmware-113). The frame format is in the [CAN protocol](../../../docs/can-protocol.md#sound-cmd_sound-protocol-12).

| File | Purpose |
|---|---|
| `music_gui.py` | A window: open a MIDI file or a tune, choose what each motor plays, play / pause / stop / seek, with a piano roll |
| `play_notes.py` | The same from the command line |
| `music.py` | Reading tunes and MIDI files, splitting them into voices; the built-in tunes |
| `player.py` | The CAN side (`Boards`) and the playback engine (`Player`: play, pause, seek), used by both |

Requirements:
- Python 3.8+. The GUI uses tkinter, which comes with Python on Windows and macOS.
- Boards on firmware 1.13 or later, built with sound (the default).
- The CAN adapter: one with the [CANable 2.5 firmware](https://github.com/clawntl/CANable-2.5-firmware-Slcan-and-Candlelight), such as the WeAct USB2CANFD. Its Python classes are bundled in `../archive/can_test/elmue`, so no packages are needed. Any [python-can](https://python-can.readthedocs.io) interface also works (`--backend python-can --interface … --channel …`).

**Close CAN Bench first:** only one program can hold the adapter.

## Before playing

- **FOC must be running** on each board: use **Start FOC** in the window or `--start` on the command line. The wheels don't turn from the notes, but lift them anyway, because Start FOC may align the sensor.
- **Volume and axis:** the default, q axis at 30 %, was the best on the SBR Mk2.
  - The q axis is louder: a tiny torque shakes the whole wheel. At 100 % it vibrated far too much.
  - The d axis is quieter (only the windings sound) and makes no torque. It's the choice while the robot balances, if the IMU picks up the vibration.
- **Heat:** long loud tunes warm the motors.
- **Lights:** on by default. The colour follows the pitch (C red, D yellow, E green, F♯ cyan, G♯ blue, A♯ magenta), flashes as each note starts and fades as it ends; the LEDs show the status again a second after the music stops. See [RGB LEDs and music](../../../docs/firmware.md#rgb-leds-and-music-firmware-113).

## The window: `music_gui.py`

```bash
python music_gui.py              # opens with Ode to Joy
python music_gui.py song.mid
python music_gui.py --fake       # no adapter: try the window
```

1. **Open MIDI / tune…** or pick a **Built-in** tune. The **Parts** list shows each MIDI channel with its instrument family, track name, note count and range. Drums (channel 10) start unticked.
2. **What each motor plays:** for each node, either:
   - **Top voice** / **2nd voice** / …: the ticked parts are split into one-note voices, and at each moment the highest notes take the first voices. So the top voice carries the melody and the 2nd voice the line under it.
   - **a single part:** that channel on its own, its highest note where its notes overlap;
   - **Off.**
3. **Nodes:** the node IDs, e.g. `1 2`, one row each.
4. **Connect**, then **Start FOC**, then **▶ Play** (or Space). You can also:
   - drag the slider or click the piano roll to jump;
   - change the volume, wave and axis while it plays (they apply from the next note);
   - untick **RGB LEDs light with the notes** to leave the LEDs showing the status.
   - change **Transpose** (semitones) or **Speed**; it keeps its place in the music.
5. **Lights only:** set the volume to 0. The LEDs play the music without a sound, and FOC needn't be started.
6. Problems show in the status bar, for example "node 1: FOC not running (Start FOC first)". Playback then pauses.

## The command line: `play_notes.py`

```bash
python play_notes.py --list                    # built-in tunes
python play_notes.py ode --start               # Start FOC on nodes 1 and 2, then play
python play_notes.py song.mid                  # top voices of all channels except drums
python play_notes.py song.mid --channels 1 4   # only these MIDI channels
python play_notes.py tune.txt --nodes 2        # a text tune on one board
python play_notes.py --tone 440 --duration 1   # one note on every node
```

| Option | Default | Meaning |
|---|---|---|
| `--nodes` | `1 2` | Node IDs, one voice each (voice 1 = the top voice) |
| `--volume` | 30 | 0–100 %. 0 = lights only: no sound, no FOC needed |
| `--no-lights` | off | Leave the RGB LEDs showing the status (by default they light with the notes) |
| `--axis` | `q` | `q`: louder (the wheel shakes); `d`: quieter, no torque |
| `--wave` | `square` | `square` (louder, buzzy) or `sine` (softer) |
| `--transpose` | 0 | Semitones up or down. Notes outside 20–5000 Hz are moved by octaves |
| `--speed` | 1 | Tempo factor |
| `--channels` | all but 10 | MIDI channels to use (1–16) |
| `--gap` | 0.02 | Silence before each next note, s, so repeated notes are heard as separate notes |
| `--start` | off | Send Start FOC first |
| `--fake` | off | No adapter: pretend, to try the options |
| `--backend`, `--device`, `--interface`, `--channel`, `--fd`, … | Candlelight, classic 1 Mbit/s | Adapter, as in the archived test tool |

Exit code: 0 played; 1 a board didn't answer, has no sound, or refused a note (the reason is printed); 2 bad arguments.

## Text tunes

```text
# Ode to Joy, first line
tempo 132
voice E5 E5 F5 G5  G5 F5 E5 D5  C5 C5 D5 E5  E5:1.5 D5:0.5 D5:2
voice C4:4 G3:4 C4:4 G3:4
```

- **`tempo <beats per minute>`:** applies to the whole tune. The default is 120.
- **`voice`:** starts a voice. Its notes may continue on the following lines. Each voice goes to one motor, in order.
- **A note:** `NAME[#|b]OCTAVE[:BEATS]`, e.g. `C4` (middle C, 262 Hz), `F#5`, `Bb3:2`. `R` is a rest. Beats default to 1, and fractions work (`:0.5`, `:1.5`).
- **Comments:** `#` at the start of a line, or after a space.

## Programs: `music.py` and `player.py`

```python
import music, player
parts = music.read_midi("song.mid")            # [Part(key=channel, label, notes)]
voices, dropped = music.split_voices([n for p in parts if p.key != 10 for n in p.notes], 2)
bus = player.open_adapter()                    # or player.FakeBus()
boards = player.Boards(bus, [1, 2])
for n in boards.nodes:
    boards.start_foc(n)
p = player.Player(boards)
p.volume, p.wave = 30, player.wave_byte("square", "q")   # lights=False: LEDs keep the status
p.load({1: voices[0], 2: voices[1]})
p.play()        # p.pause(), p.seek(12.5), p.stop(), p.position(), p.duration
```

A note is `(start s, length s, MIDI note number or None)`. `Boards.note(node, hz, seconds, volume, wave)` sends one note directly.
