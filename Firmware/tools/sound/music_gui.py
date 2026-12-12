#!/usr/bin/env python3
"""Music player for the motors: open a MIDI file (or a text tune), choose which
part each motor plays, and play / pause / seek. Notes go over CAN (CMD_SOUND,
firmware 1.13+). See README.md.

  python music_gui.py [file.mid] [--fake]

--fake: no adapter, to try the window. Close CAN Bench before connecting:
only one program can hold the adapter.
"""
import argparse
import os
import sys
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import music
import player

NODE_COLORS = ["#268bd2", "#d33682", "#859900", "#cb4b16", "#6c71c4", "#2aa198"]
AUTO = ["Top voice", "2nd voice", "3rd voice", "4th voice", "5th voice", "6th voice"]
OFF = "Off"


def fmt_time(s):
    return f"{int(s // 60)}:{int(s % 60):02d}"


class App:
    def __init__(self, root, path=None, fake=False):
        self.root = root
        root.title("Motor music")
        root.minsize(820, 560)
        self.parts = []            # music.Part
        self.part_vars = []        # BooleanVar per part: used by the "voice" choices
        self.node_rows = []        # (node, StringVar of its source)
        self.bus = self.boards = None
        self.speed_used = 1.0
        self.dragging = False
        self.player = player.Player(None, on_end=lambda: None)

        self._build(fake)
        self._set_nodes()
        if path:
            self.open_path(path)
        else:
            self.load_builtin("ode")
        root.protocol("WM_DELETE_WINDOW", self.quit)
        root.bind("<space>", lambda e: self.toggle_play())
        self.tick()

    # ------------------------------------------------------------ layout
    def _build(self, fake):
        pad = {"padx": 6, "pady": 3}
        top = ttk.Frame(self.root)
        top.pack(fill="x", **pad)
        ttk.Button(top, text="Open MIDI / tune…", command=self.open_dialog).pack(side="left")
        ttk.Label(top, text="  Built-in:").pack(side="left")
        self.builtin = ttk.Combobox(top, values=list(music.TUNES), width=10, state="readonly")
        self.builtin.pack(side="left")
        self.builtin.bind("<<ComboboxSelected>>", lambda e: self.load_builtin(self.builtin.get()))
        self.title_var = tk.StringVar()
        ttk.Label(top, textvariable=self.title_var, font=("", 10, "bold")).pack(side="left", padx=10)

        conn = ttk.Frame(self.root)
        conn.pack(fill="x", **pad)
        ttk.Label(conn, text="Nodes:").pack(side="left")
        self.nodes_var = tk.StringVar(value="1 2")
        e = ttk.Entry(conn, textvariable=self.nodes_var, width=8)
        e.pack(side="left")
        e.bind("<Return>", lambda ev: self._set_nodes())
        e.bind("<FocusOut>", lambda ev: self._set_nodes())
        self.fake_var = tk.BooleanVar(value=fake)
        ttk.Checkbutton(conn, text="No adapter (try only)", variable=self.fake_var).pack(side="left", padx=8)
        self.connect_btn = ttk.Button(conn, text="Connect", command=self.toggle_connect)
        self.connect_btn.pack(side="left")
        self.start_btn = ttk.Button(conn, text="Start FOC", command=self.start_foc, state="disabled")
        self.start_btn.pack(side="left", padx=4)
        self.conn_var = tk.StringVar(value="not connected")
        ttk.Label(conn, textvariable=self.conn_var).pack(side="left", padx=8)

        mid = ttk.Frame(self.root)
        mid.pack(fill="x", **pad)
        self.parts_frame = ttk.LabelFrame(mid, text="Parts (used by the voice choices)")
        self.parts_frame.pack(side="left", fill="both", expand=True)
        self.nodes_frame = ttk.LabelFrame(mid, text="What each motor plays")
        self.nodes_frame.pack(side="left", fill="both", padx=(6, 0))

        snd = ttk.LabelFrame(self.root, text="Sound")
        snd.pack(fill="x", **pad)
        self.axis_var = tk.StringVar(value="q")
        self.wave_var = tk.StringVar(value="square")
        ttk.Label(snd, text="Axis:").grid(row=0, column=0, sticky="w")
        ttk.Radiobutton(snd, text="q (louder: the wheel shakes)", value="q", variable=self.axis_var,
                        command=self.sound_changed).grid(row=0, column=1, sticky="w")
        ttk.Radiobutton(snd, text="d (quieter, no torque)", value="d", variable=self.axis_var,
                        command=self.sound_changed).grid(row=0, column=2, sticky="w")
        ttk.Label(snd, text="Wave:").grid(row=1, column=0, sticky="w")
        ttk.Radiobutton(snd, text="square", value="square", variable=self.wave_var,
                        command=self.sound_changed).grid(row=1, column=1, sticky="w")
        ttk.Radiobutton(snd, text="sine (softer)", value="sine", variable=self.wave_var,
                        command=self.sound_changed).grid(row=1, column=2, sticky="w")
        ttk.Label(snd, text="Volume:").grid(row=0, column=3, sticky="e", padx=(16, 0))
        self.volume_var = tk.IntVar(value=30)
        ttk.Scale(snd, from_=0, to=100, variable=self.volume_var, length=160,
                  command=lambda v: self.sound_changed()).grid(row=0, column=4)
        self.volume_lbl = ttk.Label(snd, width=13)
        self.volume_lbl.grid(row=0, column=5, sticky="w")
        self.lights_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(snd, text="RGB LEDs light with the notes", variable=self.lights_var,
                        command=self.sound_changed).grid(row=0, column=6, columnspan=2, sticky="w", padx=(16, 0))
        ttk.Label(snd, text="Transpose:").grid(row=1, column=3, sticky="e", padx=(16, 0))
        self.transpose_var = tk.IntVar(value=0)
        ttk.Spinbox(snd, from_=-24, to=24, textvariable=self.transpose_var, width=5,
                    command=self.rebuild).grid(row=1, column=4, sticky="w")
        ttk.Label(snd, text="Speed:").grid(row=1, column=5, sticky="e")
        self.speed_var = tk.DoubleVar(value=1.0)
        ttk.Spinbox(snd, from_=0.25, to=4.0, increment=0.05, textvariable=self.speed_var, width=6,
                    command=self.rebuild).grid(row=1, column=6, sticky="w")
        self.sound_changed()

        self.canvas = tk.Canvas(self.root, height=230, bg="#fdf6e3", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True, **pad)
        self.canvas.bind("<Configure>", lambda e: self.draw_roll())
        self.canvas.bind("<Button-1>", self.canvas_seek)

        tr = ttk.Frame(self.root)
        tr.pack(fill="x", **pad)
        ttk.Button(tr, text="⏹ Stop", command=self.stop, width=8).pack(side="left")
        self.play_btn = ttk.Button(tr, text="▶ Play", command=self.toggle_play, width=9)
        self.play_btn.pack(side="left", padx=4)
        self.seek_var = tk.DoubleVar(value=0)
        self.seek = ttk.Scale(tr, from_=0, to=1, variable=self.seek_var)
        self.seek.pack(side="left", fill="x", expand=True, padx=6)
        self.seek.bind("<ButtonPress-1>", lambda e: setattr(self, "dragging", True))
        self.seek.bind("<ButtonRelease-1>", self.seek_released)
        self.time_var = tk.StringVar(value="0:00 / 0:00")
        ttk.Label(tr, textvariable=self.time_var, width=12).pack(side="left")

        self.status_var = tk.StringVar(value="Space: play / pause. Click the notes to jump there.")
        ttk.Label(self.root, textvariable=self.status_var, relief="sunken", anchor="w").pack(fill="x", side="bottom")

    # ------------------------------------------------------------ tunes
    def open_dialog(self):
        path = filedialog.askopenfilename(title="Open a tune", filetypes=[
            ("MIDI files and tunes", "*.mid *.midi *.txt"), ("All files", "*.*")])
        if path:
            self.open_path(path)

    def open_path(self, path):
        try:
            if path.lower().endswith((".mid", ".midi")):
                parts = music.read_midi(path)
            else:
                parts = music.parts_from_text(open(path, encoding="utf-8").read())
        except Exception as e:
            messagebox.showerror("Can't open", f"{os.path.basename(path)}: {e}")
            return
        self.set_parts(os.path.basename(path), parts)

    def load_builtin(self, name):
        self.builtin.set(name)
        self.set_parts(music.TUNES[name][0], music.parts_from_text(music.TUNES[name][1]))

    def set_parts(self, title, parts):
        self.player.stop()
        self.parts = parts
        self.title_var.set(title)
        for w in self.parts_frame.winfo_children():
            w.destroy()
        self.part_vars = []
        for p in parts:
            v = tk.BooleanVar(value="Drums" not in p.label)
            self.part_vars.append(v)
            ttk.Checkbutton(self.parts_frame, text=p.label, variable=v, command=self.rebuild).pack(anchor="w")
        if not parts:
            ttk.Label(self.parts_frame, text="(no notes)").pack(anchor="w")
        self._fill_node_rows(reset=True)
        self.rebuild()

    # ------------------------------------------------------------ nodes and voices
    def _set_nodes(self):
        try:
            nodes = [int(x) for x in self.nodes_var.get().replace(",", " ").split()]
            if not nodes or len(nodes) > len(NODE_COLORS) or any(not 1 <= n <= 15 for n in nodes) or len(set(nodes)) != len(nodes):
                raise ValueError
        except ValueError:
            self.status_var.set(f"Nodes: 1 to {len(NODE_COLORS)} different node IDs, 1-15")
            return
        if [n for n, _ in self.node_rows] == nodes:
            return
        self.nodes = nodes
        if self.boards:
            self.boards.nodes = nodes
        self._fill_node_rows(reset=True)
        self.rebuild()

    def _fill_node_rows(self, reset):
        nodes = getattr(self, "nodes", [1, 2])
        old = {n: v.get() for n, v in self.node_rows}
        for w in self.nodes_frame.winfo_children():
            w.destroy()
        choices = AUTO[:len(nodes)] + [p.label for p in self.parts] + [OFF]
        self.node_rows = []
        for i, n in enumerate(nodes):
            row = ttk.Frame(self.nodes_frame)
            row.pack(fill="x", pady=1)
            tk.Label(row, text="  ", bg=NODE_COLORS[i]).pack(side="left", padx=(4, 4))
            ttk.Label(row, text=f"Node {n}:", width=8).pack(side="left")
            v = tk.StringVar(value=AUTO[i] if reset or old.get(n) not in choices else old[n])
            cb = ttk.Combobox(row, values=choices, textvariable=v, state="readonly", width=44)
            cb.pack(side="left", padx=4)
            cb.bind("<<ComboboxSelected>>", lambda e: self.rebuild())
            self.node_rows.append((n, v))

    def voices(self):
        """{node: notes} from the choices, transposed and at the chosen speed."""
        chosen = [p for p, v in zip(self.parts, self.part_vars) if v.get()]
        auto_count = sum(1 for _, v in self.node_rows if v.get() in AUTO)
        auto_idx = sorted({AUTO.index(v.get()) for _, v in self.node_rows if v.get() in AUTO})
        auto, dropped = music.split_voices([n for p in chosen for n in p.notes], max(auto_idx, default=-1) + 1)
        by_label = {p.label: p for p in self.parts}
        try:
            transpose, speed = int(self.transpose_var.get()), float(self.speed_var.get())
        except (tk.TclError, ValueError):
            transpose, speed = 0, 1.0
        speed = min(4.0, max(0.25, speed))
        out = {}
        for n, v in self.node_rows:
            src = v.get()
            if src in AUTO:
                notes = auto[AUTO.index(src)]
            elif src in by_label:
                notes = music.monophonic(by_label[src].notes)
            else:
                continue
            out[n] = [(s / speed, ln / speed, music.fit_note(m, transpose)) for s, ln, m in notes]
        return out, dropped if auto_count else 0, speed

    def rebuild(self):
        if not self.node_rows:
            return
        voices, dropped, speed = self.voices()
        # keep the place in the music when the speed changes
        pos = self.player.position() * self.speed_used / speed
        self.speed_used = speed
        self.player.load(voices)
        if pos != self.player.position():
            self.player.seek(pos)
        self.voices_now = voices
        n = sum(len(v) for v in voices.values())
        self.status_var.set(f"{n} notes, {fmt_time(self.player.duration)}"
                            + (f"; {dropped} notes left out (more at once than motors)" if dropped else ""))
        self.draw_roll()

    # ------------------------------------------------------------ piano roll
    def draw_roll(self):
        c = self.canvas
        c.delete("all")
        w, h = max(c.winfo_width(), 100), max(c.winfo_height(), 60)
        voices = getattr(self, "voices_now", {})
        notes = [(n, x) for n, v in voices.items() for x in v if x[2] is not None]
        dur = self.player.duration
        if not notes or dur <= 0:
            c.create_text(w / 2, h / 2, text="No notes chosen", fill="#93a1a1")
            return
        lo = min(x[2] for _, x in notes) - 1
        hi = max(x[2] for _, x in notes) + 1
        rows = hi - lo + 1
        for m in range(lo, hi + 1):
            if m % 12 == 0:
                y = h - (m - lo + 0.5) * h / rows
                c.create_line(0, y, w, y, fill="#eee8d5")
                c.create_text(2, y, text=music.note_name(m), anchor="w", fill="#93a1a1", font=("", 7))
        color = {n: NODE_COLORS[i] for i, (n, _) in enumerate(self.node_rows)}
        for n, (s, ln, m) in notes:
            x0, x1 = s / dur * w, max(s / dur * w + 1, (s + ln) / dur * w)
            y = h - (m - lo + 1) * h / rows
            c.create_rectangle(x0, y, x1, y + max(2, h / rows - 1), fill=color.get(n, "#586e75"), width=0)
        self.playhead = c.create_line(0, 0, 0, h, fill="#dc322f", width=2)

    def canvas_seek(self, ev):
        if self.player.duration > 0:
            self.player.seek(ev.x / max(1, self.canvas.winfo_width()) * self.player.duration)

    # ------------------------------------------------------------ sound settings
    def sound_changed(self):
        self.player.volume = int(self.volume_var.get())
        self.player.wave = player.wave_byte(self.wave_var.get(), self.axis_var.get(), self.lights_var.get())
        v = self.player.volume
        self.volume_lbl.config(text=f"{v} %" if v else "0: lights only")

    # ------------------------------------------------------------ adapter
    def toggle_connect(self):
        if self.boards:
            self.disconnect()
            return
        try:
            self.bus = player.FakeBus() if self.fake_var.get() else player.open_adapter()
        except BaseException as e:      # cantest exits with SystemExit when no adapter is found
            self.bus = None
            messagebox.showerror("Can't open the CAN adapter",
                                 f"{e}\n\nIs it plugged in, and is CAN Bench (or another program) closed?")
            return
        self.boards = player.Boards(self.bus, self.nodes)
        self.player.boards = self.boards
        self.connect_btn.config(text="Disconnect")
        self.start_btn.config(state="normal")
        found = []
        for n in self.nodes:
            text, sound = self.boards.info(n)
            found.append(f"node {n}: " + ("no reply" if not text else text.split(",")[0] + ("" if sound else " (no sound)")))
        self.conn_var.set(("pretend: " if self.fake_var.get() else "") + "; ".join(found))

    def disconnect(self):
        self.player.stop()
        try:
            self.boards.close()
            self.bus.close()
        except Exception:
            pass
        self.boards = self.bus = None
        self.player.boards = None
        self.connect_btn.config(text="Connect")
        self.start_btn.config(state="disabled")
        self.conn_var.set("not connected")

    def start_foc(self):
        if not self.boards:
            return
        self.root.config(cursor="watch")
        self.root.update()
        res = [f"node {n}: {'FOC running' if self.boards.start_foc(n) else 'Start FOC failed'}" for n in self.nodes]
        self.root.config(cursor="")
        self.status_var.set("; ".join(res))

    # ------------------------------------------------------------ transport
    def toggle_play(self):
        if self.player.playing:
            self.player.pause()
            return
        if not self.boards:
            self.status_var.set("Connect first (or tick 'No adapter' to try).")
            return
        self.boards.errors.clear()
        self.player.play()

    def stop(self):
        self.player.stop()

    def seek_released(self, ev):
        self.dragging = False
        self.player.seek(self.seek_var.get() * self.player.duration)

    def tick(self):
        p = self.player
        pos, dur = p.position(), p.duration
        if not self.dragging:
            self.seek_var.set(pos / dur if dur else 0)
        self.time_var.set(f"{fmt_time(pos)} / {fmt_time(dur)}")
        self.play_btn.config(text="⏸ Pause" if p.playing else "▶ Play")
        if getattr(self, "playhead", None) and dur:
            x = pos / dur * self.canvas.winfo_width()
            self.canvas.coords(self.playhead, x, 0, x, self.canvas.winfo_height())
        if self.boards:
            problems = [f"node {n}: {why}" for n, why in self.boards.errors.items()]
            if self.boards.failure or p.error:
                problems.append(str(self.boards.failure or p.error))
            if problems:
                if p.playing:
                    p.pause()
                self.status_var.set("; ".join(problems))
        self.root.after(50, self.tick)

    def quit(self):
        if self.boards:
            self.disconnect()
        self.root.destroy()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file", nargs="?", help="a .mid file or a text tune to open")
    ap.add_argument("--fake", action="store_true", help="tick 'No adapter' (try the window without hardware)")
    a = ap.parse_args()
    root = tk.Tk()
    App(root, a.file, a.fake)
    root.mainloop()


if __name__ == "__main__":
    sys.exit(main())
