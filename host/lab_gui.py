#!/usr/bin/env python3
"""
ESP32-S3 Audio Lab - control panel.

    python host/lab_gui.py                 # picks the CP210x console port
    python host/lab_gui.py --port COM12

A desktop front end for the lab's serial console (UART port): routing presets
and output matrix, generators, strip inputs / gain / delay / polarity / mute,
effect chains with a control per module parameter, scenes, live level meters,
CPU load and gain reduction.

Every control sends the same text command you could type in the console; they
are echoed in the log at the bottom, where you can also type commands
directly. The app reads the board with `dump modules|state|live`, so it needs
firmware that has the `dump` command. Effect controls are built from the
module descriptions the firmware reports, so new modules show up without
changes here.

Sliders: drag; wheel for fine steps (Ctrl+wheel where the panel scrolls,
Shift for finer); double-click = default; right-click = type a value.
"""
import argparse
import collections
import json
import math
import queue
import re
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

import serial
import serial.tools.list_ports

PROMPT = b"lab> "
CP210X_VID = 0x10C4
POLL_S = 0.15                    # live meter poll period

C = dict(
    bg="#14161b", panel="#1a1d24", card="#21252e", card2="#2a2f3a", line="#333947",
    text="#e4e7ee", muted="#8b92a3", dim="#596072", accent="#4da3ff", accent_hi="#7cbcff",
    accent_dim="#1f3d5e", orange="#ffad4d", green="#3ecf8e", yellow="#f2c94c", red="#ff5c5c",
    track="#3a4150", dark="#0b0d12",
)
FONT = ("Segoe UI", 9)
FONT_B = ("Segoe UI Semibold", 9)
FONT_H = ("Segoe UI Semibold", 10)
FONT_T = ("Segoe UI Semibold", 12)
FONT_S = ("Segoe UI", 8)
MONO = ("Consolas", 9)

PRESETS = [
    ("passthru", "micL <- spkL, micR <- spkR (bit-exact loopback)"),
    ("swap", "micL <- spkR, micR <- spkL"),
    ("fx", "micL <- s0, micR <- s1 (both channels processed)"),
    ("abL", "micL <- spkL dry, micR <- s0 wet (A/B of the left channel)"),
    ("abR", "micL <- spkR dry, micR <- s1 wet (A/B of the right channel)"),
    ("gens", "micL <- genA, micR <- genB"),
    ("genfx", "micL <- genA dry, micR <- s2 wet (A/B of generator A)"),
]
GEN_TYPES = ["off", "sine", "sweep", "white", "pink", "impulse"]

_scale = 1.0


def px(n):
    return int(round(n * _scale))


def num(v):
    """Number for a console command."""
    return f"{v:.6g}"


def find_json(text):
    for line in text.splitlines():
        line = line.strip()
        if line.startswith("{"):
            try:
                return json.loads(line)
            except ValueError:
                pass
    return None


def first_line(text):
    for line in text.splitlines():
        if line.strip() and "non-zero error code" not in line:
            return line.strip()
    return text.strip() or "command failed"


def fmt_value(v, unit="", step=False):
    if unit == "dB":
        return f"{v:+.1f} dB"
    if unit == "Hz":
        if v >= 1000:
            return f"{v / 1000:.2f} kHz"
        return f"{v:.1f} Hz" if v < 100 else f"{v:.0f} Hz"
    if unit == "ms":
        return f"{v:.2f} ms" if v < 10 else (f"{v:.1f} ms" if v < 100 else f"{v:.0f} ms")
    if unit == "s":
        return f"{v:.2f} s"
    if step:
        return f"{v:.0f} {unit}".strip()
    return f"{v:.3g} {unit}".strip()


def quantize(v, unit="", step=False):
    if step:
        return float(round(v))
    if unit == "dB":
        return round(v, 1)
    if v == 0:
        return 0.0
    mag = 10 ** (math.floor(math.log10(abs(v))) - 2)       # 3 significant digits
    return round(round(v / mag) * mag, 6)


# ============================================================================
# Serial link
# ============================================================================
class Link:
    """Console client on a worker thread.

    Jobs run in order; a job sent with a key replaces a still-queued job with
    the same key, so a dragged slider only sends its latest value. While the
    queue is empty, `poll` (cmd, callback) runs every POLL_S. Callbacks are
    handed to `post` to run on the UI thread.
    """

    def __init__(self, post):
        self.post = post
        self.ser = None
        self.jobs = collections.OrderedDict()
        self.cv = threading.Condition()
        self.seq = 0
        self.alive = False
        self.thread = None
        self.poll = None
        self.on_log = lambda cmd, ok, text: None
        self.on_error = lambda msg: None
        self.on_reset = lambda: None

    def open(self, port):
        s = serial.Serial()
        s.port, s.baudrate, s.timeout = port, 115200, 0.05
        s.dtr = False            # released before open(): no auto-reset pulse
        s.rts = False
        s.open()
        self.ser = s
        self.alive = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def close(self):
        with self.cv:
            self.alive = False
            self.jobs.clear()
            self.poll = None
            self.cv.notify()
        if self.thread and self.thread is not threading.current_thread():
            self.thread.join(2.0)
        if self.ser:
            try:
                self.ser.close()
            except serial.SerialException:
                pass
        self.ser = None

    def send(self, cmd, cb=None, key=None, log=True):
        with self.cv:
            if key is None:
                self.seq += 1
                key = ("#", self.seq)
            self.jobs[key] = (cmd, cb, log)
            self.cv.notify()

    def _loop(self):
        last_poll = 0.0
        while True:
            with self.cv:
                if not self.alive:
                    return
                if not self.jobs:
                    wait = (POLL_S - (time.time() - last_poll)) if self.poll else 0.5
                    if wait > 0:
                        self.cv.wait(wait)
                if not self.alive:
                    return
                job = self.jobs.popitem(last=False)[1] if self.jobs else None
                poll = self.poll
            if job is None:
                if not poll or time.time() - last_poll < POLL_S:
                    continue
                last_poll = time.time()
                job = (poll[0], poll[1], False)
            cmd, cb, log = job
            try:
                ok, text = self._run(cmd)
            except (serial.SerialException, OSError) as e:
                self.post(self.on_error, str(e))
                return
            if log:
                self.post(self.on_log, cmd, ok, text)
            if cb:
                self.post(cb, ok, text)

    def _check_reset(self, text):
        if "rst:" in text or "ESP-ROM" in text:      # boot banner: the board restarted
            self.post(self.on_reset)

    def _run(self, cmd, timeout=4.0):
        s = self.ser
        if s.in_waiting:
            stale = s.read(s.in_waiting).decode("utf-8", "replace")
            if stale.replace("lab>", "").strip():
                self.post(self.on_log, None, True, stale.replace("\r", "").strip())
                self._check_reset(stale)
        s.write(cmd.encode() + b"\n")
        buf = bytearray()
        t0 = time.time()
        while time.time() - t0 < timeout:
            buf += s.read(s.in_waiting or 1)
            if buf.endswith(PROMPT):
                break
        else:
            return False, buf.decode("utf-8", "replace") + "\n(no reply from the board - busy or restarting?)"
        self._check_reset(buf.decode("utf-8", "replace"))
        lines = buf.decode("utf-8", "replace").replace("\r", "").split("\n")
        for i, line in enumerate(lines):           # drop the echoed command
            if line.rstrip().endswith(cmd.strip()):
                lines = lines[i + 1:]
                break
        while lines and lines[-1].strip() in ("", "lab>"):
            lines.pop()
        text = "\n".join(lines)
        return "non-zero error code" not in text, text


# ============================================================================
# Widgets
# ============================================================================
class Tip:
    def __init__(self, widget, text):
        self.w, self.text, self.top, self.job = widget, text, None, None
        widget.bind("<Enter>", self._enter, add="+")
        widget.bind("<Leave>", self._leave, add="+")
        widget.bind("<ButtonPress>", self._leave, add="+")

    def _enter(self, _e):
        self.job = self.w.after(500, self._show)

    def _leave(self, _e):
        if self.job:
            self.w.after_cancel(self.job)
            self.job = None
        if self.top:
            self.top.destroy()
            self.top = None

    def _show(self):
        self.job = None
        x = self.w.winfo_rootx() + px(8)
        y = self.w.winfo_rooty() + self.w.winfo_height() + px(4)
        self.top = tk.Toplevel(self.w)
        self.top.wm_overrideredirect(True)
        self.top.wm_geometry(f"+{x}+{y}")
        tk.Label(self.top, text=self.text, bg=C["card2"], fg=C["text"], font=FONT_S, padx=8, pady=4,
                 justify="left", wraplength=px(360), highlightthickness=1,
                 highlightbackground=C["line"]).pack()


class Btn(tk.Label):
    STYLES = {
        "normal": (C["card2"], C["text"], C["line"]),
        "accent": (C["accent"], C["dark"], C["accent_hi"]),
        "danger": (C["card2"], C["red"], "#3b2a30"),
        "ghost": (C["card"], C["muted"], C["card2"]),
    }

    def __init__(self, parent, text, command=None, kind="normal", font=FONT, padx=10, pady=3, tip=None,
                 on_color=None, **kw):
        self.base = self.STYLES[kind]
        super().__init__(parent, text=text, bg=self.base[0], fg=self.base[1], font=font, padx=padx, pady=pady,
                         cursor="hand2", **kw)
        self.command = command
        self.active = False
        self.enabled = True
        self.on_color = on_color or C["accent"]
        self.hover = False
        self.bind("<Enter>", lambda e: self._hover(True))
        self.bind("<Leave>", lambda e: self._hover(False))
        self.bind("<Button-1>", self._click)
        if tip:
            Tip(self, tip)

    def _hover(self, on):
        self.hover = on
        self._paint()

    def _click(self, _e):
        if self.enabled and self.command:
            self.command()

    def _paint(self):
        if self.active:
            bg, fg = self.on_color, C["dark"]
        else:
            bg = self.base[2] if (self.hover and self.enabled) else self.base[0]
            fg = self.base[1] if self.enabled else C["dim"]
        self.config(bg=bg, fg=fg)

    def set_active(self, on):
        self.active = bool(on)
        self._paint()

    def set_enabled(self, on):
        self.enabled = bool(on)
        self.config(cursor="hand2" if on else "")
        self._paint()


class Segmented(tk.Frame):
    def __init__(self, parent, options, index, command, bg=None):
        super().__init__(parent, bg=bg or parent["bg"])
        self.command = command
        self.btns = []
        for i, o in enumerate(options):
            b = Btn(self, o, lambda i=i: self._pick(i), padx=8, pady=2)
            b.pack(side="left", padx=(0, 1))
            self.btns.append(b)
        self.set(index)

    def set(self, i):
        self.index = int(i)
        for k, b in enumerate(self.btns):
            b.set_active(k == self.index)

    def _pick(self, i):
        if i != self.index:
            self.set(i)
            self.command(i)


class Dropdown(tk.Menubutton):
    def __init__(self, parent, options, index, command, labels=None, width=None, kind="normal", text=None):
        bg, fg, hov = Btn.STYLES[kind]
        super().__init__(parent, bg=bg, fg=fg, activebackground=hov, activeforeground=fg, relief="flat", bd=0,
                         padx=8, pady=3, font=FONT, cursor="hand2", direction="below", indicatoron=False,
                         anchor="w", width=width or 0)
        self.menu = tk.Menu(self, tearoff=0, bg=C["card2"], fg=C["text"], activebackground=C["accent"],
                            activeforeground=C["dark"], bd=0, font=FONT)
        self["menu"] = self.menu
        self.command = command
        self.fixed_text = text
        self.set_options(options, labels)
        self.set(index)

    def set_options(self, options, labels=None):
        self.options = list(options)
        self.menu.delete(0, "end")
        for i, o in enumerate(self.options):
            self.menu.add_command(label=labels[i] if labels else o, command=lambda i=i: self._pick(i))

    def set(self, i):
        self.index = int(i) if i is not None else None
        if self.fixed_text:
            self.config(text=self.fixed_text)
        elif self.index is not None and 0 <= self.index < len(self.options):
            self.config(text=f"{self.options[self.index]}  ▾")
        else:
            self.config(text="—  ▾")

    def _pick(self, i):
        changed = i != self.index
        self.set(i)
        if changed or self.fixed_text:
            self.command(i)


class Slider(tk.Canvas):
    """Labelled horizontal slider: label | track | value."""

    def __init__(self, parent, label, lo, hi, value, command=None, *, log=False, step=False, unit="",
                 default=None, off_at_min=False, fmt=None, label_w=78, value_w=84, color=None, tip=None):
        self.bgc = parent["bg"]
        super().__init__(parent, height=px(26), bg=self.bgc, highlightthickness=0, bd=0)
        self.label, self.lo, self.hi = label, float(lo), float(hi)
        self.log = log and self.lo > 0
        self.step, self.unit = step, unit
        self.default = self.lo if default is None else default
        self.off_at_min = off_at_min
        self.fmt = fmt or (lambda v: fmt_value(v, unit, step))
        self.command = command
        self.label_w, self.value_w = px(label_w), px(value_w)
        self.color = color or C["accent"]
        self.value = self._clamp(value)
        self.dragging = False
        self.enabled = True
        self.entry = None
        self.bind("<Configure>", lambda e: self.draw())
        self.bind("<Button-1>", self._press)
        self.bind("<B1-Motion>", self._drag)
        self.bind("<ButtonRelease-1>", self._release)
        self.bind("<Double-Button-1>", lambda e: self.set(self.default, notify=True))
        self.bind("<Button-3>", self._edit)
        self._wheel = self._on_wheel
        if tip:
            Tip(self, tip)

    # value <-> position
    def _clamp(self, v):
        v = min(max(float(v), self.lo), self.hi)
        return float(round(v)) if self.step else v

    def _bounds(self):
        w = self.winfo_width()
        return self.label_w + px(8), max(self.label_w + px(20), w - self.value_w - px(10))

    def to_pos(self, v):
        if self.hi == self.lo:
            return 0.0
        if self.log:
            return math.log(v / self.lo) / math.log(self.hi / self.lo)
        return (v - self.lo) / (self.hi - self.lo)

    def from_pos(self, p):
        p = min(max(p, 0.0), 1.0)
        v = self.lo * (self.hi / self.lo) ** p if self.log else self.lo + p * (self.hi - self.lo)
        return self._clamp(quantize(v, self.unit, self.step))

    def is_off(self):
        return self.off_at_min and self.value <= self.lo

    def draw(self):
        self.delete("all")
        h = self.winfo_height()
        cy = h // 2
        x0, x1 = self._bounds()
        on = self.enabled and not self.is_off()
        self.create_text(0, cy, text=self.label, anchor="w", fill=C["muted"] if self.enabled else C["dim"],
                         font=FONT)
        t = px(2)
        self.create_rectangle(x0, cy - t, x1, cy + t, fill=C["track"], outline="")
        xv = x0 + self.to_pos(self.value) * (x1 - x0)
        origin = self.lo
        if self.lo < 0 < self.hi and not self.off_at_min:
            origin = 0.0
        xo = x0 + self.to_pos(origin) * (x1 - x0) if not self.log else x0
        if on:
            self.create_rectangle(min(xo, xv), cy - t, max(xo, xv), cy + t, fill=self.color, outline="")
        r = px(6)
        self.create_oval(xv - r, cy - r, xv + r, cy + r, fill=self.color if on else C["dim"],
                         outline=C["text"] if self.dragging else self.bgc, width=1)
        txt = "off" if self.is_off() else self.fmt(self.value)
        self.create_text(self.winfo_width() - 2, cy, text=txt, anchor="e",
                         fill=C["text"] if on else C["dim"], font=FONT_B if on else FONT)

    def set(self, v, notify=False):
        v = self._clamp(v)
        changed = v != self.value
        self.value = v
        self.draw()
        if notify and changed and self.command:
            self.command(v)

    def set_enabled(self, on):
        self.enabled = on
        self.draw()

    def _xval(self, x):
        x0, x1 = self._bounds()
        return self.from_pos((x - x0) / max(1, x1 - x0))

    def _press(self, e):
        if e.x < self.label_w or e.x > self.winfo_width() - self.value_w:
            return
        self.dragging = True
        self.set(self._xval(e.x), notify=True)

    def _drag(self, e):
        if self.dragging:
            self.set(self._xval(e.x), notify=True)

    def _release(self, _e):
        if self.dragging:
            self.dragging = False
            self.draw()

    def _on_wheel(self, e):
        n = 1 if e.delta > 0 else -1
        fine = e.state & 0x1
        if self.step:
            v = self.value + n
        elif self.unit == "dB" and not self.log:
            v = self.value + n * (0.1 if fine else 0.5)
        else:
            v = self.from_pos(self.to_pos(self.value) + n * (0.002 if fine else 0.01))
            if v == self.value:                    # quantisation swallowed the step
                v = self.from_pos(self.to_pos(self.value) + n * 0.02)
        self.set(round(v, 6), notify=True)

    def _edit(self, _e):
        if self.entry:
            return
        self.entry = tk.Entry(self, bg=C["card2"], fg=C["text"], insertbackground=C["text"], relief="flat",
                              font=FONT, justify="right", highlightthickness=1, highlightcolor=C["accent"],
                              highlightbackground=C["accent"])
        self.entry.insert(0, "off" if self.is_off() else num(self.value))
        self.entry.select_range(0, "end")
        self.create_window(self.winfo_width() - 1, self.winfo_height() // 2, window=self.entry, anchor="e",
                           width=self.value_w, height=px(22))
        self.entry.focus_set()
        self.entry.bind("<Return>", self._edit_done)
        self.entry.bind("<KP_Enter>", self._edit_done)
        self.entry.bind("<Escape>", lambda e: self._edit_close())
        self.entry.bind("<FocusOut>", lambda e: self._edit_close())

    def _edit_done(self, _e):
        s = self.entry.get().strip().lower()
        self._edit_close()
        if self.off_at_min and s in ("off", "-inf"):
            self.set(self.lo, notify=True)
            return
        m = re.match(r"^([-+]?[0-9.]+(?:e[-+]?\d+)?)\s*(k)?", s)
        if m:
            try:
                v = float(m.group(1)) * (1000 if m.group(2) else 1)
            except ValueError:
                return
            self.set(v, notify=True)

    def _edit_close(self):
        if self.entry:
            e, self.entry = self.entry, None
            e.destroy()
            self.draw()


class Tile(tk.Canvas):
    """Matrix cell: a connection gain in dB, or None = not connected."""

    def __init__(self, parent, command, tip=None):
        super().__init__(parent, width=px(34), height=px(24), bg=parent["bg"], highlightthickness=0, bd=0,
                         cursor="hand2")
        self.command = command
        self.value = None
        self.bind("<Button-1>", lambda e: self._set(None if self.value is not None else 0.0))
        self.bind("<Button-3>", self._edit)
        self.bind("<Configure>", lambda e: self.draw())
        self._wheel = self._on_wheel
        if tip:
            Tip(self, tip)

    def set(self, v):
        self.value = v
        self.draw()

    def _set(self, v):
        if v is not None:
            v = round(min(max(v, -60.0), 24.0), 1)
        self.set(v)
        self.command(v)

    def _on_wheel(self, e):
        n = 1 if e.delta > 0 else -1
        if self.value is None:
            if n > 0:
                self._set(-24.0)
        elif self.value <= -60 and n < 0:
            self._set(None)
        else:
            self._set(self.value + n)

    def _edit(self, _e):
        cur = "off" if self.value is None else num(self.value)
        top = tk.Toplevel(self)
        top.wm_overrideredirect(True)
        top.wm_geometry(f"+{self.winfo_rootx()}+{self.winfo_rooty()}")
        ent = tk.Entry(top, width=6, bg=C["card2"], fg=C["text"], insertbackground=C["text"], font=FONT,
                       relief="flat", highlightthickness=1, highlightcolor=C["accent"])
        ent.insert(0, cur)
        ent.select_range(0, "end")
        ent.pack()
        ent.focus_set()

        def done(_e=None):
            s = ent.get().strip().lower()
            top.destroy()
            if s in ("off", ""):
                self._set(None)
            else:
                try:
                    self._set(float(s))
                except ValueError:
                    pass
        ent.bind("<Return>", done)
        ent.bind("<Escape>", lambda e: top.destroy())
        ent.bind("<FocusOut>", lambda e: top.destroy())

    def draw(self):
        self.delete("all")
        w, h = self.winfo_width(), self.winfo_height()
        if self.value is None:
            self.create_rectangle(1, 1, w - 2, h - 2, fill=C["card2"], outline="")
            self.create_text(w // 2, h // 2, text="·", fill=C["dim"], font=FONT_B)
        else:
            self.create_rectangle(1, 1, w - 2, h - 2, fill=C["accent"] if self.value == 0 else C["accent_dim"],
                                  outline=C["accent"])
            t = "0" if self.value == 0 else f"{self.value:+.0f}"
            self.create_text(w // 2, h // 2, text=t, fill=C["dark"] if self.value == 0 else C["text"],
                             font=FONT_S)


class Meter(tk.Canvas):
    """Vertical level meter: RMS bar, peak line, peak hold, clip light."""
    FLOOR = -60.0

    def __init__(self, parent, name, height=220):
        super().__init__(parent, width=px(30), height=px(height), bg=parent["bg"], highlightthickness=0, bd=0)
        self.name = name
        self.peak = self.rms = self.hold = self.FLOOR - 1
        self.hold_t = 0.0
        self.shown = None
        self.bind("<Configure>", lambda e: self.redraw())
        self.bind("<Button-1>", lambda e: self.clear_hold())
        Tip(self, f"{name}: bar = RMS, line = peak, mark = peak hold (click to clear)")

    def clear_hold(self):
        self.hold = self.FLOOR - 1
        self.redraw()

    def feed(self, peak, rms):
        if peak > self.peak:
            self.peak = peak
        if rms > self.rms:
            self.rms = rms
        if peak >= self.hold:
            self.hold, self.hold_t = peak, time.time()

    def tick(self, dt):
        self.peak = max(self.FLOOR - 1, self.peak - 30.0 * dt)
        self.rms = max(self.FLOOR - 1, self.rms - 30.0 * dt)
        if time.time() - self.hold_t > 2.0 and self.hold > self.FLOOR - 1:
            self.hold = max(self.FLOOR - 1, self.hold - 20.0 * dt)
        key = (round(self.peak, 1), round(self.rms, 1), round(self.hold, 1))
        if key != self.shown:
            self.redraw()

    def _y(self, db, top, bot):
        f = (min(max(db, self.FLOOR), 0.0) - self.FLOOR) / -self.FLOOR
        return bot - f * (bot - top)

    def redraw(self):
        self.shown = (round(self.peak, 1), round(self.rms, 1), round(self.hold, 1))
        self.delete("all")
        w, h = self.winfo_width(), self.winfo_height()
        top, bot = px(20), h - px(18)
        x0, x1 = px(7), w - px(7)
        self.create_rectangle(x0, top, x1, bot, fill=C["card2"], outline="")
        for db in (-6, -12, -24, -48):
            y = self._y(db, top, bot)
            self.create_line(x0, y, x1, y, fill=C["line"])
        if self.rms > self.FLOOR:
            for lo, hi, col in ((self.FLOOR, -18, C["green"]), (-18, -6, C["yellow"]), (-6, 0, C["red"])):
                if self.rms > lo:
                    self.create_rectangle(x0, self._y(min(self.rms, hi), top, bot), x1, self._y(lo, top, bot),
                                          fill=col, outline="")
        if self.peak > self.FLOOR:
            y = self._y(self.peak, top, bot)
            self.create_line(x0, y, x1, y, fill=C["text"], width=px(2))
        if self.hold > self.FLOOR:
            y = self._y(self.hold, top, bot)
            self.create_line(x0, y, x1, y, fill=C["orange"], width=px(2))
        clip = self.hold >= -0.1
        self.create_rectangle(x0, px(14), x1, px(18), fill=C["red"] if clip else C["card2"], outline="")
        txt = f"{self.hold:.0f}" if self.hold > self.FLOOR else "-∞"
        self.create_text(w // 2, px(6), text=txt, fill=C["muted"], font=FONT_S)
        self.create_text(w // 2, h - px(8), text=self.name, fill=C["text"], font=FONT_S)


class Scale(tk.Canvas):
    """dB scale drawn next to the meters."""

    def __init__(self, parent, height=220):
        super().__init__(parent, width=px(24), height=px(height), bg=parent["bg"], highlightthickness=0, bd=0)
        self.bind("<Configure>", lambda e: self.redraw())

    def redraw(self):
        self.delete("all")
        h = self.winfo_height()
        top, bot = px(20), h - px(18)
        for db in (0, -6, -12, -24, -48, -60):
            y = bot - (db + 60) / 60 * (bot - top)
            self.create_text(self.winfo_width() - 2, y, text=str(db), anchor="e", fill=C["dim"], font=FONT_S)


class GRBar(tk.Canvas):
    """Gain reduction, 0 dB at the right edge, growing left (down to -24 dB)."""
    RANGE = 24.0

    def __init__(self, parent):
        super().__init__(parent, height=px(10), bg=parent["bg"], highlightthickness=0, bd=0)
        self.gr = 0.0
        self.bind("<Configure>", lambda e: self.redraw())

    def set(self, gr):
        gr = min(0.0, gr)
        if round(gr, 1) != round(self.gr, 1):
            self.gr = gr
            self.redraw()

    def redraw(self):
        self.delete("all")
        w, h = self.winfo_width(), self.winfo_height()
        self.create_rectangle(0, 0, w, h, fill=C["card2"], outline="")
        for db in (3, 6, 12, 18):
            x = w - db / self.RANGE * w
            self.create_line(x, 0, x, h, fill=C["line"])
        if self.gr < -0.05:
            x = w - min(-self.gr, self.RANGE) / self.RANGE * w
            self.create_rectangle(x, 0, w, h, fill=C["orange"], outline="")


class ScrollArea(tk.Frame):
    def __init__(self, parent, bg):
        super().__init__(parent, bg=bg)
        self.canvas = tk.Canvas(self, bg=bg, highlightthickness=0, bd=0, yscrollincrement=px(24))
        self.sb = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview, style="Lab.Vertical.TScrollbar")
        self.inner = tk.Frame(self.canvas, bg=bg)
        self.win = self.canvas.create_window(0, 0, window=self.inner, anchor="nw")
        self.canvas.configure(yscrollcommand=self.sb.set)
        self.canvas.pack(side="left", fill="both", expand=True)
        self.sb.pack(side="right", fill="y")
        self.inner.bind("<Configure>", lambda e: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.bind("<Configure>", lambda e: self.canvas.itemconfigure(self.win, width=e.width))
        self.canvas._scroll = self.scroll
        self.canvas._can_scroll = self.can_scroll

    def can_scroll(self):
        return self.inner.winfo_reqheight() > self.canvas.winfo_height() + 1

    def scroll(self, e):
        if self.can_scroll():
            self.canvas.yview_scroll(-1 if e.delta > 0 else 1, "units")


def card(parent, title=None, pad=10):
    """A bordered panel; returns (outer, header, body)."""
    outer = tk.Frame(parent, bg=C["card"], highlightthickness=1, highlightbackground=C["line"])
    header = None
    if title:
        header = tk.Frame(outer, bg=C["card"])
        header.pack(fill="x", padx=px(pad), pady=(px(8), px(2)))
        tk.Label(header, text=title, bg=C["card"], fg=C["text"], font=FONT_H).pack(side="left")
    body = tk.Frame(outer, bg=C["card"])
    body.pack(fill="both", expand=True, padx=px(pad), pady=(px(4), px(pad)))
    return outer, header, body


def label(parent, text, fg=None, font=FONT, **kw):
    return tk.Label(parent, text=text, bg=parent["bg"], fg=fg or C["muted"], font=font, **kw)


# ============================================================================
# Panels
# ============================================================================
class GenPanel:
    DEFAULTS = dict(level=-20.0, f1=1000.0, f2=20000.0, dur=5.0, gap=1.0, period=500.0)

    def __init__(self, app, parent, g):
        self.app, self.g, self.letter = app, g, "AB"[g]
        self.type = "off"
        self.vals = dict(self.DEFAULTS)
        head = tk.Frame(parent, bg=C["card"])
        head.pack(fill="x", pady=(px(6), px(2)))
        label(head, f"Generator {self.letter}", fg=C["text"], font=FONT_B).pack(side="left")
        Btn(head, "↻", self.restart, padx=6, tip="Restart (re-trigger a sweep, re-sync)").pack(side="right")
        self.dd = Dropdown(head, GEN_TYPES, 0, self._type, width=8)
        self.dd.pack(side="right", padx=px(6))
        self.body = tk.Frame(parent, bg=C["card"])
        self.body.pack(fill="x")
        self.sliders = {}
        self._build()

    def _build(self):
        for w in self.body.winfo_children():
            w.destroy()
        self.sliders = {}
        t = self.type
        rows = []
        if t == "off":
            label(self.body, "off - feeds silence", fg=C["dim"], font=FONT_S).pack(anchor="w")
            return
        if t == "sine":
            rows.append(("f1", "freq", 10, 23000, True, "Hz"))
        if t == "sweep":
            rows += [("f1", "from", 10, 23000, True, "Hz"), ("f2", "to", 10, 23000, True, "Hz"),
                     ("dur", "length", 0.1, 60, True, "s"), ("gap", "gap", 0, 10, False, "s")]
        if t == "impulse":
            rows.append(("period", "period", 1, 2000, True, "ms"))
        rows.append(("level", "level", -60, 0, False, "dB"))
        for key, name, lo, hi, log, unit in rows:
            s = Slider(self.body, name, lo, hi, self.vals[key], lambda v, k=key: self._set(k, v), log=log,
                       unit=unit, default=self.DEFAULTS[key], label_w=56, value_w=76)
            s.pack(fill="x")
            self.sliders[key] = s

    def load(self, st):
        for k, sk in (("level", "level"), ("f1", "f1"), ("f2", "f2"), ("dur", "dur"), ("gap", "gap"),
                      ("period", "period")):
            v = st.get(sk, 0)
            if v or k in ("level", "gap"):
                self.vals[k] = float(v)
        t = st.get("type", "off")
        if t not in GEN_TYPES:
            t = "off"
        self.dd.set(GEN_TYPES.index(t))
        if t != self.type:
            self.type = t
            self._build()
        else:
            for k, s in self.sliders.items():
                if not s.dragging:
                    s.set(self.vals[k])

    def _type(self, i):
        t = GEN_TYPES[i]
        if t == "sweep" and self.type != "sweep":
            self.vals["f1"], self.vals["f2"] = 20.0, 20000.0
        elif t == "sine" and self.type != "sine":
            self.vals["f1"] = 1000.0
        self.type = t
        self._build()
        self.send()

    def _set(self, k, v):
        self.vals[k] = v
        self.send()

    def command(self):
        v, g, t = self.vals, self.letter, self.type
        if t == "off":
            return f"gen {g} off"
        if t == "sine":
            return f"gen {g} sine {num(v['f1'])} {num(v['level'])}"
        if t == "sweep":
            return f"gen {g} sweep {num(v['f1'])} {num(v['f2'])} {num(v['dur'])} {num(v['gap'])} {num(v['level'])}"
        if t == "impulse":
            return f"gen {g} impulse {num(v['period'])} {num(v['level'])}"
        return f"gen {g} {t} {num(v['level'])}"

    def send(self):
        self.app.cmd(self.command(), key=("gen", self.g))

    def restart(self):
        self.app.cmd(self.command())


class SlotCard:
    """One effect in a chain: header with on/off, move, reset, remove; a control per parameter."""

    def __init__(self, view, parent, s, i, n, slot, mod):
        self.view, self.app, self.s, self.i = view, view.app, s, i
        self.mod = mod
        self.slot = slot
        self.outer = tk.Frame(parent, bg=C["card"], highlightthickness=1, highlightbackground=C["line"])
        self.outer.pack(fill="x", pady=(0, px(8)))
        head = tk.Frame(self.outer, bg=C["card"])
        head.pack(fill="x", padx=px(10), pady=(px(8), 0))
        tk.Label(head, text=str(i), bg=C["card2"], fg=C["muted"], font=FONT_S, padx=6).pack(side="left")
        self.name = tk.Label(head, text=mod["name"], bg=C["card"], fg=C["text"], font=FONT_T)
        self.name.pack(side="left", padx=(px(8), px(8)))
        self.onoff = Btn(head, "ON", self._toggle, padx=8, pady=1, font=FONT_S, on_color=C["green"],
                         tip="Bypass with a 10 ms crossfade (bypassed = bit-exact, 0 CPU)")
        self.onoff.pack(side="left")
        Btn(head, "✕", lambda: self.app.cmd(f"chain s{s} rm {i}", refresh=True), kind="danger", padx=7,
            pady=1, tip="Remove").pack(side="right")
        Btn(head, "↺", lambda: self.app.cmd(f"chain s{s} {i} default", refresh=True), padx=7, pady=1,
            tip="Reset parameters to defaults").pack(side="right", padx=(0, px(3)))
        down = Btn(head, "▼", lambda: self.app.cmd(f"chain s{s} move {i} {i + 1}", refresh=True), padx=7,
                   pady=1, tip="Move later in the chain")
        down.pack(side="right", padx=(0, px(3)))
        up = Btn(head, "▲", lambda: self.app.cmd(f"chain s{s} move {i} {i - 1}", refresh=True), padx=7,
                 pady=1, tip="Move earlier in the chain")
        up.pack(side="right", padx=(0, px(3)))
        up.set_enabled(i > 0)
        down.set_enabled(i < n - 1)
        self.cpu = tk.Label(head, text="", bg=C["card"], fg=C["dim"], font=FONT_S)
        self.cpu.pack(side="right", padx=px(8))
        label(self.outer, mod.get("help", ""), fg=C["dim"], font=FONT_S, anchor="w", justify="left",
              wraplength=px(520)).pack(fill="x", padx=px(10))
        self.gr = None
        if mod.get("readout"):
            row = tk.Frame(self.outer, bg=C["card"])
            row.pack(fill="x", padx=px(10), pady=(px(6), 0))
            label(row, "gain red.", width=0).pack(side="left")
            self.gr_text = label(row, "0.0 dB", fg=C["text"], font=FONT_B, width=16, anchor="e")
            self.gr_text.pack(side="right")
            self.gr = GRBar(row)
            self.gr.pack(side="left", fill="x", expand=True, padx=px(10))
        body = tk.Frame(self.outer, bg=C["card"])
        body.pack(fill="x", padx=px(10), pady=(px(4), px(10)))
        self.ctrls = []
        for k, d in enumerate(mod["params"]):
            v = slot["p"][k] if k < len(slot["p"]) else d["def"]
            if d["choices"]:
                row = tk.Frame(body, bg=C["card"])
                row.pack(fill="x", pady=px(2))
                cell = tk.Frame(row, bg=C["card"], width=px(78 + 8), height=px(24))   # = slider label column
                cell.pack_propagate(False)
                cell.pack(side="left")
                label(cell, d["name"]).pack(side="left")
                cb = (lambda idx, k=k: self._set(k, d_choice(self.mod, k, idx)))
                if len(d["choices"]) <= 4:
                    w = Segmented(row, d["choices"], int(v), cb)
                else:
                    w = Dropdown(row, d["choices"], int(v), cb, width=10)
                w.pack(side="left")
                self.ctrls.append(w)
            else:
                w = Slider(body, d["name"], d["min"], d["max"], v, lambda val, k=k: self._set(k, val),
                           log=d["kind"] == "log", step=d["kind"] == "step", unit=d["unit"], default=d["def"],
                           color=C["accent"])
                w.pack(fill="x")
                self.ctrls.append(w)
        self.apply_bypass(slot["on"])

    def _toggle(self):
        on = not self.slot["on"]
        self.slot["on"] = on
        self.apply_bypass(on)
        self.app.cmd(f"chain s{self.s} {self.i} {'on' if on else 'off'}")

    def apply_bypass(self, on):
        self.onoff.config(text="ON" if on else "OFF")
        self.onoff.set_active(on)
        self.name.config(fg=C["text"] if on else C["dim"])
        for w in self.ctrls:
            if isinstance(w, Slider):
                w.color = C["accent"] if on else C["muted"]
                w.draw()

    def _set(self, k, v):
        d = self.mod["params"][k]
        self.slot["p"][k] = v
        val = v if isinstance(v, str) else num(v)
        self.app.cmd(f"chain s{self.s} {self.i} {d['name']} {val}", key=("p", self.s, self.i, k))

    def load(self, slot):
        self.slot = slot
        for k, w in enumerate(self.ctrls):
            v = slot["p"][k]
            if isinstance(w, Slider):
                if not w.dragging:
                    w.set(v)
            else:
                w.set(int(v))
        self.apply_bypass(slot["on"])

    def live(self, cpu, gr, gr_peak):
        self.cpu.config(text=f"{cpu:.2f}% cpu" if cpu > 0 else "idle")
        if self.gr:
            self.gr.set(gr)
            self.gr_text.config(text=f"{gr:5.1f} dB   pk {gr_peak:5.1f}")


def d_choice(mod, k, idx):
    """Choice index -> name for the command line."""
    return mod["params"][k]["choices"][idx]


class StripView:
    SOURCES = ["spkL", "spkR", "genA", "genB"]

    def __init__(self, app, parent):
        self.app = app
        self.s = 0
        self.cards = []
        self.sig = None
        io, _, body = card(parent, "Input & output")
        io.pack(fill="x", pady=(0, px(10)))
        cols = tk.Frame(body, bg=C["card"])
        cols.pack(fill="x")
        cols.columnconfigure(0, weight=1, uniform="io")
        cols.columnconfigure(1, weight=1, uniform="io")
        left = tk.Frame(cols, bg=C["card"])
        left.grid(row=0, column=0, sticky="nsew", padx=(0, px(16)))
        right = tk.Frame(cols, bg=C["card"])
        right.grid(row=0, column=1, sticky="nsew")
        label(left, "input mix (route in)", fg=C["dim"], font=FONT_S).pack(anchor="w")
        self.inputs = []
        for src, name in enumerate(self.SOURCES):
            sl = Slider(left, f"from {name}", -60, 24, -60, lambda v, src=src: self._route_in(src, v), unit="dB",
                        off_at_min=True, label_w=74, value_w=62,
                        tip="Leftmost = not connected. Click a slider track to connect.")
            sl.pack(fill="x")
            self.inputs.append(sl)
        label(right, "strip", fg=C["dim"], font=FONT_S).pack(anchor="w")
        self.gain = Slider(right, "gain", -60, 24, 0, lambda v: self._strip("gain", num(v)), unit="dB", default=0,
                           label_w=48, value_w=62)
        self.gain.pack(fill="x")
        self.delay = Slider(right, "delay", 0, 4800, 0, lambda v: self._strip("delay", f"{v:.0f}"), step=True,
                            unit="smp", default=0, label_w=48, value_w=100,
                            fmt=lambda v: f"{v:.0f} smp  {v / self.app.fs * 1000:.2f} ms",
                            tip="Delay after the chain, up to 100 ms (jumps, not smoothed)")
        self.delay.pack(fill="x")
        row = tk.Frame(right, bg=C["card"])
        row.pack(fill="x", pady=(px(6), 0))
        self.pol = Btn(row, "Ø  invert", lambda: self._strip("pol", "norm" if self.pol.active else "inv",
                                                                       toggle=self.pol),
                       on_color=C["orange"], tip="Polarity")
        self.pol.pack(side="left")
        self.mute = Btn(row, "mute", lambda: self._strip("mute", "off" if self.mute.active else "on",
                                                         toggle=self.mute), on_color=C["red"])
        self.mute.pack(side="left", padx=px(6))

        ch = tk.Frame(parent, bg=C["panel"])
        ch.pack(fill="x", pady=(px(4), px(8)))
        self.chain_title = tk.Label(ch, text="Effect chain", bg=C["panel"], fg=C["text"], font=FONT_T)
        self.chain_title.pack(side="left")
        Btn(ch, "clear", self._clear, kind="danger", tip="Remove every effect from this strip").pack(side="right")
        self.add = Dropdown(ch, [], None, self._add, kind="accent", text="+  Add effect")
        self.add.pack(side="right", padx=px(6))
        self.slots = tk.Frame(parent, bg=C["panel"])
        self.slots.pack(fill="x")

    def set_modules(self, mods):
        names = [m["name"] for m in mods]
        labels = [f"{m['name']}  —  {m['help']}" for m in mods]
        self.add.set_options(names, labels)

    def _route_in(self, src, v):
        val = "off" if v <= -60 else num(v)
        st = self.app.state
        if st:
            st["route_in"][self.s][src] = None if v <= -60 else v
        self.app.cmd(f"route in s{self.s} {self.SOURCES[src]} {val}", key=("rin", self.s, src))

    def _strip(self, what, val, toggle=None):
        if toggle is not None:
            toggle.set_active(not toggle.active)
        self.app.cmd(f"strip s{self.s} {what} {val}", key=("strip", self.s, what))
        st = self.app.state
        if st:
            sp = st["strips"][self.s]
            if what == "gain":
                sp["gain"] = float(val)
            elif what == "delay":
                sp["delay"] = int(val)
            elif what == "pol":
                sp["inv"] = int(val == "inv")
            elif what == "mute":
                sp["mute"] = int(val == "on")
            self.app.update_overview()

    def _add(self, i):
        self.app.cmd(f"chain s{self.s} add {self.add.options[i]}", refresh=True)

    def _clear(self):
        st = self.app.state
        if st and st["strips"][self.s]["chain"]:
            if messagebox.askyesno("Clear chain", f"Remove all effects from s{self.s}?", parent=self.app):
                self.app.cmd(f"chain s{self.s} clear", refresh=True)

    def load(self, s, st, force=False):
        self.s = s
        sp = st["strips"][s]
        self.delay.hi = float(st.get("max_delay", 4800))
        for src, sl in enumerate(self.inputs):
            g = st["route_in"][s][src]
            if not sl.dragging:
                sl.default = 0.0 if src == s else -60.0
                sl.set(-60 if g is None else g)
        if not self.gain.dragging:
            self.gain.set(sp["gain"])
        if not self.delay.dragging:
            self.delay.set(sp["delay"])
        self.pol.set_active(sp["inv"])
        self.mute.set_active(sp["mute"])
        chain = sp["chain"]
        self.chain_title.config(text=f"Effect chain   s{s}   {len(chain)}/8")
        sig = (s, tuple((c["id"], c["type"]) for c in chain))
        if force or sig != self.sig:
            self.sig = sig
            for w in self.slots.winfo_children():
                w.destroy()
            self.cards = []
            if not chain:
                tk.Label(self.slots, text="No effects on this strip.  Use  + Add effect  to insert one.",
                         bg=C["panel"], fg=C["dim"], font=FONT, pady=px(20)).pack(fill="x")
            for i, slot in enumerate(chain):
                mod = self.app.modules.get(slot["type"])
                if mod:
                    self.cards.append(SlotCard(self, self.slots, s, i, len(chain), slot, mod))
        else:
            for c, slot in zip(self.cards, chain):
                c.load(slot)

    def live(self, slots):
        for c, v in zip(self.cards, slots):
            c.live(*v)


# ============================================================================
# Main window
# ============================================================================
class App(tk.Tk):
    def __init__(self, port=None, autoconnect=True):
        _set_dpi_awareness()
        super().__init__()
        global _scale
        _scale = max(1.0, self.winfo_fpixels("1i") / 96.0)
        self.title("ESP32-S3 Audio Lab")
        self.configure(bg=C["bg"])
        sw, sh = self.winfo_screenwidth(), self.winfo_screenheight()
        w, h = min(px(1400), sw - px(40)), min(px(900), sh - px(100))
        self.geometry(f"{w}x{h}+{(sw - w) // 2}+{max(0, (sh - h) // 2 - px(30))}")
        self.minsize(min(px(1150), w), min(px(640), h))
        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure("Lab.Vertical.TScrollbar", background=C["card2"], troughcolor=C["panel"],
                        bordercolor=C["panel"], arrowcolor=C["muted"], lightcolor=C["card2"],
                        darkcolor=C["card2"], gripcount=0)
        style.map("Lab.Vertical.TScrollbar", background=[("active", C["line"])])

        self.uiq = queue.Queue()
        self.link = Link(self.post)
        self.link.on_log = self.log_reply
        self.link.on_error = self.on_link_error
        self.link.on_reset = self.on_board_reset
        self.connected = False
        self.modules = {}
        self.state = None
        self.fs = 48000.0
        self.cur = 0
        self.history, self.hist_i = [], 0
        self.flash_job = None
        self.scenes = []

        self._build()
        self.refresh_ports(prefer=port)
        self.bind_all("<MouseWheel>", self._wheel)
        self.protocol("WM_DELETE_WINDOW", self._quit)
        self.after(20, self._pump)
        self._last_tick = time.time()
        self.after(33, self._animate)
        if autoconnect and self.port_dd.options:
            self.after(200, self.connect)

    # ---------------------------------------------------------------- threads
    def post(self, fn, *args):
        self.uiq.put((fn, args))

    def _pump(self):
        try:
            while True:
                fn, args = self.uiq.get_nowait()
                try:
                    fn(*args)
                except Exception as e:            # keep the UI alive; show what broke
                    self.log_line(f"GUI error in {getattr(fn, '__name__', fn)}: {e!r}", "err")
        except queue.Empty:
            pass
        self.after(20, self._pump)

    def _animate(self):
        now = time.time()
        dt, self._last_tick = now - self._last_tick, now
        for m in self.meters:
            m.tick(dt)
        self.after(33, self._animate)

    # ------------------------------------------------------------------ build
    def _build(self):
        # top bar
        top = tk.Frame(self, bg=C["panel"], highlightthickness=0)
        top.pack(fill="x")
        inner = tk.Frame(top, bg=C["panel"])
        inner.pack(fill="x", padx=px(12), pady=px(8))
        tk.Label(inner, text="Audio Lab", bg=C["panel"], fg=C["text"], font=("Segoe UI Semibold", 14)).pack(
            side="left")
        tk.Label(inner, text="ESP32-S3", bg=C["panel"], fg=C["dim"], font=FONT).pack(side="left",
                                                                                      padx=(px(6), px(16)))
        self.port_dd = Dropdown(inner, [], None, lambda i: None, width=24)
        self.port_dd.pack(side="left")
        Btn(inner, "↻", self.refresh_ports, padx=6, tip="Rescan COM ports").pack(side="left", padx=px(4))
        self.conn_btn = Btn(inner, "Connect", self.toggle_connect, kind="accent", padx=14)
        self.conn_btn.pack(side="left", padx=px(4))
        self.conn_dot = tk.Label(inner, text="●", bg=C["panel"], fg=C["dim"], font=FONT_H)
        self.conn_dot.pack(side="left", padx=(px(10), 0))
        self.conn_lbl = tk.Label(inner, text="not connected", bg=C["panel"], fg=C["muted"], font=FONT)
        self.conn_lbl.pack(side="left", padx=(px(4), px(16)))

        Btn(inner, "Reload", self.reload_all, padx=10, tip="Re-read the whole setup from the board").pack(
            side="right")
        Btn(inner, "Reset counters", lambda: self.cmd("reset"), padx=10,
            tip="Clear meters, CPU peak, clip and overflow counters").pack(side="right", padx=px(6))
        self.chips = {}
        chipbar = tk.Frame(inner, bg=C["panel"])
        chipbar.pack(side="right", padx=px(10))
        for key, text in (("spk", "speaker"), ("mic", "mic"), ("clock", "clock"), ("clip", "clips"),
                          ("ovf", "overflows")):
            f = tk.Frame(chipbar, bg=C["card"], highlightthickness=1, highlightbackground=C["line"])
            f.pack(side="left", padx=px(3))
            dot = tk.Label(f, text="●", bg=C["card"], fg=C["dim"], font=FONT_S)
            dot.pack(side="left", padx=(px(6), 0))
            lbl = tk.Label(f, text=text, bg=C["card"], fg=C["muted"], font=FONT_S, padx=px(4), pady=px(2))
            lbl.pack(side="left", padx=(0, px(4)))
            self.chips[key] = (dot, lbl)
        self.cpu_canvas = tk.Canvas(chipbar, width=px(170), height=px(20), bg=C["panel"], highlightthickness=0)
        self.cpu_canvas.pack(side="left", padx=px(6))
        self._draw_cpu(0, 0)

        self.status = tk.Label(self, text="", bg=C["bg"], fg=C["muted"], font=FONT, anchor="w", padx=px(14))
        self.status.pack(fill="x")

        # bottom console (packed before the body so it keeps its height)
        con = tk.Frame(self, bg=C["panel"])
        con.pack(side="bottom", fill="x")
        self.log = tk.Text(con, height=7, bg=C["panel"], fg=C["muted"], font=MONO, relief="flat", bd=0,
                           padx=px(12), pady=px(6), insertbackground=C["text"], wrap="none", state="disabled")
        self.log.tag_configure("cmd", foreground=C["accent"])
        self.log.tag_configure("out", foreground=C["text"])
        self.log.tag_configure("err", foreground=C["red"])
        self.log.tag_configure("info", foreground=C["dim"])
        self.log.pack(fill="x")
        erow = tk.Frame(con, bg=C["card"])
        erow.pack(fill="x")
        tk.Label(erow, text="lab>", bg=C["card"], fg=C["accent"], font=MONO, padx=px(10)).pack(side="left")
        self.entry = tk.Entry(erow, bg=C["card"], fg=C["text"], insertbackground=C["text"], relief="flat",
                              font=MONO, highlightthickness=0)
        self.entry.pack(side="left", fill="x", expand=True, ipady=px(4))
        self.entry.bind("<Return>", self._entry_cmd)
        self.entry.bind("<Up>", lambda e: self._hist(-1))
        self.entry.bind("<Down>", lambda e: self._hist(1))
        tk.Label(erow, text="type any console command  ·  help  ·  ↑↓ history", bg=C["card"],
                 fg=C["dim"], font=FONT_S, padx=px(10)).pack(side="right")

        body = tk.Frame(self, bg=C["bg"])
        body.pack(fill="both", expand=True, padx=px(10), pady=(0, px(8)))

        # left sidebar
        side = ScrollArea(body, C["bg"])
        side.pack(side="left", fill="y")
        side.canvas.config(width=px(350))
        sb = side.inner
        self._build_routing(sb)
        self._build_gens(sb)
        self._build_scenes(sb)

        # right: meters + strip overview
        right = tk.Frame(body, bg=C["bg"], width=px(330))
        right.pack(side="right", fill="y", padx=(px(10), 0))
        self._build_meters(right)
        self._build_overview(right)

        # centre: strip tabs + strip editor
        centre = tk.Frame(body, bg=C["panel"], highlightthickness=1, highlightbackground=C["line"])
        centre.pack(side="left", fill="both", expand=True, padx=(px(10), 0))
        tabs = tk.Frame(centre, bg=C["panel"])
        tabs.pack(fill="x", padx=px(12), pady=(px(10), px(6)))
        tk.Label(tabs, text="Strip", bg=C["panel"], fg=C["muted"], font=FONT_H).pack(side="left",
                                                                                     padx=(0, px(8)))
        self.tabs = []
        for s in range(4):
            b = Btn(tabs, f"s{s}", lambda s=s: self.select_strip(s), padx=16, pady=4, font=FONT_B)
            b.pack(side="left", padx=(0, px(4)))
            self.tabs.append(b)
        tk.Label(tabs, text="input mix → chain → delay → gain / polarity / mute", bg=C["panel"],
                 fg=C["dim"], font=FONT_S).pack(side="right")
        self.strip_area = ScrollArea(centre, C["panel"])
        self.strip_area.pack(fill="both", expand=True, padx=(px(12), px(2)), pady=(0, px(8)))
        self.strip_view = StripView(self, self.strip_area.inner)
        self.tabs[0].set_active(True)
        self.strip_area.inner.config(padx=0)

    def _build_routing(self, parent):
        outer, _, body = card(parent, "Routing")
        outer.pack(fill="x", pady=(0, px(10)))
        label(body, "presets (reset the input mix to s0←spkL, s1←spkR, s2←genA, s3←genB)",
              fg=C["dim"], font=FONT_S, wraplength=px(320), justify="left").pack(anchor="w")
        grid = tk.Frame(body, bg=C["card"])
        grid.pack(fill="x", pady=(px(4), px(8)))
        for k, (name, desc) in enumerate(PRESETS):
            b = Btn(grid, name, lambda n=name: self.cmd(f"preset {n}", refresh=True), padx=4, tip=desc)
            b.grid(row=k // 4, column=k % 4, sticky="ew", padx=(0, px(3)), pady=(0, px(3)))
        for c in range(4):
            grid.columnconfigure(c, weight=1)
        head = tk.Frame(body, bg=C["card"])
        head.pack(fill="x")
        label(head, "outputs to Windows (dB)", fg=C["dim"], font=FONT_S).pack(side="left")
        Btn(head, "clear", lambda: self.cmd("route clear", refresh=True), kind="danger", padx=6, pady=0,
            font=FONT_S).pack(side="right")
        mat = tk.Frame(body, bg=C["card"])
        mat.pack(anchor="w", pady=(px(4), 0))
        nodes = ["spkL", "spkR", "genA", "genB", "s0", "s1", "s2", "s3"]
        for n, name in enumerate(nodes):
            tk.Label(mat, text=name, bg=C["card"], fg=C["muted"], font=FONT_S).grid(row=0, column=n + 1)
        self.out_tiles = []
        for o, oname in enumerate(("micL", "micR")):
            tk.Label(mat, text=oname, bg=C["card"], fg=C["text"], font=FONT_B, padx=px(4)).grid(row=o + 1, column=0,
                                                                                               sticky="w")
            row = []
            for n, name in enumerate(nodes):
                t = Tile(mat, lambda v, o=o, n=n: self._route_out(o, n, v),
                         tip=f"{oname} ← {name}: click = connect/disconnect, wheel = ±1 dB, "
                             f"right-click = type a gain")
                t.grid(row=o + 1, column=n + 1, padx=1, pady=1)
                row.append(t)
            self.out_tiles.append(row)

    def _route_out(self, o, n, v):
        node = ["spkL", "spkR", "genA", "genB", "s0", "s1", "s2", "s3"][n]
        if self.state:
            self.state["route_out"][o][n] = v
        self.cmd(f"route out {'LR'[o]} {node} {'off' if v is None else num(v)}", key=("rout", o, n))

    def _build_gens(self, parent):
        outer, _, body = card(parent, "Generators")
        outer.pack(fill="x", pady=(0, px(10)))
        self.gens = [GenPanel(self, body, 0), GenPanel(self, body, 1)]

    def _build_scenes(self, parent):
        outer, head, body = card(parent, "Scenes")
        outer.pack(fill="x", pady=(0, px(10)))
        Btn(head, "↻", self.reload_scenes, padx=6, tip="Re-read the scene list").pack(side="right")
        self.scene_list = tk.Listbox(body, height=5, bg=C["card2"], fg=C["text"], selectbackground=C["accent"],
                                     selectforeground=C["dark"], highlightthickness=0, bd=0, font=FONT,
                                     activestyle="none")
        self.scene_list.pack(fill="x")
        self.scene_list.bind("<<ListboxSelect>>", self._scene_pick)
        self.scene_list.bind("<Double-Button-1>", lambda e: self._scene("load"))
        row = tk.Frame(body, bg=C["card"])
        row.pack(fill="x", pady=(px(6), 0))
        label(row, "name").pack(side="left")
        self.scene_name = tk.Entry(row, bg=C["card2"], fg=C["text"], insertbackground=C["text"], relief="flat",
                                   font=FONT, highlightthickness=1, highlightbackground=C["line"],
                                   highlightcolor=C["accent"])
        self.scene_name.pack(side="left", fill="x", expand=True, padx=px(6), ipady=px(2))
        row2 = tk.Frame(body, bg=C["card"])
        row2.pack(fill="x", pady=(px(6), 0))
        Btn(row2, "Load", lambda: self._scene("load"), kind="accent").pack(side="left")
        Btn(row2, "Save", lambda: self._scene("save"),
            tip="Save the whole setup to flash. 'boot' is loaded at power-up.").pack(side="left", padx=px(4))
        Btn(row2, "Delete", lambda: self._scene("del"), kind="danger").pack(side="left")
        self.scene_force = tk.BooleanVar(value=False)
        tk.Checkbutton(row2, text="while streaming", variable=self.scene_force, bg=C["card"], fg=C["muted"],
                       selectcolor=C["card2"], activebackground=C["card"], activeforeground=C["text"],
                       font=FONT_S, bd=0, highlightthickness=0).pack(side="right")
        label(body, "Saving while audio streams stalls the DSP for tens of ms (audible glitch), so the board "
                    "refuses unless 'while streaming' is ticked.", fg=C["dim"], font=FONT_S, wraplength=px(320),
              justify="left").pack(anchor="w", pady=(px(4), 0))

    def _build_meters(self, parent):
        outer, head, body = card(parent, "Levels")
        outer.pack(fill="x")
        label(head, "dBFS, click = clear hold", fg=C["dim"], font=FONT_S).pack(side="right")
        row = tk.Frame(body, bg=C["card"])
        row.pack(fill="x")
        Scale(row, height=230).pack(side="left")
        self.meters = []
        self.node_meters = []
        groups = (("in", ["spkL", "spkR", "genA", "genB"]), ("strips", ["s0", "s1", "s2", "s3"]),
                  ("out", ["micL", "micR"]))
        for gi, (gname, names) in enumerate(groups):
            g = tk.Frame(row, bg=C["card"])
            g.pack(side="left", padx=(px(4) if gi else 0, 0))
            mrow = tk.Frame(g, bg=C["card"])
            mrow.pack()
            for name in names:
                m = Meter(mrow, name, height=230)
                m.pack(side="left")
                self.meters.append(m)
            tk.Frame(g, bg=C["line"], height=1).pack(fill="x", padx=px(4))
            label(g, gname, fg=C["dim"], font=FONT_S).pack()

    def _build_overview(self, parent):
        outer, _, body = card(parent, "Strips")
        outer.pack(fill="x", pady=(px(10), 0))
        self.overview = []
        for s in range(4):
            row = tk.Frame(body, bg=C["card"], cursor="hand2")
            row.pack(fill="x", pady=px(2))
            name = tk.Label(row, text=f"s{s}", bg=C["card2"], fg=C["text"], font=FONT_B, width=3)
            name.pack(side="left")
            info = tk.Label(row, text="", bg=C["card"], fg=C["muted"], font=FONT_S, anchor="w", justify="left",
                            wraplength=px(260))
            info.pack(side="left", fill="x", expand=True, padx=px(8))
            for w in (row, name, info):
                w.bind("<Button-1>", lambda e, s=s: self.select_strip(s))
            self.overview.append((name, info))
        self.totals = label(body, "", fg=C["dim"], font=FONT_S, anchor="w", justify="left", wraplength=px(300))
        self.totals.pack(fill="x", pady=(px(6), 0))

    # ------------------------------------------------------------ connection
    def refresh_ports(self, prefer=None):
        ports = sorted(serial.tools.list_ports.comports(), key=lambda p: (p.vid != CP210X_VID, p.device))
        names = [p.device for p in ports]
        labels = [f"{p.device}   {p.description}" for p in ports]
        self.port_dd.set_options(names, labels)
        idx = 0 if names else None
        if prefer and prefer in names:
            idx = names.index(prefer)
        elif prefer:
            names.append(prefer)
            self.port_dd.set_options(names, labels + [prefer])
            idx = len(names) - 1
        self.port_dd.set(idx)

    def toggle_connect(self):
        if self.connected:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        if self.port_dd.index is None:
            self.flash("No serial port found - is the UART (CP2102) USB port plugged in?", err=True)
            return
        port = self.port_dd.options[self.port_dd.index]
        try:
            self.link.open(port)
        except (serial.SerialException, OSError) as e:
            self.flash(f"Cannot open {port}: {e}", err=True)
            return
        self.connected = True
        self.port = port
        self._set_conn("connecting", C["yellow"])
        self.conn_btn.config(text="Disconnect")
        self.link.send("dump modules", cb=self._on_modules, log=False)

    def disconnect(self, msg=None):
        self.link.close()
        self.connected = False
        self.conn_btn.config(text="Connect")
        self._set_conn(msg or "not connected", C["red"] if msg else C["dim"])

    def _set_conn(self, text, color):
        self.conn_dot.config(fg=color)
        self.conn_lbl.config(text=text)

    def on_link_error(self, msg):
        self.disconnect(f"lost {self.port}")
        self.flash(f"Serial error: {msg}", err=True)

    def on_board_reset(self):
        self.flash("The board restarted - reloading its setup")
        self.after(2500, self.reload_all)

    def _on_modules(self, ok, text):
        d = find_json(text)
        if not d or "modules" not in d:
            self.log_line(text, "err")
            self.disconnect("no 'dump' command")
            messagebox.showerror("Firmware too old",
                                 "The board answered but has no 'dump' command.\n\n"
                                 "Flash the current firmware (idf.py -p COMx flash) and connect again.",
                                 parent=self)
            return
        mods = d["modules"]
        self.modules = {m["name"]: m for m in mods}
        self.strip_view.set_modules(mods)
        self._set_conn(f"connected  {self.port}", C["green"])
        self.log_line(f"connected to {self.port}: {len(mods)} modules ({', '.join(self.modules)})", "info")
        self.reload_all()
        self.link.poll = ("dump live", self._on_live)

    def reload_all(self):
        self.reload_state()
        self.reload_scenes()

    def reload_state(self):
        if self.connected:
            self.link.send("dump state", cb=self._on_state, log=False)

    def reload_scenes(self):
        if self.connected:
            self.link.send("scene", cb=self._on_scenes, log=False)

    # ----------------------------------------------------------------- state
    def _on_state(self, ok, text):
        d = find_json(text)
        if not d:
            self.flash("Could not read the board state", err=True)
            return
        self.state = d
        self.fs = d.get("max_delay", 4800) * 10.0
        for o in range(2):
            for n in range(8):
                self.out_tiles[o][n].set(d["route_out"][o][n])
        for g, gp in enumerate(self.gens):
            gp.load(d["gens"][g])
        self.strip_view.load(self.cur, d)
        self.update_overview()

    def update_overview(self):
        d = self.state
        if not d:
            return
        for s, (name, info) in enumerate(self.overview):
            sp = d["strips"][s]
            ins = [StripView.SOURCES[i] for i, g in enumerate(d["route_in"][s]) if g is not None]
            fx = " › ".join(c["type"] + ("" if c["on"] else " (off)") for c in sp["chain"]) or "no effects"
            flags = []
            if sp["mute"]:
                flags.append("MUTED")
            if sp["inv"]:
                flags.append("Ø")
            if sp["delay"]:
                flags.append(f"delay {sp['delay']}")
            outs = [("micL", "micR")[o] for o in range(2) if d["route_out"][o][4 + s] is not None]
            info.config(text=f"{'+'.join(ins) or 'no input'} → {fx} → {sp['gain']:+.1f} dB "
                             f"{' '.join(flags)}  → {', '.join(outs) or 'not routed'}")
            name.config(bg=C["accent"] if s == self.cur else C["card2"],
                        fg=C["dark"] if s == self.cur else C["text"])
            self.tabs[s].config(text=f"s{s} · {len(sp['chain'])} fx" if sp["chain"] else f"s{s}")

    def select_strip(self, s):
        self.cur = s
        for k, b in enumerate(self.tabs):
            b.set_active(k == s)
        if self.state:
            self.strip_view.load(s, self.state)
            self.update_overview()
        self.strip_area.canvas.yview_moveto(0)

    def _on_live(self, ok, text):
        d = find_json(text)
        if not d:
            return
        for m, (pk, rms) in zip(self.meters, d["nodes"] + d["out"]):
            m.feed(pk, rms)
        self._chip("spk", d["spk"], "speaker streaming" if d["spk"] else "speaker idle")
        self._chip("mic", d["mic"], "mic streaming" if d["mic"] else "mic idle")
        self._chip("clock", d["host_clock"], "host clock" if d["host_clock"] else "local clock",
                   color=C["green"] if d["host_clock"] else C["muted"])
        clips = d["clip"][0] + d["clip"][1]
        self._chip("clip", True, f"clips {d['clip'][0]}/{d['clip'][1]}", color=C["red"] if clips else C["green"])
        ovf = d["spk_ovf"] + d["ticks_missed"] + d["fifo_ovf"]
        self._chip("ovf", True, f"ovf {d['spk_ovf']}/{d['ticks_missed']}/{d['fifo_ovf']}",
                   color=C["yellow"] if ovf else C["green"])
        self._draw_cpu(d["cpu"], d["cpu_peak"])
        slots = d["slots"]
        self.strip_view.live(slots[self.cur])
        tot = [sum(v[0] for v in st) for st in slots]
        self.totals.config(text="chain CPU  " + "   ".join(f"s{s} {t:.1f}%" for s, t in enumerate(tot)))

    def _chip(self, key, on, text, color=None):
        dot, lbl = self.chips[key]
        dot.config(fg=(color or C["green"]) if on else C["dim"])
        lbl.config(text=text, fg=C["text"] if on else C["muted"])

    def _draw_cpu(self, avg, peak):
        c = self.cpu_canvas
        c.delete("all")
        w, h = px(170), px(20)
        c.create_rectangle(0, 0, w, h, fill=C["card"], outline=C["line"])
        col = C["green"] if avg < 50 else (C["yellow"] if avg < 80 else C["red"])
        c.create_rectangle(1, 1, 1 + (w - 2) * min(avg, 100) / 100, h - 1, fill=col, outline="")
        xp = 1 + (w - 2) * min(peak, 100) / 100
        c.create_line(xp, 1, xp, h - 1, fill=C["orange"], width=2)
        c.create_text(px(6), h // 2, text=f"DSP {avg:.1f}%   peak {peak:.1f}%", anchor="w", fill=C["text"],
                      font=FONT_S)

    # ---------------------------------------------------------------- scenes
    def _on_scenes(self, ok, text):
        self.scene_list.delete(0, "end")
        found = re.findall(r"^\s+([A-Za-z0-9_-]+)\s+(\d+) B(.*)$", text, re.M)
        for name, size, boot in found:
            self.scene_list.insert("end", f"{name}{'   (power-up)' if boot.strip() else ''}")
        if not found:
            self.scene_list.insert("end", "no saved scenes")
            self.scene_list.itemconfigure(0, fg=C["dim"], selectbackground=C["card2"], selectforeground=C["dim"])
        self.scenes = [f[0] for f in found]

    def _scene_pick(self, _e):
        sel = self.scene_list.curselection()
        if sel and sel[0] < len(self.scenes):
            self.scene_name.delete(0, "end")
            self.scene_name.insert(0, self.scene_list.get(sel[0]).split()[0])

    def _scene(self, op):
        name = self.scene_name.get().strip()
        if not re.fullmatch(r"[A-Za-z0-9_-]{1,15}", name):
            self.flash("Scene names: 1-15 characters of A-Z a-z 0-9 _ -", err=True)
            return
        if op == "del" and not messagebox.askyesno("Delete scene", f"Delete scene '{name}' from flash?",
                                                    parent=self):
            return
        force = " force" if self.scene_force.get() and op != "load" else ""

        def done(ok, out):
            if ok:
                self.flash(first_line(out))
            if op == "load":
                self.reload_state()
            else:
                self.reload_scenes()
        self.cmd(f"scene {op} {name}{force}", cb=done)

    # --------------------------------------------------------------- commands
    def cmd(self, text, key=None, refresh=False, cb=None):
        if not self.connected:
            self.flash("Not connected", err=True)
            return

        def done(ok, out):
            if not ok:
                self.flash(first_line(out), err=True)
            if cb:
                cb(ok, out)
            if refresh:
                self.reload_state()
        self.link.send(text, cb=done, key=key)

    def _entry_cmd(self, _e):
        text = self.entry.get().strip()
        if not text:
            return
        self.entry.delete(0, "end")
        self.history.append(text)
        self.hist_i = len(self.history)
        if not self.connected:
            self.flash("Not connected", err=True)
            return
        self.link.send(text, cb=lambda ok, out: (self.reload_state(), self.reload_scenes()))

    def _hist(self, d):
        if not self.history:
            return
        self.hist_i = min(max(self.hist_i + d, 0), len(self.history))
        self.entry.delete(0, "end")
        if self.hist_i < len(self.history):
            self.entry.insert(0, self.history[self.hist_i])

    # ---------------------------------------------------------------- logging
    def log_line(self, text, tag="out"):
        self.log.config(state="normal")
        self.log.insert("end", text + "\n", tag)
        lines = int(self.log.index("end-1c").split(".")[0])
        if lines > 3000:
            self.log.delete("1.0", f"{lines - 3000}.0")
        self.log.see("end")
        self.log.config(state="disabled")

    def log_reply(self, cmd, ok, text):
        if cmd is not None:
            self.log_line(f"lab> {cmd}", "cmd")
        if text.strip():
            self.log_line(text.rstrip(), "out" if ok else "err")

    def flash(self, msg, err=False):
        self.status.config(text=msg, fg=C["red"] if err else C["green"])
        if self.flash_job:
            self.after_cancel(self.flash_job)
        self.flash_job = self.after(6000, lambda: self.status.config(text=""))

    # ------------------------------------------------------------------ input
    def _wheel(self, e):
        try:
            w = self.winfo_containing(e.x_root, e.y_root)
        except (KeyError, tk.TclError):
            return
        ctl = None
        while w is not None:
            if ctl is None and hasattr(w, "_wheel"):
                ctl = w
            if hasattr(w, "_scroll"):
                if ctl is not None and (e.state & 0x4 or not w._can_scroll()):
                    ctl._wheel(e)
                else:
                    w._scroll(e)
                return
            w = w.master
        if ctl is not None:
            ctl._wheel(e)

    def _quit(self):
        self.link.close()
        self.destroy()


def _set_dpi_awareness():
    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except (AttributeError, OSError):
        pass


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", help="console COM port (default: the CP210x one)")
    p.add_argument("--no-connect", action="store_true", help="start without connecting")
    args = p.parse_args()
    App(args.port, autoconnect=not args.no_connect).mainloop()


if __name__ == "__main__":
    main()
