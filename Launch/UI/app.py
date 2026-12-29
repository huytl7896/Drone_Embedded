#!/usr/bin/env python3
"""Aeroloop Flight Desk: native desktop remote for local Betaflight SITL."""
from __future__ import annotations

import argparse
import math
import os
from pathlib import Path
from queue import Empty, Queue
import subprocess
import time
import tkinter as tk
from tkinter import messagebox, ttk

from transport import Controller, simulator_available

ROOT = Path(__file__).resolve().parents[2]
FLOW = os.environ.get('AEROLOOP_FLOW') == '1'
ALTITUDE = os.environ.get('AEROLOOP_ALTITUDE') == '1'
BG = '#0b1019'
CARD = '#141d2b'
EDGE = '#263448'
TEXT = '#e8eef8'
MUTED = '#8c9bb1'
CYAN = '#48d8ce'
ORANGE = '#ffb45c'
RED = '#ff6b7d'
FONT = 'DejaVu Sans'
MOVE_SPANS = {'Precision': 200, 'Normal': 350, 'Fast': 500}
FOLLOW_MESSAGE = ('camera { name: "user_camera" track { name: "iris_demo" '
                  'static: false min_dist: 0.35 max_dist: 100000 '
                  'use_model_frame: true inherit_yaw: false '
                  'xyz { x: -2.5 y: -2.5 z: 1.8 } } }')


def label(parent, text='', size=10, color=TEXT, bold=False, **kwargs):
    return tk.Label(parent, text=text, bg=parent['bg'], fg=color,
                    font=(FONT, size, 'bold' if bold else 'normal'), **kwargs)


def button(parent, text, command, accent=False, danger=False):
    color = RED if danger else CYAN if accent else EDGE
    return tk.Button(parent, text=text, command=command, bg=color,
                     fg=BG if accent or danger else TEXT, relief='flat', bd=0,
                     activebackground=color, activeforeground=BG,
                     disabledforeground='#627087', font=(FONT, 10, 'bold'),
                     cursor='hand2', padx=16, pady=11, takefocus=False)


class Pad(tk.Canvas):
    def __init__(self, parent, title, subtitle, command):
        super().__init__(parent, bg=CARD, highlightthickness=0, width=290, height=295)
        self.title, self.subtitle, self.command = title, subtitle, command
        self.x = self.y = 0.0
        self.dragging = False
        self.bind('<Configure>', lambda event: self.draw())
        self.bind('<Button-1>', self.start)
        self.bind('<B1-Motion>', self.motion)
        self.bind('<ButtonRelease-1>', lambda event: self.reset())
        self.bind('<FocusOut>', lambda event: self.reset() if self.dragging else None)

    def geometry(self):
        w, h = max(self.winfo_width(), 290), max(self.winfo_height(), 295)
        margin = 85 if getattr(self, 'bottom_hint', '') else 56
        return w / 2, h / 2 + 10, min(w / 2 - 32, h / 2 - margin)

    def start(self, event):
        self.focus_set()
        self.dragging = True
        self.drag(event)

    def motion(self, event):
        if self.dragging:
            self.drag(event)

    def drag(self, event):
        self.dragging = True
        cx, cy, radius = self.geometry()
        x = (event.x - cx) / radius
        y = (event.y - cy) / radius
        length = max(1, (x*x + y*y) ** .5)
        self.x, self.y = x / length, y / length
        self.draw()
        self.command(self.x, self.y)

    def reset(self, notify=True):
        self.dragging = False
        self.x = 0
        self.y = getattr(self, 'rest_y', 0)
        self.draw()
        if notify:
            self.command(self.x, self.y)

    def show(self, x, y=0):
        self.x, self.y = x, y
        self.draw()

    def draw(self):
        self.delete('all')
        w = max(self.winfo_width(), 290)
        cx, cy, r = self.geometry()
        self.create_text(22, 22, text=self.title, anchor='w', fill=TEXT, font=(FONT, 11, 'bold'))
        self.create_text(22, 44, text=self.subtitle, anchor='w', fill=MUTED, font=(FONT, 8))
        for scale in (1, .68, .34):
            rr = r * scale
            self.create_oval(cx-rr, cy-rr, cx+rr, cy+rr, outline=EDGE, width=1)
        self.create_line(cx-r, cy, cx+r, cy, fill=EDGE, dash=(3, 5))
        self.create_line(cx, cy-r, cx, cy+r, fill=EDGE, dash=(3, 5))
        label_gap = 32 if getattr(self, 'bottom_hint', '') else 14
        self.create_text(cx-r-label_gap, cy, text=getattr(self, 'left_hint', '−'), fill=MUTED, font=(FONT, 9))
        self.create_text(cx+r+label_gap, cy, text=getattr(self, 'right_hint', '+'), fill=MUTED, font=(FONT, 9))
        x, y = cx+self.x*r, cy+self.y*r
        self.create_line(cx, cy, x, y, fill=CYAN, width=3)
        self.create_oval(x-22, y-22, x+22, y+22, fill='#163c43', outline=CYAN, width=2)
        self.create_oval(x-5, y-5, x+5, y+5, fill=CYAN, outline='')
        self.create_text(cx, cy-r-label_gap, text=getattr(self, 'axis_hint', 'CLIMB' if self.title.startswith('LEFT') else 'FORWARD'),
                         fill=MUTED, font=(FONT, 7))
        if bottom_hint := getattr(self, 'bottom_hint', ''):
            self.create_text(cx, cy+r+label_gap, text=bottom_hint, fill=MUTED, font=(FONT, 8))
        self.create_text(w/2, self.winfo_height()-16,
                         text=getattr(self, 'release_hint', 'Release to brake & hold'),
                         fill=MUTED, font=(FONT, 8))


class AttitudeView(tk.Canvas):
    def __init__(self, parent):
        super().__init__(parent, bg=CARD, width=320, height=295, highlightthickness=0)

    def update_attitude(self, roll, pitch, heading):
        self.delete('all')
        cx, cy = 160, 135
        angle = math.radians(roll)
        slope = math.tan(max(-1.2, min(1.2, angle)))
        height = cy + max(-110, min(110, pitch * 3))
        left = height - 160 * slope
        right = height + 160 * slope
        self.create_rectangle(0, 0, 320, 260, fill='#225775', outline='')
        self.create_polygon(0, left, 320, right, 320, 650, 0, 650, fill='#654c3a')
        self.create_line(0, left, 320, right, fill=TEXT, width=2)
        self.create_line(cx - 40, cy, cx - 12, cy, cx, cy + 8,
                         cx + 12, cy, cx + 40, cy, fill='#ffd36b', width=3)
        self.create_rectangle(0, 260, 320, 295, fill=CARD, outline='')
        self.create_text(cx, 277, text=f'ROLL {roll:+.1f}°   PITCH {pitch:+.1f}°   HDG {heading:03d}°',
                         fill=TEXT, font=(FONT, 10))


class BenchAxis(tk.Canvas):
    """Single-axis input. Spring-return by default; optional sticky mode for RC throttle."""
    def __init__(self, parent, vertical, command, maximum=2000, rest=None, hint=None, sticky=False):
        super().__init__(parent, bg=CARD, highlightthickness=0,
                         width=290, height=195 if vertical else 100)
        self.vertical, self.command = vertical, command
        self.low, self.high = (1000, maximum) if vertical else (1300, 1700)
        self.rest = (1000 if vertical else 1500) if rest is None else rest
        self.hint = hint
        self.sticky = sticky
        self.value = self.rest
        self.dragging = False
        self.bind('<Configure>', lambda event: self.draw())
        self.bind('<Button-1>', self.start)
        self.bind('<B1-Motion>', self.drag)
        self.bind('<ButtonRelease-1>', self.release)
        self.bind('<FocusOut>', self.release)

    def release(self, event=None):
        if self.sticky:
            self.dragging = False
        else:
            self.reset()

    def show(self, value):
        self.value = round(max(self.low, min(self.high, value)))
        self.draw()

    def track(self):
        return (48, 157) if self.vertical else (34, max(35, self.winfo_width()-34))

    def start(self, event):
        self.focus_set()
        self.dragging = True
        self.drag(event)

    def drag(self, event):
        if not self.dragging:
            return
        lo, hi = self.track()
        # Throttle reads Y only; yaw reads X only.
        fraction = ((hi-event.y) if self.vertical else (event.x-lo))/(hi-lo)
        self.value = round(self.low + max(0., min(1., fraction))*(self.high-self.low))
        self.draw()
        self.command(self.value)

    def reset(self, event=None, notify=True):
        self.dragging = False
        self.value = self.rest
        self.draw()
        if notify:
            self.command(self.value)

    def draw(self):
        self.delete('all')
        w = max(290, self.winfo_width())
        lo, hi = self.track()
        fraction = (self.value-self.low)/max(1, self.high-self.low)
        title = 'THROTTLE  ↑↓' if self.vertical else 'YAW  ←→'
        self.create_text(18, 20, text=title, anchor='w', fill=TEXT, font=(FONT, 11, 'bold'))
        self.create_text(w-18, 20, text=str(self.value), anchor='e', fill=CYAN, font=(FONT, 12, 'bold'))
        if self.vertical:
            x, y = w/2, hi-fraction*(hi-lo)
            self.create_line(x, lo, x, hi, fill=EDGE, width=8, capstyle='round')
            self.create_line(x, hi, x, y, fill=CYAN, width=8, capstyle='round')
            self.create_text(x+26, lo, text=str(self.high), anchor='w', fill=MUTED, font=(FONT, 8))
            self.create_text(x+26, hi, text='1000', anchor='w', fill=MUTED, font=(FONT, 8))
            self.create_text(w/2, 180,
                             text=self.hint or ('Sticky (RC throttle) · Space/DISARM = 1000'
                                                if self.sticky else 'Release = minimum throttle'),
                             fill=MUTED, font=(FONT, 8))
        else:
            x, y = lo+fraction*(hi-lo), 52
            self.create_line(lo, y, hi, y, fill=EDGE, width=8, capstyle='round')
            self.create_text(w/2, 82, text=self.hint or 'Release = 1500',
                             fill=MUTED, font=(FONT, 8))
        self.create_oval(x-10, y-10, x+10, y+10, fill=TEXT, outline=CYAN, width=2)


class SplitLeftPad:
    """Adapter exposing separate Throttle and Yaw BenchAxis widgets as left_pad."""
    def __init__(self, throttle_axis, yaw_axis):
        self.throttle_axis = throttle_axis
        self.yaw_axis = yaw_axis
        self.x = 0.0
        self.y = 0.0

    @property
    def dragging(self):
        return self.throttle_axis.dragging or self.yaw_axis.dragging

    def show(self, x, y=0):
        self.x, self.y = x, y
        self.yaw_axis.show(1500 + x * 200)
        if self.throttle_axis.rest == 1000:
            self.throttle_axis.show(1000 + max(0.0, -y) * 1000)
        else:
            self.throttle_axis.show(1500 - y * 500)

    def reset(self):
        self.x = self.y = 0.0
        self.throttle_axis.reset(notify=False)
        self.yaw_axis.reset(notify=False)
        self.throttle_axis.command(self.throttle_axis.rest)
        self.yaw_axis.command(self.yaw_axis.rest)


class Throttle(tk.Canvas):
    def __init__(self, parent, command):
        super().__init__(parent, bg=CARD, highlightthickness=0, height=100)
        self.value, self.command = 1500, command
        self.bind('<Configure>', lambda e: self.draw())
        self.bind('<Button-1>', self.drag)
        self.bind('<B1-Motion>', self.drag)
        self.bind('<ButtonRelease-1>', lambda event: self.set(1500))

    def set(self, value, notify=True):
        self.value = min(2000, max(1000, int(value)))
        self.draw()
        if notify:
            self.command(self.value)

    def drag(self, event):
        self.set(1000 + (event.x-20) / max(1, self.winfo_width()-40)*1000)

    def draw(self):
        self.delete('all')
        w = max(200, self.winfo_width())
        self.create_text(20, 17, text='VERTICAL SPEED', fill=MUTED, anchor='w', font=(FONT, 9, 'bold'))
        self.create_text(w-20, 17, text='HOLD' if self.value == 1500 else f'{(self.value-1500)/5:+.0f}%', fill=CYAN,
                         anchor='e', font=(FONT, 15, 'bold'))
        self.create_line(20, 51, w-20, 51, fill=EDGE, width=8, capstyle='round')
        x = 20+(w-40)*(self.value-1000)/1000
        self.create_line(20, 51, x, 51, fill=CYAN, width=8, capstyle='round')
        self.create_oval(x-9, 42, x+9, 60, fill=TEXT, outline=CYAN, width=2)
        for frac, text in ((0, 'DESCEND'), (.5, 'HOLD'), (1, 'CLIMB')):
            xx = 20+(w-40)*frac
            self.create_text(xx, 78, text=text, fill=MUTED, font=(FONT, 8))


class FlightDesk(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title('Aeroloop · Flight Desk · Gazebo SITL')
        self.geometry('1040x860')
        self.minsize(960, 760)
        self.configure(bg=BG)
        self.events = Queue()
        self.worker = None
        self.connected = self.actual_armed = self.requested_arm = False
        self.arm_aux = None
        self.has_angle = False
        self.has_position_hold = False
        self.has_altitude_hold = False
        self.altitude_ready = False
        self.gps_ready = False
        self.sim_available = False
        self.next_sim_check = 0
        self.keys = set()
        self.pending_key_releases = {}
        self.shutting_down = False
        self.last_error = ''
        self.landing_state = 'IDLE'
        self.emergency_latched = False
        self.can_disarm = True
        self.flight_mode = tk.StringVar(self, value='Angle' if os.environ.get('AEROLOOP_ANGLE') == '1' else 'Altitude' if ALTITUDE else 'Position')
        self.move_speed = tk.StringVar(self, value='Normal' if ALTITUDE else 'Fast')
        self.build()
        self.bind_class('EmergencyKeys', '<KeyPress-space>', self.emergency_key)
        self.bind_class('EmergencyKeys', '<KeyRelease-space>', lambda event: 'break')
        self.install_emergency_keys(self)
        self.bind('<KeyPress>', self.key_down)
        self.bind('<KeyRelease>', self.key_up)
        self.bind('<FocusOut>', self.focus_out)
        self.protocol('WM_DELETE_WINDOW', self.close)
        self.after(40, self.tick)

    def build(self):
        header = tk.Frame(self, bg=CARD)
        header.pack(fill='x')
        label(header, 'AEROLOOP  /  FLIGHT DESK', 13, bold=True).pack(side='left', padx=16, pady=12)
        self.connect_btn = button(header, 'CONNECT SITL  →', self.connect, accent=True)
        self.connect_btn.pack(side='right', padx=(12, 16), pady=6)
        self.connection_label = label(header, '●  DISCONNECTED', 9, MUTED, True)
        self.connection_label.pack(side='right', padx=8)
        label(header, 'GAZEBO SITL', 10, ORANGE, bold=True).pack(side='right', padx=8)

        launch = tk.Frame(self, bg=BG)
        launch.pack(fill='x', padx=16, pady=(8, 6))
        button(launch, 'Betaflight SITL', self.start_sitl).pack(side='left', padx=(0, 4))
        button(launch, 'Gazebo', self.start_gazebo).pack(side='left', padx=4)
        button(launch, 'Follow drone', self.follow_drone).pack(side='left', padx=4)
        button(launch, 'EMG TEST', self.start_emg).pack(side='left', padx=4)
        button(launch, 'EMG RAW (SVM)', self.start_emg_raw).pack(side='left', padx=4)
        label(launch, 'Local · 127.0.0.1:5761', 9, MUTED).pack(side='right')
        speed = tk.OptionMenu(launch, self.move_speed, *MOVE_SPANS, command=self.change_speed)
        speed.configure(bg=EDGE, fg=TEXT, activebackground=EDGE, activeforeground=CYAN,
                        highlightthickness=0, bd=0, font=(FONT, 9), width=9)
        speed['menu'].configure(bg=CARD, fg=TEXT, activebackground=EDGE, activeforeground=CYAN)
        speed.pack(side='right', padx=(8, 14))
        label(launch, 'MOVE SPEED', 8, MUTED, True).pack(side='right')

        cards = tk.Frame(self, bg=BG)
        cards.pack(fill='x', padx=12, pady=(0, 6))
        self.stats = {}
        for key, title, initial in (('arm', 'FLIGHT STATE', 'DISARMED'),
                ('pitch', 'FLIGHT MODE', '—'), ('roll', 'ALTITUDE', '—'),
                ('speed', 'FLOW QUALITY' if FLOW else 'GROUND SPEED', '—'),
                ('sim', 'GAZEBO LINK', 'OFFLINE'), ('rx', 'RC INPUT', 'OFFLINE')):
            card = tk.Frame(cards, bg=CARD, padx=10, pady=6)
            card.pack(side='left', fill='x', expand=True, padx=4)
            label(card, title, 8, MUTED, bold=True).pack(anchor='w')
            val = label(card, initial, 11, CYAN if key == 'arm' else TEXT, bold=True)
            val.pack(anchor='w')
            self.stats[key] = val

        self.message = label(self, 'Start Betaflight SITL and Gazebo, then click CONNECT SITL.', 9,
                             CYAN, wraplength=980, anchor='w', justify='left')
        self.message.pack(fill='x', padx=16, pady=(0, 6))

        pads = tk.Frame(self, bg=BG)
        pads.pack(padx=12)
        left = tk.Frame(pads, bg=CARD)
        self.throttle_axis = BenchAxis(left, True, self._axis_throttle,
                                       maximum=2000, rest=1500, hint='Release = 1500 (hold)')
        self.yaw_axis = BenchAxis(left, False, self._axis_yaw, hint='Release = 1500')
        self.throttle_axis.pack()
        self.yaw_axis.pack()
        self.left_pad = SplitLeftPad(self.throttle_axis, self.yaw_axis)
        self.attitude_view = AttitudeView(pads)
        self.attitude_view.create_text(160, 147, text='Waiting for attitude', fill=MUTED)
        self.tilt_pad = Pad(pads, 'RIGHT STICK · MODE 2', 'Forward/back ↑↓ · Roll ←→', self.tilt)
        self.tilt_pad.axis_hint = 'FORWARD'
        self.tilt_pad.bottom_hint = 'BACK'
        self.tilt_pad.left_hint = 'LEFT'
        self.tilt_pad.right_hint = 'RIGHT'
        self.tilt_pad.release_hint = 'Release to brake & hold'
        left.pack(side='left', padx=4)
        self.attitude_view.pack(side='left', padx=4)
        self.tilt_pad.pack(side='left', padx=4)

        self.target_roll = self.target_pitch = self.target_yaw = 1500
        self.target_throttle = 1500
        self.throttle_display = label(self, 'Stick throttle: 1500 · Hover neutral: 1500', color=MUTED)
        self.throttle_display.pack(pady=(10, 0))
        self.arm_help = label(self, 'Center both sticks before arming.', 10)
        self.arm_help.pack(pady=(8, 4))

        controls = tk.Frame(self, bg=BG)
        controls.pack()
        self.arm_btn = button(controls, 'ARM', self.arm, accent=True)
        self.arm_btn.pack(side='left', padx=4)
        self.disarm_btn = button(controls, 'DISARM', self.disarm, danger=True)
        self.disarm_btn.pack(side='left', padx=4)
        self.stop_btn = button(controls, 'EMERGENCY STOP / SPACE', self.emergency_toggle, danger=True)
        self.stop_btn.pack(side='left', padx=4)
        self.land_btn = button(controls, 'LAND', self.land)
        self.land_btn.pack(side='left', padx=4)
        for text, value in (('DOWN', 1200), ('HOLD', 1500), ('UP', 1800)):
            control = button(controls, text, self.cancel_landing if value == 1500 else lambda: None)
            control.pack(side='left', padx=4)
            if value != 1500:
                control.bind('<ButtonPress-1>', lambda event, v=value: self.throttle.set(v))
                control.bind('<ButtonRelease-1>', lambda event: self.throttle.set(1500))

        self.motor_outputs = label(self, 'Motor output    M1 —    M2 —    M3 —    M4 —')
        self.motor_outputs.pack(pady=(10, 0))
        self.stick_channels = label(self, 'Stick target   Roll 1500   Pitch 1500   Yaw 1500   Throttle 1500', color=MUTED)
        self.stick_channels.pack(pady=(6, 0))
        self.channels = label(self, 'FC RC   Waiting for SITL telemetry…')
        self.channels.pack(pady=(6, 8))

        mode_row = tk.Frame(self, bg=BG)
        mode_row.pack(fill='x', padx=16, pady=(0, 6))
        label(mode_row, 'FLIGHT MODE', 9, MUTED, bold=True).pack(side='left', padx=(0, 10))
        self.angle_var = tk.BooleanVar(value=False)
        self.mode_buttons = {}
        for name in ('Angle', 'Altitude', 'Position'):
            rb = ttk.Radiobutton(mode_row, text=name, value=name,
                                 variable=self.flight_mode, command=self.set_angle,
                                 takefocus=False)
            rb.pack(side='left', padx=(0, 10))
            self.mode_buttons[name] = rb
        self.mode_help = label(mode_row, '', 8, MUTED)
        self.mode_help.pack(side='left', padx=(8, 0))

        # Keep vertical speed slider available cleanly below mode row.
        self.throttle = Throttle(self, self.set_throttle)
        self.throttle.pack(fill='x', padx=16, pady=(0, 4))

        label(self, 'W/S: climb/descend · A/D: yaw · Arrows: tilt / move · Release: hold/level · SPACE: EMERGENCY STOP',
              8, MUTED).pack(anchor='w', padx=16, pady=(0, 8))
        self.enable_controls(False)

    def _update_stick_target(self):
        if hasattr(self, 'stick_channels'):
            self.stick_channels.configure(
                text=f'Stick target   Roll {round(self.target_roll)}   Pitch {round(self.target_pitch)}   '
                     f'Yaw {round(self.target_yaw)}   Throttle {round(self.target_throttle)}')
        if hasattr(self, 'throttle_display'):
            hint = 'Manual Angle mode' if self.flight_mode.get() == 'Angle' else 'Hover neutral: 1500'
            self.throttle_display.configure(
                text=f'Stick throttle: {round(self.target_throttle)} · {hint}')

    def _axis_throttle(self, value):
        if self.flight_mode.get() == 'Angle':
            if not self.actual_armed:
                self.throttle_axis.reset(notify=False)
                self.target_throttle = 1000
                self._update_stick_target()
                self.send(throttle=1000)
                if self.connected and value != 1000:
                    self.say('Click ARM and wait for ARMED before moving the sticks.', ORANGE)
                return
            self.left_pad.y = (1500 - value) / 500
            self.target_throttle = value
            self._update_stick_target()
            self.send(throttle=value)
            return
        if getattr(self, 'landing_state', 'IDLE') != 'IDLE' and value != 1500:
            self.send(cancel_landing=True)
        self.left_pad.y = (1500 - value) / 500
        self.target_throttle = value
        self._update_stick_target()
        self.throttle.set(value)

    def _axis_yaw(self, value):
        if getattr(self, 'landing_state', 'IDLE') != 'IDLE' and value != 1500:
            self.send(cancel_landing=True)
        self.left_pad.x = (value - 1500) / 200
        self.target_yaw = value
        self._update_stick_target()
        self.send(yaw=value)

    def say(self, text, color=MUTED):
        self.message.configure(text=text, fg=color)

    def enable_controls(self, enabled):
        mode = self.flight_mode.get()
        mode_ready = (self.has_angle if mode == 'Angle' else
                      self.has_altitude_hold and self.altitude_ready if mode == 'Altitude' else
                      self.has_position_hold and self.gps_ready)
        self.arm_btn.configure(state='normal' if enabled and self.arm_aux and self.sim_available
                               and not self.actual_armed and not self.requested_arm and not getattr(self, 'emergency_latched', False)
                               and mode_ready else 'disabled')
        mode_enabled = enabled and not self.actual_armed and not self.requested_arm
        if hasattr(self, 'mode_buttons'):
            mode_state = ['!disabled'] if mode_enabled else ['disabled']
            for rb in self.mode_buttons.values():
                rb.state(mode_state)
        elif hasattr(self, 'angle_btn'):
            self.angle_btn.configure(state='normal' if mode_enabled else 'disabled')
        if hasattr(self, 'land_btn'):
            self.land_btn.configure(state='normal' if enabled and self.actual_armed and not self.emergency_latched else 'disabled')
            self.disarm_btn.configure(state='normal' if enabled and ((self.actual_armed and self.can_disarm) or (self.requested_arm and not self.actual_armed)) else 'disabled')

    def connect(self):
        if self.worker and self.worker.is_alive():
            self.worker.stop()
            self.connect_btn.configure(state='disabled', text='DISCONNECTING…')
            return
        self.last_error = ''
        self.requested_arm = False
        self.throttle.set(1500)
        self.angle_var.set(False)
        self.neutral()
        self.worker = Controller(self.events)
        if self.emergency_latched:
            self.worker.update(emergency_stop=True)
        self.worker.start()
        self.connect_btn.configure(state='disabled', text='CONNECTING…')
        self.say('Connecting directly to SITL. No web bridge required.')

    def arm(self):
        if not self.connected:
            return
        if not simulator_available():
            self.say('Gazebo motor plugin is offline. Start Gazebo before arming.', ORANGE)
            return
        mode = self.flight_mode.get()
        if mode == 'Angle':
            if not self.has_angle:
                self.say('ANGLE mode is not configured on SITL.', ORANGE)
                return
            if self.throttle_axis.value != 1000:
                self.say('Return throttle to 1000 before arming in Angle mode.', ORANGE)
                return
            self.requested_arm = True
            self.send(armed=True, throttle=1000, angle=True, altitude_hold=False, position_hold=False)
            self.say('ARM requested (ANGLE · manual throttle). Waiting for SITL…', ORANGE)
            return
        if mode == 'Altitude' and not self.altitude_ready:
            self.say('Waiting for the barometer before altitude-controlled flight.', ORANGE)
            return
        if mode == 'Position' and not self.gps_ready:
            self.say('Position needs live flow and ToF data.' if FLOW else 'Waiting for GPS fix before position-controlled flight.', ORANGE)
            return
        if self.throttle.value != 1500:
            self.say('Center the left stick, then click ARM.', ORANGE)
            return
        self.requested_arm = True
        self.send(armed=True, throttle=1000, angle=True, altitude_hold=True,
                  position_hold=mode == 'Position')
        self.say('ARM requested. Waiting for SITL confirmation…', ORANGE)

    def disarm(self, event=None):
        if self.actual_armed and not getattr(self, 'can_disarm', False):
            self.say('Use LAND first. Emergency Stop cuts motors immediately if needed.', ORANGE)
            return
        self.requested_arm = False
        self.keys.clear()
        self.throttle.set(1500)
        self.neutral()
        self.send(armed=False, throttle=1000)
        self.say('DISARM sent. Sticks centered.', CYAN)

    def install_emergency_keys(self, widget):
        widget.bindtags(('EmergencyKeys',) + tuple(widget.bindtags()))
        for child in widget.winfo_children():
            self.install_emergency_keys(child)

    def emergency_key(self, event=None):
        self.emergency_stop()
        return 'break'

    def land(self):
        if not self.actual_armed or self.emergency_latched:
            return
        self.keys.clear()
        self.throttle.set(1500, notify=False)
        self.left_pad.show(0, 0)
        self.tilt_pad.show(0, 0)
        self.send(land=True)
        self.say('LANDING · Descending. HOLD cancels. Motors remain armed after touchdown.', ORANGE)

    def cancel_landing(self):
        self.send(cancel_landing=True)
        self.throttle.set(1500, notify=False)
        self.neutral()
        self.say('Landing canceled · HOLD. Move sticks to resume control.', CYAN)

    def emergency_stop(self, event=None):
        self.emergency_latched = True
        self.arm_btn.configure(state='disabled')
        self.keys.clear()
        self.requested_arm = False
        self.throttle.set(1500, notify=False)
        self.left_pad.show(0, 0)
        self.tilt_pad.show(0, 0)
        self.send(emergency_stop=True)
        self.say('EMERGENCY STOP · Immediate DISARM requested. ARM locked until reset.', RED)

    def emergency_toggle(self):
        if self.emergency_latched and not self.actual_armed:
            self.send(reset_emergency=True)
        else:
            self.emergency_stop()

    def send(self, **values):
        if self.worker and self.worker.is_alive():
            self.worker.update(**values)

    def set_throttle(self, value):
        if not self.actual_armed:
            self.throttle.set(1500, notify=False)
            self.left_pad.show(0, 0)
            self.send(throttle=1000)
            if self.connected and value != 1500:
                self.say('Click ARM and wait for ARMED before moving the sticks.', ORANGE)
            return
        if getattr(self, 'landing_state', 'IDLE') != 'IDLE' and value != 1500:
            self.send(cancel_landing=True)
        self.left_pad.show(self.left_pad.x, 1 - (value-1000)/500)
        self.target_throttle = value
        if hasattr(self, '_update_stick_target'):
            self._update_stick_target()
        self.send(throttle=value)

    def set_angle(self, value=None):
        mode = self.flight_mode.get()
        angle_only = mode == 'Angle'
        position = mode == 'Position'
        self.angle_var.set(True)
        if hasattr(self, 'throttle_axis'):
            self.throttle_axis.sticky = angle_only
            self.throttle_axis.rest = 1000 if angle_only else 1500
            self.throttle_axis.hint = ('Sticky (RC throttle) · Space/DISARM = 1000' if angle_only
                                       else 'Release = 1500 (hold)')
            self.throttle_axis.reset(notify=False)
            self.target_throttle = self.throttle_axis.rest
        self.neutral()
        if angle_only:
            self.send(angle=True, altitude_hold=False, position_hold=False, throttle=1000)
            text = 'Manual sticky throttle (1000–2000). Drag down or Space/DISARM resets to 1000.'
        else:
            self.send(angle=True, altitude_hold=True, position_hold=position)
            text = ('Release right stick to brake and hold position.' if position else
                    'Right stick controls tilt. Release to level; horizontal drift is expected.')
        if hasattr(self, '_update_stick_target'):
            self._update_stick_target()
        self.mode_help.configure(text=text)
        if hasattr(self, 'tilt_pad'):
            self.tilt_pad.release_hint = 'Release to brake & hold' if position else 'Release to level · horizontal drift'
            self.tilt_pad.draw()
        self.say(text, CYAN)

    def left_stick(self, x, y):
        if getattr(self, 'landing_state', 'IDLE') != 'IDLE' and (x or y):
            self.send(cancel_landing=True)
        self.target_yaw = 1500+x*200
        self.send(yaw=self.target_yaw)
        if hasattr(self, 'flight_mode') and self.flight_mode.get() == 'Angle':
            if not self.actual_armed:
                thr = 1000
            elif y < 0:
                thr = min(2000, round(self.target_throttle + 15))
            elif y > 0:
                thr = max(1000, round(self.target_throttle - 15))
            else:
                thr = round(self.target_throttle)
            self.target_throttle = thr
            if hasattr(self, 'throttle_axis'):
                self.throttle_axis.show(thr)
            self.send(throttle=thr)
        else:
            self.throttle.set(round(1500-y*500))
        if hasattr(self, '_update_stick_target'):
            self._update_stick_target()

    def tilt(self, x, y):
        if getattr(self, 'landing_state', 'IDLE') != 'IDLE' and (x or y):
            self.send(cancel_landing=True)
        span = MOVE_SPANS[self.move_speed.get()]
        self.target_roll = 1500+x*span
        self.target_pitch = 1500-y*span
        self.send(roll=self.target_roll, pitch=self.target_pitch)
        if hasattr(self, '_update_stick_target'):
            self._update_stick_target()

    def change_speed(self, value):
        self.tilt_pad.reset()
        self.say(f'Stick response: {value}. ' + ('Release to level; drift is expected.' if self.flight_mode.get() == 'Altitude' else 'Release to brake and hold.'), CYAN)

    def follow_drone(self):
        if not self.process_exists('gzclient'):
            self.say('Start Gazebo before following the drone.', ORANGE)
            return
        try:
            self.launch(['gz', 'topic', '-p', '/gazebo/default/gui', '-m', FOLLOW_MESSAGE],
                        ROOT, 'camera')
            self.say('Following drone from a close third-person view.', CYAN)
        except OSError as exc:
            self.say(str(exc), RED)

    def neutral(self):
        self.left_pad.reset()
        self.tilt_pad.reset()

    def key_down(self, event):
        key = event.keysym.lower()
        if key == 'space':
            self.emergency_stop()
            return 'break'
        if key in ('w', 'a', 's', 'd', 'up', 'down', 'left', 'right'):
            pending = self.pending_key_releases.pop(key, None)
            if pending is not None:
                self.after_cancel(pending)
            self.keys.add(key)
            self.keyboard_axes()
            return 'break'

    def key_up(self, event):
        key = event.keysym.lower()
        if key in self.keys and key not in self.pending_key_releases:
            # X11 auto-repeat emits release/press pairs while a key is held.
            # A new press cancels this release instead of pulsing neutral RC.
            self.pending_key_releases[key] = self.after(25, lambda: self.release_key(key))

    def release_key(self, key):
        self.pending_key_releases.pop(key, None)
        self.keys.discard(key)
        self.keyboard_axes({'left' if key in ('w', 'a', 's', 'd') else 'right'})

    def keyboard_axes(self, released_groups=()):
        x = .7*(('right' in self.keys)-('left' in self.keys))
        y = .7*(('down' in self.keys)-('up' in self.keys))
        yaw = .35*(('d' in self.keys)-('a' in self.keys))
        vertical = .6*(('s' in self.keys)-('w' in self.keys))
        if (self.keys & {'up', 'down', 'left', 'right'} or 'right' in released_groups) and not self.tilt_pad.dragging:
            self.tilt_pad.show(x, y)
            self.tilt(x, y)
        if (self.keys & {'w', 'a', 's', 'd'} or 'left' in released_groups) and not self.left_pad.dragging:
            if not (hasattr(self, 'flight_mode') and self.flight_mode.get() == 'Angle'):
                self.left_pad.show(yaw, vertical)
            elif hasattr(self, 'yaw_axis'):
                self.yaw_axis.show(1500 + yaw * 200)
            self.left_stick(yaw, vertical)

    def focus_out(self, event):
        # Only clear controls when the whole window loses focus.
        self.after_idle(self.check_focus)

    def check_focus(self):
        if not self.shutting_down and self.focus_displayof() is None:
            self.keys.clear()
            if self.flight_mode.get() == 'Angle':
                self.throttle_axis.dragging = False
                self.yaw_axis.reset()
                self.tilt_pad.reset()
            else:
                self.neutral()

    def tick(self):
        if self.shutting_down:
            return
        if time.monotonic() >= self.next_sim_check:
            available = simulator_available()
            if self.sim_available and not available and self.requested_arm:
                self.disarm()
            self.sim_available = available
            self.stats['sim'].configure(text='READY' if available else 'OFFLINE',
                                        fg=CYAN if available else ORANGE)
            self.enable_controls(self.connected)
            self.next_sim_check = time.monotonic() + 1
        if self.worker:
            self.worker.heartbeat()
        if self.keys:
            self.keyboard_axes()
        try:
            while True:
                event, data = self.events.get_nowait()
                self.handle(event, data)
        except Empty:
            pass
        self.after(40, self.tick)

    def handle(self, event, data):
        if event == 'connected':
            self.connected = True
            self.arm_aux, self.has_angle = data['arm_aux'], data['angle']
            self.has_position_hold = data.get('position_hold', False)
            self.has_altitude_hold = data.get('altitude_hold', False)
            self.angle_var.set(self.has_position_hold)
            self.set_angle()
            self.connection_label.configure(text='●  SITL CONNECTED', fg=CYAN)
            self.connect_btn.configure(text='DISCONNECT', state='normal')
            self.arm_help.configure(text=f'ARM: AUX{self.arm_aux}. Select flight mode while disarmed.'
                                    if self.arm_aux else 'No ARM range. Configure ARM in Betaflight Modes.')
            self.enable_controls(True)
            self.say(f"MSP {data['api']} · RC 50 Hz · Ready to fly.", CYAN)
        elif event == 'telemetry':
            self.gps_ready = data.get('position_ready', False) if FLOW else data.get('gps_fix', False)
            self.altitude_ready = data.get('altitude_ready', False)
            self.landing_state = data.get('landing_state', 'IDLE')
            self.emergency_latched = data.get('emergency_stop', False)
            self.can_disarm = data.get('can_disarm', not data.get('flight_started'))
            self.stop_btn.configure(text='RESET EMERGENCY STOP' if self.emergency_latched and not data['armed'] else 'EMERGENCY STOP / SPACE')
            was_armed = self.actual_armed
            self.actual_armed = data['armed']
            self.enable_controls(self.connected)
            self.stats['arm'].configure(text='ARMED' if self.actual_armed else 'DISARMED',
                                        fg=ORANGE if self.actual_armed else CYAN)
            self.stats['roll'].configure(text=f"{data.get('altitude', 0):.1f} m")
            speed = data.get('speed_xy')
            self.stats['speed'].configure(text=(f'{speed:.1f} m/s' if speed is not None else
                f"FLOW {data.get('flow_quality', 0)*100/255:.0f}%" if FLOW else '—'))
            self.stats['pitch'].configure(text='ANGLE' if self.flight_mode.get() == 'Angle' and self.actual_armed else
                                           'ALT HOLD' if self.flight_mode.get() == 'Altitude' and data.get('altitude_hold_active') else
                                           'POS HOLD' if data.get('hold_active') else
                                           'IDLE' if self.actual_armed and not data.get('flight_started') else
                                           'ACQUIRING' if self.actual_armed else 'READY',
                                           fg=CYAN if data.get('hold_active') or (self.flight_mode.get() == 'Angle' and self.actual_armed) else MUTED)
            if self.emergency_latched:
                self.stats['pitch'].configure(text='STOP LATCHED', fg=RED)
            elif self.landing_state != 'IDLE':
                self.stats['pitch'].configure(text=self.landing_state, fg=ORANGE)
            if self.actual_armed and not was_armed:
                if self.flight_mode.get() == 'Angle':
                    self.throttle_axis.reset(notify=False)
                    self.target_throttle = 1000
                    self._update_stick_target()
                    self.send(throttle=1000)
                else:
                    self.throttle.set(1500)
            self.stats['rx'].configure(text='RXLOSS' if 'RXLOSS' in data['blockers'] else 'LIVE · 50 Hz',
                                       fg=RED if 'RXLOSS' in data['blockers'] else CYAN)
            if 'attitude' in data and len(data['attitude']) == 2:
                self.attitude_view.update_attitude(data['attitude'][0], data['attitude'][1], data.get('heading', 0))
            outputs = data['motors']
            spread = (max(outputs) - min(outputs)) if len(outputs) == 4 and all(outputs) else 0
            text = 'Motor output    ' + '    '.join(f'M{i+1} {v or "—"}' for i, v in enumerate(outputs))
            if len(outputs) == 4 and all(outputs) and max(outputs) > 1050:
                text += f'    Δ {spread}'
            color = (RED if all(outputs) and max(outputs) > 1050 and spread >= 350 else
                     ORANGE if all(outputs) and max(outputs) > 1050 and spread >= 200 else TEXT)
            self.motor_outputs.configure(text=text, fg=color)
            if 'rc' in data and len(data['rc']) >= 4:
                rc_r, rc_p, rc_y, rc_t = data['rc'][:4]
                self.channels.configure(text=f'FC RC   Roll {rc_r}   Pitch {rc_p}   Yaw {rc_y}   Throttle {rc_t}')
            if self.emergency_latched:
                self.say('EMERGENCY STOP · Motors disarmed. Click RESET EMERGENCY STOP before arming again.', RED)
            elif self.landing_state == 'LANDED':
                self.say('TOUCHDOWN ESTIMATED · Motors at idle, still ARMED. Click DISARM to stop motors.', ORANGE)
            elif self.landing_state == 'DESCENDING':
                self.say('LANDING · Descending. HOLD or moving a stick cancels. Waiting for ToF touchdown confirmation.', ORANGE)
            elif self.landing_state == 'HOLD':
                self.say('Landing timed out · Holding altitude. Touchdown unconfirmed; use HOLD to resume manual control.', ORANGE)
            elif was_armed and not self.actual_armed:
                self.disarm()
                self.say('SITL disarmed. Sticks centered.', ORANGE)
            elif self.requested_arm and not self.actual_armed and data['blockers']:
                self.say('Arming blocked: ' + ', '.join(data['blockers']) + '. Click DISARM before trying again.', ORANGE)
            elif self.flight_mode.get() == 'Angle' and self.actual_armed:
                self.say('ANGLE · Sticky throttle (1000–2000). Drag down or press SPACE/DISARM to cut to 1000.', CYAN)
            elif self.flight_mode.get() == 'Angle':
                self.say('ANGLE READY · Sticky throttle like real RC; SPACE/DISARM resets to 1000.', CYAN)
            elif self.flight_mode.get() == 'Altitude' and self.actual_armed:
                self.say('ALTITUDE · Left stick: climb/descend. Right stick: tilt; release to level, drift is expected.' if data.get('flight_started') else 'ARMED · Push the left stick up to take off.', CYAN)
            elif self.actual_armed and not self.gps_ready:
                self.say('Flow / ToF unavailable. Position hold unavailable; Altitude remains available.' if FLOW else 'GPS lost. Position hold cannot be confirmed.', ORANGE)
            elif FLOW and self.actual_armed and data.get('flight_started') and not data.get('flow_ready'):
                self.say('ALT HOLD ONLY · Flow unavailable. Horizontal commands centered; descend if needed.', ORANGE)
            elif self.actual_armed and not data.get('flight_started'):
                self.say('ARMED · Push the left stick up to take off. Release to hold.', CYAN)
            elif self.actual_armed:
                self.say('POSITION HOLD · Release sticks to brake and hold.' if data.get('hold_active') else 'Waiting for position hold. Check motion and altitude sensors.', CYAN)
            elif data['blockers']:
                self.say('SITL: ' + ', '.join(data['blockers']), ORANGE)
            elif not self.sim_available:
                self.say('Gazebo is offline. Click Gazebo to start the simulation.', ORANGE)
            elif self.flight_mode.get() == 'Altitude':
                self.say('ALTITUDE READY · No GPS or optical flow required. Center sticks, ARM, then climb.' if self.altitude_ready else 'Waiting for barometer.', CYAN)
            elif not self.gps_ready:
                self.say('Position needs live flow and ToF data; Altitude can be used without flow.' if FLOW else 'Waiting for GPS fix before position-controlled flight.', ORANGE)
            else:
                self.say('Ready · Center sticks, ARM, then push the left stick up to climb.' if self.has_position_hold else 'Position profile missing. Restart SITL using the Betaflight SITL button.', CYAN)
        elif event == 'error':
            self.last_error = data
            self.say('Connection error: ' + data, RED)
        elif event == 'disconnected':
            self.gps_ready = False
            self.connected = self.actual_armed = self.requested_arm = False
            self.throttle.set(1500, notify=False)
            self.left_pad.show(0, 0)
            self.angle_var.set(False)
            self.keys.clear()
            self.neutral()
            self.enable_controls(False)
            self.connection_label.configure(text='●  DISCONNECTED', fg=MUTED)
            self.connect_btn.configure(text='CONNECT SITL  →', state='normal')
            self.stats['arm'].configure(text='OFFLINE', fg=MUTED)
            self.stats['rx'].configure(text='OFFLINE', fg=MUTED)
            for key in ('roll', 'pitch', 'speed'):
                self.stats[key].configure(text='—')
            self.motor_outputs.configure(text='Motor output    M1 —    M2 —    M3 —    M4 —', fg=TEXT)
            self.channels.configure(text='FC RC   Waiting for SITL telemetry…')
            self.attitude_view.delete('all')
            self.attitude_view.create_text(160, 147, text='Waiting for attitude', fill=MUTED)
            if not self.last_error:
                self.say('Disconnected. DISARM was requested before closing the connection.')

    def process_exists(self, name):
        for proc in Path('/proc').glob('[0-9]*'):
            try:
                if (proc/'comm').read_text().strip() == name:
                    return True
            except OSError:
                pass
        return False

    def launch(self, args, cwd, name):
        logs = Path(__file__).resolve().parent / '.logs'
        logs.mkdir(exist_ok=True)
        with (logs/f'{name}.log').open('a') as out:
            subprocess.Popen(args, cwd=cwd, stdout=out, stderr=subprocess.STDOUT,
                             start_new_session=True)
        self.say(f'Started {name}. Log: {logs / (name + ".log")}')

    def start_sitl(self):
        if self.process_exists('betaflight_SITL'):
            self.say('Betaflight SITL is running. Click CONNECT SITL.', CYAN)
            if FLOW:
                self.start_flow_bridge()
            return
        binary = (Path(__file__).parent/'.state-flow/build/betaflight_SITL.elf' if FLOW else
                  Path.home()/'betaflight/obj/main/betaflight_SITL.elf')
        if not binary.is_file():
            self.say(f'Binary not found: {binary}.', RED)
            return
        try:
            self.launch(['/usr/bin/python3', str(Path(__file__).with_name('launch_sitl.py'))], ROOT, 'sitl')
            if FLOW:
                self.start_flow_bridge()
        except OSError as exc:
            self.say(str(exc), RED)

    def start_emg(self):
        self.launch(['/usr/bin/python3', str(Path(__file__).parent/'emg/monitor.py')], ROOT, 'emg-test')

    def start_emg_raw(self):
        self.launch(['/usr/bin/python3', str(Path(__file__).parent/'emg/raw_test.py')], ROOT, 'emg-raw')

    def start_flow_bridge(self):
        # An existing live bridge owns this loopback UDP port exclusively.
        import socket
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            try:
                probe.bind(('127.0.0.1', 9070))
            except OSError:
                return
        self.launch(['/usr/bin/python3', str(Path(__file__).parent/'flow/bridge.py')], ROOT, 'flow-sensor')

    def start_gazebo(self):
        if self.process_exists('gzserver'):
            self.say('Gazebo is running. Click CONNECT SITL.', CYAN)
            return
        try:
            self.launch([str(ROOT/'start_gazebo.sh')] + (['betaloop_iris_flow.world'] if FLOW else ['betaloop_iris_altitude.world'] if ALTITUDE else []), ROOT, 'gazebo')
        except OSError as exc:
            self.say(str(exc), RED)

    def close(self):
        if self.actual_armed and not messagebox.askyesno('Close Flight Desk',
                'The drone is ARMED. Send DISARM and close the application?', parent=self):
            return
        self.shutting_down = True
        if self.worker:
            self.worker.stop()
        self.wait_close(time.monotonic()+2)

    def wait_close(self, deadline):
        if self.worker and self.worker.is_alive() and time.monotonic() < deadline:
            self.after(40, lambda: self.wait_close(deadline))
        else:
            self.destroy()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--smoke', action='store_true', help='Open UI briefly without connecting or arming')
    args = parser.parse_args()
    app = FlightDesk()
    if args.smoke:
        app.after(1500, app.close)
    app.mainloop()


if __name__ == '__main__':
    main()
