"""Disarmed RC check for a Betaflight FC connected to a Jetson UART."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import fcntl
import math
import os
import select
import signal
import struct
import termios
from threading import Event
import time
import tkinter as tk

from app import BG, CARD, CYAN, MUTED, ORANGE, RED, TEXT, AttitudeView, Pad, BenchAxis, button, label
from transport import channels_for, frame, mode_ranges


BETAFIGHT_43_ARM_FLAGS = (
    'NOGYRO', 'FAILSAFE', 'RXLOSS', 'BADRX', 'BOXFAILSAFE', 'RUNAWAY',
    'CRASH', 'THROTTLE', 'ANGLE', 'BOOTGRACE', 'NOPREARM', 'LOAD', 'CALIB',
    'CLI', 'CMS', 'BST', 'MSP', 'PARALYZE', 'GPS', 'RESCUE_SW', 'RPMFILTER',
    'REBOOT_REQD', 'DSHOT_BBANG', 'NO_ACC_CAL', 'MOTOR_PROTO', 'ARMSWITCH',
)


def describe_blockers(flags, version):
    if not version.startswith('4.3.'):
        return f'{flags:#010x}'
    return ', '.join(BETAFIGHT_43_ARM_FLAGS[bit] if bit < len(BETAFIGHT_43_ARM_FLAGS)
                     else f'bit {bit}' for bit in range(32) if flags & (1 << bit))


class SerialMSP:
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self.original = None
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.original = termios.tcgetattr(self.fd)
            settings = termios.tcgetattr(self.fd)
            baud = termios.B115200
            settings[:6] = [0, 0, termios.CS8 | termios.CREAD | termios.CLOCAL, 0, baud, baud]
            termios.tcsetattr(self.fd, termios.TCSANOW, settings)
        except BaseException:
            self.close()
            raise

    def request(self, command, payload=b'', timeout=.6):
        termios.tcflush(self.fd, termios.TCIFLUSH)
        packet = frame(command, payload)
        if os.write(self.fd, packet) != len(packet):
            raise OSError('Incomplete UART write')
        response = bytearray()
        deadline = time.monotonic() + timeout
        while select.select([self.fd], [], [], max(0, deadline - time.monotonic()))[0]:
            response.extend(os.read(self.fd, 256))
            if len(response) >= 6 and len(response) >= 6 + response[3]:
                checksum = 0
                for value in response[3:]:
                    checksum ^= value
                if (response[:3] != b'$M>' or response[4] != command
                        or len(response) != 6 + response[3] or checksum):
                    raise OSError(f'Invalid MSP response to command {command}')
                return response[5:-1]
        raise TimeoutError(f'No MSP response to command {command}')

    def close(self):
        try:
            if self.original is not None:
                termios.tcsetattr(self.fd, termios.TCSANOW, self.original)
        finally:
            os.close(self.fd)


def receiver_features(msp):
    features, = struct.unpack('<I', msp.request(36))
    return features


def require_disarmed(msp):
    arm_bit = list(msp.request(119)).index(0)
    flags, = struct.unpack_from('<I', msp.request(101), 6)
    if arm_bit >= 32 or flags & (1 << arm_bit):
        raise ValueError('Cannot confirm the FC is disarmed')
    return arm_bit


def reboot_with_features(msp, features):
    msp.request(37, struct.pack('<I', features), timeout=1.5)
    msp.request(250, timeout=1.5)
    try:
        msp.request(68, timeout=.6)
    except TimeoutError:
        pass
    time.sleep(2)
    for attempt in range(8):
        try:
            if receiver_features(msp) == features:
                return
        except OSError:
            pass
        if attempt < 7:
            time.sleep(.3)
    raise OSError(f'Could not verify FC feature mask {features:#010x}')


class BenchDesk(tk.Tk):
    throttle_limit = 1100

    def __init__(self, msp, allow_input=False):
        super().__init__()
        self.msp = msp
        self.allow_input = allow_input
        self.title('Aeroloop Flight Desk · FC bench')
        self.configure(bg=BG)
        self.protocol('WM_DELETE_WINDOW', self.quit)
        self.roll = self.pitch = self.yaw = 1500
        self.throttle_preview = 1000
        header = tk.Frame(self, bg=CARD)
        header.pack(fill='x')
        label(header, 'AEROLOOP  /  FLIGHT DESK', 13, bold=True).pack(side='left', padx=16, pady=12)
        self.battery = label(header, 'Battery —', 10, MUTED)
        self.battery.pack(side='right', padx=16)
        label(header, 'FC BENCH', 10, ORANGE, bold=True).pack(side='right')
        self.status = label(self, 'Connecting to FC…', 11, CYAN)
        self.status.pack(fill='x', padx=16, pady=10)
        cards = tk.Frame(self, bg=BG)
        cards.pack(fill='x', padx=12, pady=(0, 10))
        self.cards = {}
        for name in ('FLIGHT STATE', 'FLIGHT MODE', 'ALTITUDE', 'GROUND SPEED', 'GPS', 'RC INPUT'):
            card = tk.Frame(cards, bg=CARD, padx=10, pady=7)
            card.pack(side='left', fill='x', expand=True, padx=4)
            label(card, name, 8, MUTED, bold=True).pack(anchor='w')
            self.cards[name] = label(card, '—', 11, bold=True)
            self.cards[name].pack(anchor='w')
        pads = tk.Frame(self, bg=BG)
        pads.pack(padx=12)
        self.attitude = AttitudeView(pads)
        self.attitude.create_text(160, 147, text='Waiting for attitude', fill=MUTED)
        self.next_instruments = 0
        self.instrument_group = 0
        self.attitude_stale = False
        self.left = tk.Frame(pads, bg=CARD)
        self.throttle_axis = BenchAxis(self.left, True, self.throttle_input,
                                       maximum=self.throttle_limit, sticky=True,
                                       hint='Sticky (RC throttle) · Space/DISARM = 1000')
        self.yaw_axis = BenchAxis(self.left, False, self.yaw_only_input)
        self.throttle_axis.pack()
        self.yaw_axis.pack()
        self.right = Pad(pads, 'RIGHT STICK · MODE 2', 'Forward/back ↑↓ · Roll ←→', self.tilt_input)
        self.right.axis_hint = 'FORWARD'
        self.right.bottom_hint = 'BACK'
        self.right.left_hint = 'LEFT'
        self.right.right_hint = 'RIGHT'
        self.right.release_hint = 'Release to center'
        self.left.pack(side='left', padx=4)
        self.attitude.pack(side='left', padx=4)
        self.right.pack(side='left', padx=4)
        self.arm_until = 0
        self.arm_sent_at = None
        self.arm_held = False
        self.was_armed = False
        self.ready_since = None
        self.arm_ready = False
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        self.hold_task = None
        self.hold_feedback = None
        self.hold_input = None
        self.pending_disarm = None
        self.link_interrupted = False
        self.disarm_requested = Event()
        self.throttle_display = label(self, f'Stick throttle: 1000 · Armed bench limit: {self.throttle_limit}', color=MUTED)
        self.throttle_display.pack(pady=(10, 0))
        self.arm_result = label(self, 'Throttle fixed at 1000')
        self.arm_result.pack(pady=(12, 4))
        controls = tk.Frame(self, bg=BG)
        controls.pack()
        self.arm_button = button(controls, 'ARM', self.request_arm, accent=True)
        self.arm_button.configure(state='disabled')
        self.arm_button.pack(side='left', padx=4)
        for name in ('DISARM', 'EMERGENCY STOP / SPACE'):
            control = button(controls, name, self.disarm, danger=True)
            control.configure(state='normal' if allow_input else 'disabled')
            control.pack(side='left', padx=4)
        for name in ('ALT HOLD', 'POSITION HOLD', 'LAND'):
            control = button(controls, name, lambda: None)
            control.configure(state='disabled')
            control.pack(side='left', padx=4)
        self.bind_class('BenchEmergencyKeys', '<KeyPress>', self._emergency_key)
        self.bind_class('BenchEmergencyKeys', '<KeyRelease-space>', lambda _event: 'break')
        self.install_emergency_keys(self)
        self.motor_outputs = label(self, 'Motor output    —')
        self.motor_outputs.pack(pady=(10, 0))
        self.stick_channels = label(self, 'Stick target   Roll 1500   Pitch 1500   Yaw 1500   Throttle 1000', color=MUTED)
        self.stick_channels.pack(pady=(6, 0))
        self.channels = label(self, 'Waiting for FC telemetry…')
        self.channels.pack(pady=14)
        self.after(0, self.connect)

    def throttle_input(self, value):
        self.throttle_preview = max(1000, min(self.throttle_limit, int(value)))
        self.throttle_display.configure(
            text=f'Stick throttle: {self.throttle_preview} · Armed bench limit: {self.throttle_limit}')
        self.update_stick_channels()

    def yaw_only_input(self, value):
        self.yaw = max(1300, min(1700, int(value)))
        self.update_stick_channels()

    def tilt_input(self, x, y):
        self.roll = round(1500 + 200 * x)
        self.pitch = round(1500 - 200 * y)
        self.update_stick_channels()

    def connect(self):
        try:
            if self.msp.request(2) != b'BTFL':
                raise ValueError('Expected Betaflight')
            version = '.'.join(map(str, self.msp.request(3)))
            self.version = version
            features, = struct.unpack('<I', self.msp.request(36))
            self.enabled = self.allow_input and bool(features & (1 << 14) and not features & (1 << 13))
            self.mapping = list(self.msp.request(64))
            if set(self.mapping[:4]) != {0, 1, 2, 3}:
                raise ValueError('Unexpected receiver channel map')
            self.ranges = mode_ranges(self.msp.request(34))
            self.arm_bit = require_disarmed(self.msp)
            self.box_ids = list(self.msp.request(119))
            self.safe = channels_for(1500, 1500, 1500, 1000, self.mapping, self.ranges)
            self.arm = None
            if self.enabled:
                try:
                    self.arm = channels_for(1500, 1500, 1500, 1000,
                                            self.mapping, self.ranges, armed=True)
                except ValueError as error:
                    self.arm_result.configure(text=str(error), fg=ORANGE)
            mode = 'MSP RX bench input' if self.enabled else 'read-only telemetry'
            self.status.configure(text=f'Betaflight {version} · {mode}', fg=CYAN)
            self.poll()
        except TimeoutError as error:
            self.status.configure(text=str(error), fg=ORANGE)
            self.after(200, self.connect)
        except (OSError, ValueError, struct.error) as error:
            self.status.configure(text=str(error), fg=ORANGE)

    def send_rc(self, values):
        self.msp.request(200, struct.pack('<16H', *values), timeout=.04)

    def request_arm(self):
        if not self.arm_ready or self.arm_until or self.arm_held:
            return
        if (self.roll, self.pitch, self.yaw, self.throttle_preview) != (1500, 1500, 1500, 1000):
            return
        self.disarm_requested.clear()
        self.arm_sent_at = None
        self.arm_until = time.monotonic() + 2
        self.arm_result.configure(text='ARM requested · throttle 1000')

    def _emergency_key(self, event):
        if event.keysym.lower() == 'space':
            self.disarm()
            return 'break'

    def install_emergency_keys(self, widget):
        tags = tuple(widget.bindtags())
        if 'BenchEmergencyKeys' not in tags:
            widget.bindtags(('BenchEmergencyKeys',) + tags)
        for child in widget.winfo_children():
            self.install_emergency_keys(child)

    def disarm(self):
        self.disarm_requested.set()
        self.throttle_axis.reset(notify=False)
        self.yaw_axis.reset(notify=False)
        self.throttle_input(1000)
        self.yaw_only_input(1500)
        self.arm_until = 0
        self.arm_sent_at = None
        self.arm_held = False
        self.arm_ready = False
        self.arm_button.configure(state='disabled')
        self.arm_result.configure(text='DISARM / SPACE sent · throttle 1000', fg=ORANGE)
        if getattr(self, 'enabled', False) and hasattr(self, 'safe'):
            if self.pending_disarm is None or self.pending_disarm.done():
                self.pending_disarm = self.worker.submit(self.send_rc, self.safe)

    def prime_receiver(self):
        deadline = time.monotonic() + .35
        while not self.disarm_requested.is_set():
            self.send_rc(self.safe)
            if time.monotonic() >= deadline:
                status = self.msp.request(150, timeout=.05)
                blockers, = struct.unpack_from('<I', status, 17 + status[15])
                if blockers:
                    reason = describe_blockers(blockers, self.version)
                    raise ValueError(f'ARM blocked with switch off: {reason}')
                return
            self.disarm_requested.wait(.02)

    def arm_on_uart(self):
        self.prime_receiver()
        sent_at = time.monotonic()
        deadline = sent_at + .6
        status = None
        while not self.disarm_requested.is_set() and time.monotonic() < deadline:
            self.send_rc(self.arm)
            status = self.msp.request(150, timeout=.05)
            modes, = struct.unpack_from('<I', status, 6)
            blockers, = struct.unpack_from('<I', status, 17 + status[15])
            if modes & (1 << self.arm_bit):
                return status, sent_at
            if blockers:
                break
            self.disarm_requested.wait(.02)
        self.send_rc(self.safe)
        return status if status is not None else self.msp.request(150, timeout=.05), sent_at

    def exchange(self, values, instruments=False, prime=False):
        arm_sent = None
        if prime and not self.disarm_requested.is_set():
            status, arm_sent = self.arm_on_uart()
        else:
            if values is not None and values is self.arm and self.disarm_requested.is_set():
                values = self.safe
            if values is not None:
                self.send_rc(values)
            status = self.msp.request(150, timeout=.05)
        if (values is not None and values is self.arm) or arm_sent is not None:
            modes, = struct.unpack_from('<I', status, 6)
            if modes & (1 << self.arm_bit) and not self.disarm_requested.is_set():
                self.send_rc(self.arm)
            else:
                self.send_rc(self.safe)
        rc = self.msp.request(105, timeout=.04)
        telemetry = {}
        if instruments:
            commands = (108, 110, 104, 109, 106)
            command = commands[self.instrument_group]
            self.instrument_group = (self.instrument_group + 1) % len(commands)
            sensors, = struct.unpack_from('<H', status, 4)
            available = (command != 109 or sensors & 2) and (command != 106 or sensors & 8)
            if available:
                try:
                    telemetry[command] = self.msp.request(command, timeout=.02)
                except OSError:
                    pass
        return status, rc, telemetry, arm_sent

    def hold_on_uart(self):
        next_telemetry = 0
        try:
            while not self.disarm_requested.is_set():
                now = time.monotonic()
                timestamp, values = self.hold_input
                gap = now - timestamp
                if gap > .7:
                    raise TimeoutError(f'UI stopped updating armed inputs for {gap:.2f} s')
                if gap > .25:
                    # Keep ARM at idle through a brief display stall, without replaying stick input.
                    values = self.arm
                self.send_rc(values)
                if now >= next_telemetry:
                    status = self.msp.request(150, timeout=.025)
                    modes, = struct.unpack_from('<I', status, 6)
                    if not modes & (1 << self.arm_bit):
                        rc = self.msp.request(105, timeout=.025)
                        self.hold_feedback = status, rc, {}, None
                        break
                    if self.disarm_requested.is_set():
                        break
                    self.send_rc(values)
                    rc = self.msp.request(105, timeout=.025)
                    if self.disarm_requested.is_set():
                        break
                    self.send_rc(values)
                    motors = self.msp.request(104, timeout=.025)
                    self.hold_feedback = status, rc, {104: motors}, None
                    next_telemetry = now + .1
                self.disarm_requested.wait(max(0, .02 - (time.monotonic() - now)))
        finally:
            self.send_rc(self.safe)

    def update_instruments(self, telemetry):
        attitude = telemetry.get(108, b'')
        if len(attitude) == 6:
            roll, pitch, heading = struct.unpack('<3h', attitude)
            self.attitude.update_attitude(roll / 10, pitch / 10, heading % 360)
            self.attitude_stale = False
        analog = telemetry.get(110, b'')
        if analog:
            voltage = struct.unpack_from('<H', analog, 7)[0] / 100 if len(analog) >= 9 else analog[0] / 10
            if not voltage:
                self.battery.configure(text='Battery —', fg=MUTED)
            elif voltage < 9.9:
                self.battery.configure(text=f'Battery {voltage:.2f} V · LOW!', fg=RED)
            elif voltage < 10.5:
                self.battery.configure(text=f'Battery {voltage:.2f} V · WARN', fg=ORANGE)
            else:
                self.battery.configure(text=f'Battery {voltage:.2f} V', fg=MUTED)
        motors = telemetry.get(104, b'')
        if len(motors) >= 8:
            outputs = struct.unpack_from('<4H', motors)
            spread = (max(outputs) - min(outputs)) if all(outputs) else 0
            text = 'Motor output    ' + '    '.join(
                f'M{index} {value or "—"}' for index, value in enumerate(outputs, 1))
            if all(outputs) and max(outputs) > 1050:
                text += f'    Δ {spread}'
            color = (RED if all(outputs) and max(outputs) > 1050 and spread >= 350 else
                     ORANGE if all(outputs) and max(outputs) > 1050 and spread >= 200 else TEXT)
            self.motor_outputs.configure(text=text, fg=color)
        altitude = telemetry.get(109, b'')
        if len(altitude) >= 4:
            height, = struct.unpack_from('<i', altitude)
            self.cards['ALTITUDE'].configure(text=f'{height / 100:.2f} m')
        gps = telemetry.get(106, b'')
        if len(gps) >= 14:
            self.cards['GPS'].configure(text=f'{gps[1]} sats' if gps[0] else 'No fix')
            speed, = struct.unpack_from('<H', gps, 12)
            self.cards['GROUND SPEED'].configure(text=f'{speed / 100:.2f} m/s' if gps[0] else '—')


    def armed_channels(self):
        axes = (1500 + round((value - 1500) / 4) for value in (self.roll, self.pitch, self.yaw))
        return channels_for(*axes, min(self.throttle_limit, self.throttle_preview),
                            self.mapping, self.ranges, armed=True)

    def update_stick_channels(self):
        roll, pitch = self.roll, self.pitch
        if self.arm_held:
            roll, pitch = (1500 + round((value - 1500) / 4) for value in (roll, pitch))
        self.stick_channels.configure(text=f'Stick target   Roll {roll}   Pitch {pitch}   Yaw {self.yaw}   Throttle {self.throttle_preview}')

    def poll(self):
        try:
            if self.pending_disarm is not None and self.pending_disarm.done():
                disarm = self.pending_disarm
                self.pending_disarm = None
                disarm.result()
            if self.hold_task is not None:
                self.hold_input = time.monotonic(), self.armed_channels()
                if self.hold_task.done():
                    completed = self.hold_task
                    self.hold_task = None
                    completed.result()
                feedback = self.hold_feedback
                self.hold_feedback = None
                if feedback is None and self.hold_task is not None:
                    self.after(5, self.poll)
                    return
            else:
                feedback = None
            if feedback is None:
                if self.pending is None:
                    self.pending = self.worker.submit(self.exchange, self.safe if self.enabled else None)
                if not self.pending.done():
                    self.after(5, self.poll)
                    return
                completed = self.pending
                self.pending = None
                feedback = completed.result()
            status, rc, telemetry, arm_sent = feedback
            now = time.monotonic()
            modes, = struct.unpack_from('<I', status, 6)
            sensors, = struct.unpack_from('<H', status, 4)
            armed = bool(modes & (1 << self.arm_bit))
            active = {mode for bit, mode in enumerate(self.box_ids[:32]) if modes & (1 << bit)}
            self.cards['FLIGHT STATE'].configure(text='ARMED' if armed else 'DISARMED')
            self.cards['FLIGHT MODE'].configure(text='ANGLE' if 1 in active else
                                                'HORIZON' if 2 in active else 'ACRO')
            self.cards['RC INPUT'].configure(text='MSP RX' if self.enabled else 'Monitor')
            if not sensors & 2:
                self.cards['ALTITUDE'].configure(text='No barometer')
            if not sensors & 8:
                self.cards['GPS'].configure(text='Unavailable')
                self.cards['GROUND SPEED'].configure(text='—')
            blockers, = struct.unpack_from('<I', status, 17 + status[15])
            if self.link_interrupted and not armed and self.pending_disarm is None:
                self.link_interrupted = False
                self.status.configure(text='UART connected · MSP RX bench input', fg=CYAN)
                self.arm_result.configure(text='FC DISARMED · throttle 1000', fg=CYAN)
            if not self.link_interrupted and not armed and blockers:
                self.status.configure(text=f'FC arming blocked · {describe_blockers(blockers, self.version)}', fg=ORANGE)
            elif not self.link_interrupted:
                self.status.configure(text='UART connected · ' +
                                      ('MSP RX bench input' if self.enabled else 'read-only telemetry'), fg=CYAN)
            if self.arm_until and arm_sent is not None and self.arm_sent_at is None:
                self.arm_sent_at = arm_sent
                self.arm_until = arm_sent + 1.5
            if armed and self.arm_until and self.arm_sent_at is not None:
                self.arm_until = 0
                self.arm_held = True
                print('FC confirmed ARM', flush=True)
            elif self.arm_until and (now >= self.arm_until
                                     or self.arm_sent_at is not None):
                self.arm_until = 0
                reason = (describe_blockers(blockers, self.version) if blockers
                          else 'FC did not report ARMED' if self.arm_sent_at is not None
                          else 'ARM packet was not sent')
                self.arm_result.configure(text=f'ARM failed · {reason}', fg=ORANGE)
                print(f'ARM failed: {reason}', flush=True)

            if armed:
                text = 'FC ARMED · limited bench controls' if self.arm_held else 'FC ARMED · DISARM requested'
                self.arm_result.configure(text=text, fg=ORANGE)
            elif self.was_armed:
                unexpected = self.arm_held
                self.arm_held = False
                self.throttle_axis.reset(notify=False)
                self.throttle_input(1000)
                reason = describe_blockers(blockers, self.version) if blockers else 'no FC arming flags'
                if unexpected:
                    self.arm_result.configure(text=f'FC disarmed · {reason}', fg=ORANGE)
                    print(f'FC disarmed during ARM hold: {reason}', flush=True)
                else:
                    self.arm_result.configure(text='FC DISARMED · throttle 1000', fg=CYAN)
            if self.was_armed != armed:
                self.update_stick_channels()
            self.was_armed = armed

            centered = (self.roll, self.pitch, self.yaw, self.throttle_preview) == (1500, 1500, 1500, 1000)
            ready = (self.arm is not None and not armed and not blockers
                     and centered and not self.link_interrupted)
            if ready:
                if self.ready_since is None:
                    self.ready_since = now
            else:
                self.ready_since = None
            if not centered and self.arm_until:
                self.disarm()
            self.arm_ready = (self.ready_since is not None
                              and now - self.ready_since >= .1
                              and self.pending_disarm is None)
            if self.enabled:
                self.arm_button.configure(state='normal' if self.arm_ready and not self.arm_until else 'disabled')

            values = None
            if self.enabled:
                if self.arm_held or self.arm_until:
                    values = self.arm
                elif armed:
                    values = self.safe
                else:
                    values = channels_for(self.roll, self.pitch, self.yaw, self.throttle_preview,
                                          self.mapping, self.ranges)
            self.update_instruments(telemetry)
            sample_instruments = now >= self.next_instruments and not self.arm_until
            if sample_instruments:
                self.next_instruments = now + .1
            prime = values is self.arm and bool(self.arm_until) and self.arm_sent_at is None
            if self.arm_held:
                self.hold_input = now, self.armed_channels()
                if self.hold_task is None:
                    self.hold_task = self.worker.submit(self.hold_on_uart)
            elif self.hold_task is None:
                self.pending = self.worker.submit(self.exchange, values, sample_instruments, prime)
            roll, pitch, yaw, throttle = struct.unpack_from('<4H', rc)
            self.channels.configure(text=f'FC RC   Roll {roll}   Pitch {pitch}   '
                                         f'Yaw {yaw}   Throttle {throttle}')
            self.after(5 if self.enabled else 25, self.poll)
        except (OSError, ValueError, struct.error) as error:
            self.link_interrupted = True
            if not self.attitude_stale:
                self.attitude.delete('all')
                self.attitude.create_text(160, 147, text='Attitude unavailable', fill=MUTED)
                self.battery.configure(text='Battery —')
                for card in self.cards.values():
                    card.configure(text='—')
                self.motor_outputs.configure(text='Motor output    —')
                self.attitude_stale = True
            self.disarm()
            self.status.configure(text=f'UART retrying · {error}', fg=ORANGE)
            self.arm_result.configure(text=str(error), fg=ORANGE)
            print(f'Bench link: {error}', flush=True)
            self.after(150, self.poll)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/ttyTHS1')
    parser.add_argument('--temporary-msp-rx', action='store_true',
                        help='Temporarily switch receivers for an unarmed, props-removed bench test')
    args = parser.parse_args()
    msp = SerialMSP(args.port)
    original = None
    window = None

    def stop(_signum, _frame):
        if window is not None:
            window.quit()

    for signum in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, stop)
    try:
        if args.temporary_msp_rx:
            if msp.request(2) != b'BTFL':
                raise ValueError('Expected Betaflight')
            require_disarmed(msp)
            features = receiver_features(msp)
            if not features & (1 << 13) or features & (1 << 14):
                raise ValueError('Expected Serial RX before the temporary switch')
            original = features
            print(f'Saved original receiver feature mask {original:#010x}', flush=True)
            reboot_with_features(msp, (features & ~(1 << 13)) | (1 << 14))
            print('MSP RX enabled for this bench session', flush=True)
        window = BenchDesk(msp, allow_input=original is not None)
        if original is not None:
            window.after(180000, window.quit)
        window.mainloop()
    finally:
        try:
            try:
                if window is not None:
                    window.disarm()
                    window.worker.shutdown(wait=True)
            finally:
                if original is not None:
                    time.sleep(.5)
                    reboot_with_features(msp, original)
                    print('Original Serial RX restored and verified', flush=True)
        finally:
            msp.close()


if __name__ == '__main__':
    main()
