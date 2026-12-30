"""Run Flight Desk locally with MSP telemetry and optional bench controls from Jetson."""
import argparse
import json
import os
import select
import socket
import struct
import time
import tkinter as tk
from tkinter import ttk

from app import BG, CYAN, MUTED, ORANGE, button as ui_button, label

from fc_bench import (BenchDesk, SerialMSP, receiver_features, reboot_with_features,
                      require_disarmed)
from transport import channels_for, frame, mode_ranges

MONITOR_BENCH_THROTTLE_LIMIT = 2000
DEFAULT_TAKEOFF_THROTTLE = 1550
DEFAULT_TAKEOFF_DURATION = 0.8
DEFAULT_LAND_FLOOR = 1150
DEFAULT_LAND_DURATION = 2.5
GYRO_RAW_SCALE = 4.096  # Betaflight Configurator MSP_RAW_IMU dps scale (MPU6000)
GYRO_DRIFT_WARN_DPS = 0.6
YAW_DRIFT_WARN_DPS = 0.45
COMMANDS = (2, 3, 36, 64, 34, 119, 101, 150, 105, 108, 110, 104, 109, 106, 116, 102)
def position_hold_active(box_names, box_ids, status):
    names = box_names.decode('ascii', errors='replace').rstrip(';').split(';')
    if len(names) != len(box_ids) or len(status) < 10:
        return False
    modes, = struct.unpack_from('<I', status, 6)
    return any(''.join(name.upper().split()) in ('POSHOLD', 'POSITIONHOLD')
               and modes & (1 << index) for index, name in enumerate(names[:32]))


def firmware_version(info):
    if len(info) >= 4 and info[3] and len(info) >= 4 + info[3]:
        return info[4:4 + info[3]].decode('ascii', errors='replace')
    return '.'.join(map(str, info[:3]))


def msp_receiver_features(features, version):
    serial_rx = 1 << 3
    msp_rx = 1 << 14
    # The previous vendor 4.3.2 build used bit 13 for Serial RX.
    if version == '4.3.2' and not features & serial_rx:
        serial_rx = 1 << 13
    if features & msp_rx and not features & (serial_rx | (1 << 13) | (1 << 25) | 3):
        return features
    if not features & serial_rx or features & msp_rx:
        raise ValueError(f'Expected Serial RX or MSP RX ({version}, features {features:#010x})')
    return (features & ~serial_rx) | msp_rx


class MonitorSerialMSP(SerialMSP):
    def request(self, command, payload=b'', timeout=.6):
        packet = frame(command, payload)
        if os.write(self.fd, packet) != len(packet):
            raise OSError('Incomplete UART write')
        response = bytearray()
        deadline = time.monotonic() + timeout
        while (remaining := deadline - time.monotonic()) > 0:
            if not select.select([self.fd], [], [], remaining)[0]:
                break
            try:
                chunk = os.read(self.fd, 512)
                if not chunk:
                    raise ConnectionError('FC serial device disconnected')
                response.extend(chunk)
            except BlockingIOError:
                continue
            while len(response) >= 6:
                if response[:3] not in (b'$M>', b'$M!'):
                    del response[0]
                    continue
                end = 6 + response[3]
                if len(response) < end:
                    break
                candidate = response[:end]
                del response[:end]
                checksum = 0
                for value in candidate[3:]:
                    checksum ^= value
                if checksum or candidate[4] != command:
                    continue
                if candidate[2] == ord('!'):
                    raise OSError(f'FC rejected MSP command {command}')
                return candidate[5:-1]
        raise TimeoutError(f'No MSP response to command {command}')


def identify_fc(msp, uart):
    for attempt in range(3):
        try:
            variant = msp.request(2)
        except TimeoutError as error:
            if attempt == 2:
                raise TimeoutError(f'No MSP response from FC on {uart} at 115200 (3 attempts)') from error
            time.sleep(.1)
            continue
        if variant != b'BTFL':
            raise ValueError('Expected Betaflight')
        return


class BenchReceiver:
    def __init__(self, msp, throttle_limit=MONITOR_BENCH_THROTTLE_LIMIT):
        self.msp = msp
        self.throttle_limit = throttle_limit
        self.arm_bit = require_disarmed(msp)
        boxes = list(msp.request(119))[:32]
        self.mode_bits = {name: boxes.index(mode) for name, mode in (("Angle", 1), ("Horizon", 2)) if mode in boxes}
        self.mapping = list(msp.request(64))
        if set(self.mapping[:4]) != {0, 1, 2, 3}:
            raise ValueError('Unexpected receiver channel map')
        self.ranges = mode_ranges(msp.request(34))
        self.supported_modes = [name for name, mode in (("Angle", 1), ("Horizon", 2))
                                if name in self.mode_bits and any(r.mode == mode for r in self.ranges)]
        if not self.supported_modes:
            raise ValueError('Configure ANGLE or HORIZON in Betaflight Modes.')
        self.mode = self.supported_modes[0]
        self.actual_armed = False
        self.safe = self.channels((1500, 1500, 1500, 1000), False, angle=False)
        for name in self.supported_modes:
            self.mode = name
            self.channels((1500, 1500, 1500, 1000), True)
        self.mode = self.supported_modes[0]
        self.seen_arm = 0
        self.armed = False
        self.arm_until = 0
        self.ready_since = None
        self.last_status = None
        self.values = (1500, 1500, 1500, 1000)
        self.last_input = 0
        self.failsafe_hold = False
        self.manual_disarm = False
        self.error = ''

    def channels(self, values, armed, angle=True):
        return channels_for(*values, self.mapping, self.ranges, armed=armed, angle=angle and self.mode == "Angle",
                            horizon=angle and self.mode == "Horizon")

    def send(self, channels):
        self.msp.request(200, struct.pack('<16H', *channels), timeout=.08)

    def clear_arm(self):
        self.arm_until = 0
        self.armed = False

    def lose_input(self, reason, yield_to_fc=False):
        if yield_to_fc and (self.actual_armed or self.armed or self.arm_until):
            self.failsafe_hold = True
            self.error = f'{reason} · Yielded to FC failsafe'
        elif self.armed or self.arm_until:
            self.error = f'{reason} · DISARM requested'
        self.clear_arm()
        self.ready_since = None
        self.last_input = 0
        self.values = (1500, 1500, 1500, 1000)

    def accept(self, message, now, session_start):
        sequence = message.get('arm')
        stamp = message.get('stamp')
        values = message.get('axes')
        if (type(sequence) is not int or sequence < 0 or type(stamp) not in (int, float)
                or not isinstance(values, list) or len(values) != 4
                or any(type(value) is not int or not 1000 <= value <= 2000 for value in values)):
            raise ValueError('Invalid bench input')
        new_arm = sequence > self.seen_arm
        self.seen_arm = max(sequence, self.seen_arm)
        if not session_start <= stamp <= now or now - stamp >= .8:
            self.lose_input('Laptop input expired', yield_to_fc=True)
            return
        if stamp < self.last_input:
            return
        self.last_input = stamp
        requested_mode = message.get('mode', 'Angle')
        if requested_mode not in self.supported_modes:
            self.lose_input('Unsupported flight mode')
            return
        if requested_mode != self.mode:
            if self.actual_armed or self.armed or self.arm_until or message.get('want_arm') is True:
                self.lose_input('Mode change requires DISARM')
                return
            self.mode = requested_mode
            self.ready_since = None
            self.error = ''
        self.values = (*values[:3], min(values[3], self.throttle_limit))
        if message.get('want_arm') is not True:
            if self.failsafe_hold and self.actual_armed and message.get('force_disarm') is not True:
                # Never let a delayed/non-explicit UI packet cancel Betaflight AUTO-LAND.
                return
            self.manual_disarm = True
            self.failsafe_hold = False
            self.clear_arm()
            return
        if new_arm:
            if self.actual_armed or self.armed or self.arm_until:
                return
            if self.failsafe_hold:
                self.error = 'Click DISARM first to clear FC failsafe hold'
                return
            if (self.ready_since is None or now - self.ready_since < .35
                    or self.last_status is None or now - self.last_status >= .2
                    or tuple(values) != (1500, 1500, 1500, 1000)):
                self.clear_arm()
                self.error = 'ARM refused: FC not ready or sticks not neutral'
                return
            self.manual_disarm = False
            self.error = ''
            self.arm_until = now + 1.0
        elif self.arm_until and tuple(values) != (1500, 1500, 1500, 1000):
            self.clear_arm()
            self.error = 'ARM cancelled: sticks moved before confirmation' 

    def update_status(self, status, now):
        modes, = struct.unpack_from('<I', status, 6)
        blockers, = struct.unpack_from('<I', status, 17 + status[15])
        actual = bool(modes & (1 << self.arm_bit))
        self.actual_armed = actual
        self.last_status = now
        if not actual and self.failsafe_hold:
            self.failsafe_hold = False
        angle = bool(modes & (1 << self.mode_bits[self.mode])) and not any(
            modes & (1 << bit) for name, bit in self.mode_bits.items() if name != self.mode)
        if self.arm_until and actual and angle:
            self.armed = True
            self.arm_until = 0
        elif (self.armed or self.arm_until) and not angle:
            self.error = f'FC did not confirm {self.mode.upper()} · DISARM requested'
            self.clear_arm()
        elif self.arm_until and (blockers or now >= self.arm_until):
            self.error = f'ARM not confirmed · FC flags {blockers:#010x}'
            self.clear_arm()
        elif self.armed and not actual:
            self.error = f'FC disarmed · flags {blockers:#010x}'
            self.clear_arm()
        if actual or blockers or not angle or self.failsafe_hold:
            self.ready_since = None
        elif self.ready_since is None:
            self.ready_since = now

    def tick(self, now):
        if self.failsafe_hold:
            # Stop sending RC so Betaflight's own failsafe (AUTO-LAND -> DISARM) runs.
            return
        if now - self.last_input >= .8:
            self.lose_input('Laptop input lost', yield_to_fc=not self.manual_disarm)
            if not self.failsafe_hold:
                self.send(self.safe)
            return
        if (self.last_status is None or now - self.last_status >= .55):
            self.lose_input('FC status expired', yield_to_fc=not self.manual_disarm)
            if not self.failsafe_hold:
                self.send(self.safe)
            return
        if self.arm_until and now >= self.arm_until:
            self.clear_arm()
            self.error = 'ARM confirmation timed out'
        if self.arm_until:
            self.send(self.channels((1500, 1500, 1500, 1000), True))
        elif self.armed and self.actual_armed:
            self.send(self.channels(self.values, True))
        else:
            # Never forward nonzero sticky throttle while disarmed.
            self.send(self.channels((1500, 1500, 1500, 1000), False))


def stream(client, msp, receiver):
    initial = {command: msp.request(command).hex() for command in COMMANDS[:6]}
    try:
        initial[116] = msp.request(116).hex()
    except OSError:
        pass
    snapshot = dict(initial)
    pending = bytearray()
    session_start = time.monotonic()
    next_status = next_snapshot = next_optional = 0
    optional = (108, 110, 104, 109, 106, 102)
    instrument = 0
    rc_timeouts = 0
    status = b''
    client.setblocking(False)
    while True:
        now = time.monotonic()
        if receiver:
            try:
                data = client.recv(4096)
            except BlockingIOError:
                data = None
            if data == b'':
                return
            if data:
                pending.extend(data)
                if len(pending) > 8192:
                    raise ValueError('Bench input exceeds buffer limit')
                while (newline := pending.find(b'\n')) >= 0:
                    message = json.loads(pending[:newline])
                    del pending[:newline + 1]
                    receiver.accept(message, now, session_start)
            try:
                receiver.tick(time.monotonic())
                rc_timeouts = 0
            except TimeoutError as error:
                rc_timeouts += 1
                if rc_timeouts < 4:
                    print(f'MSP RC timeout {rc_timeouts}/4 (retrying): {error}', flush=True)
                else:
                    print(f'MSP RC timeout {rc_timeouts}/4 (yielding to FC failsafe): {error}', flush=True)
                    receiver.lose_input(str(error), yield_to_fc=True)
                    rc_timeouts = 0
                    # Only send safe frame if already disarmed; while armed, stop RC
                    # so Betaflight's configured failsafe (AUTO-LAND -> DISARM) runs.
                    if not receiver.failsafe_hold:
                        try:
                            receiver.send(receiver.safe)
                        except TimeoutError:
                            pass
        if now >= next_status:
            try:
                status = msp.request(150, timeout=.08 if receiver else .2)
                if receiver:
                    receiver.update_status(status, time.monotonic())
                snapshot[105] = msp.request(105, timeout=.06 if receiver else .2).hex()
                snapshot[150] = status.hex()
                snapshot[101] = snapshot[150]
            except TimeoutError as error:
                if receiver:
                    # Tolerate isolated UART glitches; BenchReceiver.tick() still
                    # enforces the 550 ms FC-status watchdog and yields to FC failsafe.
                    print(f'MSP status timeout (retrying): {error}', flush=True)
                    next_status = time.monotonic() + .01
                    continue
                # Read-only snapshots resume when both status and RC are fresh.
                next_status = now + .1
                continue
            next_status = now + .04
        if now >= next_snapshot and 105 in snapshot:
            if now >= next_optional:
                command = optional[instrument]
                instrument = (instrument + 1) % len(optional)
                sensors, = struct.unpack_from('<H', status, 4)
                try:
                    if command == 102 and receiver and receiver.actual_armed:
                        pass  # Skip raw IMU gyro-drift check while armed to save UART bandwidth.
                    elif (command != 109 or sensors & 2) and (command != 106 or sensors & 8):
                        snapshot[command] = msp.request(command, timeout=.05 if receiver else .12).hex()
                except OSError:
                    snapshot.pop(command, None)
                next_optional = now + (.25 if receiver and receiver.actual_armed else .1)
            packet = dict(snapshot, stamp=now, control=bool(receiver),
                          ready=bool(receiver and receiver.ready_since is not None
                                     and now - receiver.ready_since >= .35
                                     and now - receiver.last_input < .8
                                     and not receiver.arm_until),
                          error=receiver.error if receiver else '',
                          selected_mode=receiver.mode if receiver else None,
                          supported_modes=receiver.supported_modes if receiver else [],
                          throttle_limit=receiver.throttle_limit if receiver else MONITOR_BENCH_THROTTLE_LIMIT,
                          arm_sequence=receiver.seen_arm if receiver else 0)
            client.sendall(json.dumps(packet).encode() + b'\n')
            next_snapshot = now + .1
        time.sleep(max(0, .02 - (time.monotonic() - now)))


def serve(port, uart, control, throttle_limit=MONITOR_BENCH_THROTTLE_LIMIT):
    with socket.socket() as server:
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(('127.0.0.1', port))
        server.listen(1)
        server.settimeout(90)
        print(f'Monitor listening on {port}', flush=True)
        client, _ = server.accept()
        with client:
            msp = MonitorSerialMSP(uart)
            original = None
            receiver = None
            try:
                try:
                    identify_fc(msp, uart)
                except (TimeoutError, ValueError) as error:
                    print(error, flush=True)
                    client.settimeout(1)
                    client.sendall(json.dumps({'connection_error': str(error)}).encode() + b'\n')
                    return
                if control:
                    features = receiver_features(msp)
                    version = firmware_version(msp.request(3))
                    bench_features = msp_receiver_features(features, version)
                    receiver = BenchReceiver(msp, throttle_limit=throttle_limit)
                    if throttle_limit > MONITOR_BENCH_THROTTLE_LIMIT:
                        print(f'WARNING: bench throttle limit raised to {throttle_limit}', flush=True)
                    if bench_features != features:
                        original = features
                        reboot_with_features(msp, bench_features)
                        print('MSP RX enabled for Monitor bench session', flush=True)
                    else:
                        print('MSP RX already enabled for Monitor bench session', flush=True)
                stream(client, msp, receiver)
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                try:
                    try:
                        if receiver is not None:
                            if receiver.actual_armed and not receiver.manual_disarm:
                                print('Connection ended while armed; stopping RC to yield to FC failsafe', flush=True)
                            else:
                                try:
                                    receiver.send(receiver.safe)
                                except OSError:
                                    pass
                    finally:
                        if original is not None:
                            reboot_with_features(msp, original)
                            print('Original Serial RX restored and verified', flush=True)
                finally:
                    msp.close()


class SnapshotMSP:
    def __init__(self, port):
        self.socket = socket.create_connection(('127.0.0.1', port), timeout=5)
        self.socket.setblocking(False)
        self.pending = bytearray()
        self.last = {}
        self.updated_at = 0

    def request(self, command, payload=b'', timeout=.6):
        if payload or command not in COMMANDS:
            raise ValueError('Monitor connection only supports telemetry')
        while True:
            try:
                data = self.socket.recv(16384)
            except BlockingIOError:
                break
            if not data:
                raise ConnectionError(self.last.get('connection_error', 'Jetson monitor disconnected'))
            self.pending.extend(data)
            if len(self.pending) > 65536:
                raise ConnectionError('Invalid telemetry stream')
            while (newline := self.pending.find(b'\n')) >= 0:
                self.last = json.loads(self.pending[:newline])
                del self.pending[:newline + 1]
                self.updated_at = time.monotonic()
        if 'connection_error' in self.last:
            raise ConnectionError(self.last['connection_error'])
        if time.monotonic() - self.updated_at > 2:
            raise TimeoutError('Waiting for telemetry from Jetson')
        try:
            return bytes.fromhex(self.last[str(command)])
        except KeyError:
            raise OSError(f'Telemetry {command} unavailable') from None


class MonitorDesk(BenchDesk):
    throttle_limit = MONITOR_BENCH_THROTTLE_LIMIT

    def __init__(self, msp, throttle_limit=MONITOR_BENCH_THROTTLE_LIMIT,
                 takeoff_throttle=DEFAULT_TAKEOFF_THROTTLE,
                 takeoff_duration=DEFAULT_TAKEOFF_DURATION,
                 land_floor=DEFAULT_LAND_FLOOR,
                 land_duration=DEFAULT_LAND_DURATION):
        self._requested_limit = throttle_limit
        self.throttle_limit = throttle_limit
        self.takeoff_throttle = takeoff_throttle
        self.takeoff_duration = takeoff_duration
        self.land_floor = land_floor
        self.land_duration = land_duration
        self._takeoff_after = None
        self._takeoff_started_at = None
        self._takeoff_start = 1000
        self._takeoff_target = None
        self._in_takeoff_step = False
        self._land_after = None
        self._land_started_at = None
        self._land_start = 1000
        self._in_land_step = False
        self._hdg_history = []
        self._gyro_warning = ''
        self._tx_blocked_for_failsafe = False
        self._last_tx_at = 0.0
        self._dirty = False
        self._suppress_tx = False
        super().__init__(msp, allow_input=True)
        controls = self.arm_button.master
        land_widget = None
        for widget in controls.winfo_children():
            if isinstance(widget, tk.Button) and widget['text'] in ('ALT HOLD', 'POSITION HOLD'):
                widget.destroy()
            elif isinstance(widget, tk.Button) and widget['text'] == 'LAND':
                land_widget = widget
        self.takeoff_button = ui_button(controls, f'TAKEOFF ({takeoff_throttle})',
                                        self.start_takeoff, accent=True)
        self.takeoff_button.configure(state='disabled', bg='#2a3342')
        if land_widget is not None:
            self.takeoff_button.pack(side='left', padx=4, before=land_widget)
            land_widget.configure(command=self.start_land, state='disabled',
                                  bg='#2a3342', fg=BG, activebackground=ORANGE,
                                  activeforeground=BG)
            self.land_button = land_widget
        else:
            self.takeoff_button.pack(side='left', padx=4)
            self.land_button = ui_button(controls, 'LAND', self.start_land)
            self.land_button.configure(state='disabled', bg='#2a3342', fg=BG)
            self.land_button.pack(side='left', padx=4)
        self.disarm_buttons = [
            widget for widget in controls.winfo_children()
            if isinstance(widget, tk.Button) and widget['text'] in ('DISARM', 'EMERGENCY STOP / SPACE')
        ]
        for button in self.disarm_buttons:
            button.configure(state='disabled')
        self.install_emergency_keys(self.takeoff_button)
        self.install_emergency_keys(self.land_button)
        self.title('Aeroloop Flight Desk · FC monitor')
        self.arm_sequence = 0
        self.arm_requested = False
        self.last_input_stamp = None
        # Slightly tighten vertical padding so bottom mode row stays visible.
        self.throttle_display.pack_configure(pady=(6, 0))
        self.arm_result.pack_configure(pady=(6, 4))
        self.motor_outputs.pack_configure(pady=(6, 0))
        self.stick_channels.pack_configure(pady=(4, 0))
        self.channels.pack_configure(pady=(6, 8))
        mode_panel = tk.Frame(self, bg=BG)
        mode_panel.pack(fill='x', padx=16, pady=(0, 8))
        label(mode_panel, 'FLIGHT MODE', 9, MUTED, bold=True).pack(anchor='w', pady=(0, 4))
        mode_picker = tk.Frame(mode_panel, bg=BG)
        mode_picker.pack(fill='x', pady=(0, 5))
        self.selected_mode = tk.StringVar(value='Angle')
        self.mode_buttons = {}
        for name in ('Angle', 'Horizon'):
            widget = ttk.Radiobutton(mode_picker, text=name, value=name,
                                     variable=self.selected_mode, command=self.transmit,
                                     takefocus=False)
            widget.state(['disabled'])
            widget.pack(side='left', padx=(0, 10))
            self.mode_buttons[name] = widget
        self.install_emergency_keys(mode_panel)
        self.after(0, self.send_inputs)

    def connect(self):
        # BenchDesk uses this flag for opening a local RC writer. The Monitor
        # sends complete input snapshots instead and the Jetson owns MSP RX.
        self.allow_input = False
        super().connect()
        version = self.msp.last.get('3')
        if version:
            self.version = firmware_version(bytes.fromhex(version))

    def arm_blocker(self):
        snapshot = self.msp.last
        if time.monotonic() - self.msp.updated_at >= .8:
            return 'Waiting for fresh telemetry from Jetson'
        if not snapshot.get('control'):
            return 'Jetson is read-only. Start Terminal 1 with --serve --control.'
        if self.was_armed:
            return 'FC is already armed'
        if self.arm_requested:
            return 'Waiting for FC to confirm ARM'
        if (self.roll, self.pitch, self.yaw, self.throttle_preview) != (1500, 1500, 1500, 1000):
            return 'Release both sticks and return throttle to minimum'
        if self.selected_mode.get() not in snapshot.get('supported_modes', []):
            return 'Selected mode is not configured on FC'
        if snapshot.get('selected_mode') != self.selected_mode.get():
            return 'Waiting for mode selection confirmation'
        if not snapshot.get('ready'):
            mode_bits = snapshot.get('150')
            boxes = snapshot.get('119')
            if mode_bits and boxes:
                ids = bytes.fromhex(boxes)[:32]
                status = bytes.fromhex(mode_bits)
                active, = struct.unpack_from('<I', status, 6)
                if len(status) >= 21 and len(status) >= 21 + status[15]:
                    flags, = struct.unpack_from('<I', status, 17 + status[15])
                    if flags & 4:
                        return 'FC arming blocked · RXLOSS'
                    if flags:
                        return f'FC arming blocked · flags {flags:#010x}'
                mode_id = 1 if self.selected_mode.get() == 'Angle' else 2
                if mode_id not in ids or not active & (1 << ids.index(mode_id)):
                    return f'Waiting for FC to confirm {self.selected_mode.get().upper()}'
            return 'Waiting for FC arming checks'
        return None

    def request_arm(self):
        blocker = self.arm_blocker()
        if blocker:
            self.arm_result.configure(text=blocker)
            return
        self.arm_sequence += 1
        self.arm_requested = True
        self._tx_blocked_for_failsafe = False
        self.arm_result.configure(text='ARM requested')
        self.transmit()

    def _schedule_transmit(self, force=False):
        if self._suppress_tx:
            return
        if force or time.monotonic() - self._last_tx_at >= .02:
            self.transmit()
        else:
            self._dirty = True

    def takeoff_target(self):
        return min(self.takeoff_throttle, self.throttle_limit)

    def takeoff_blocker(self):
        snapshot = self.msp.last
        if time.monotonic() - self.msp.updated_at >= .8 or not snapshot.get('control'):
            return 'Waiting for Jetson control link'
        if not self.was_armed or not self.arm_requested:
            return 'ARM FC first before takeoff'
        if self._takeoff_target is not None:
            return 'TAKEOFF ramp in progress'
        if self._land_started_at is not None:
            return 'LAND ramp in progress'
        if (self.roll, self.pitch, self.yaw) != (1500, 1500, 1500):
            return 'Center Roll/Pitch/Yaw before takeoff'
        target = self.takeoff_target()
        if self.throttle_preview >= target:
            return f'Throttle already at/above {target}'
        if snapshot.get('error') and snapshot.get('arm_sequence') == self.arm_sequence:
            return snapshot['error']
        return None

    def start_takeoff(self):
        blocker = self.takeoff_blocker()
        if blocker:
            self.arm_result.configure(text=blocker)
            return
        target = self.takeoff_target()
        # Jump gently past the low ground-windup zone (1001-1149) then ramp smoothly.
        start = max(self.throttle_preview, min(1150, target))
        self._takeoff_start = start
        self._takeoff_target = target
        self._takeoff_started_at = time.monotonic()
        self.takeoff_button.configure(state='disabled')
        self.arm_result.configure(text=f'TAKEOFF ramp → {target} ({start}) · Space/drag to cancel')
        self._step_takeoff()

    def cancel_takeoff(self, message=None):
        if self._takeoff_after is not None:
            try:
                self.after_cancel(self._takeoff_after)
            except tk.TclError:
                pass
            self._takeoff_after = None
        was_active = self._takeoff_target is not None
        self._takeoff_target = None
        self._takeoff_started_at = None
        if was_active and message:
            self.arm_result.configure(text=message)

    def _step_takeoff(self):
        self._takeoff_after = None
        if self._takeoff_target is None or self._takeoff_started_at is None:
            return
        connected = time.monotonic() - self.msp.updated_at < .8 and bool(self.msp.last.get('control'))
        if not connected or not self.was_armed or not self.arm_requested:
            self.cancel_takeoff('TAKEOFF cancelled · FC not armed or link lost')
            return
        elapsed = time.monotonic() - self._takeoff_started_at
        fraction = min(1.0, elapsed / max(0.05, self.takeoff_duration))
        value = round(self._takeoff_start + fraction * (self._takeoff_target - self._takeoff_start))
        self._in_takeoff_step = True
        try:
            self.throttle_axis.show(value)
            self.throttle_input(value)
        finally:
            self._in_takeoff_step = False
        self._schedule_transmit(force=fraction >= 1.0)
        if fraction >= 1.0:
            self._takeoff_target = None
            self._takeoff_started_at = None
            self.arm_result.configure(text=f'TAKEOFF done · throttle {value} (sticky)')
            return
        self.arm_result.configure(text=f'TAKEOFF ramp → {self._takeoff_target} ({value}) · Space/drag to cancel')
        self._takeoff_after = self.after(20, self._step_takeoff)

    def land_blocker(self):
        snapshot = self.msp.last
        if time.monotonic() - self.msp.updated_at >= .8 or not snapshot.get('control'):
            return 'Waiting for Jetson control link'
        if not self.was_armed or not self.arm_requested:
            return 'FC is not armed'
        if self._land_started_at is not None:
            return 'LAND ramp in progress'
        if snapshot.get('error') and snapshot.get('arm_sequence') == self.arm_sequence:
            return snapshot['error']
        return None

    def start_land(self):
        blocker = self.land_blocker()
        if blocker:
            self.arm_result.configure(text=blocker)
            return
        self.cancel_takeoff()
        if self.throttle_preview <= self.land_floor:
            self.disarm()
            self.arm_result.configure(text='LAND done · DISARM sent · throttle 1000')
            return
        self._land_start = self.throttle_preview
        self._land_started_at = time.monotonic()
        self.land_button.configure(state='disabled', bg='#2a3342')
        self.arm_result.configure(
            text=f'LAND ramp {self._land_start} → {self.land_floor} → DISARM · Space/drag to cancel')
        self._step_land()

    def cancel_land(self, message=None):
        if self._land_after is not None:
            try:
                self.after_cancel(self._land_after)
            except tk.TclError:
                pass
            self._land_after = None
        was_active = self._land_started_at is not None
        self._land_started_at = None
        if was_active and message:
            self.arm_result.configure(text=message)

    def _step_land(self):
        self._land_after = None
        if self._land_started_at is None:
            return
        connected = time.monotonic() - self.msp.updated_at < .8 and bool(self.msp.last.get('control'))
        if not connected or not self.was_armed or not self.arm_requested:
            self.cancel_land('LAND cancelled · FC not armed or link lost')
            return
        elapsed = time.monotonic() - self._land_started_at
        fraction = min(1.0, elapsed / max(0.2, self.land_duration))
        value = round(self._land_start - fraction * (self._land_start - self.land_floor))
        self._in_land_step = True
        try:
            self.throttle_axis.show(value)
            self.throttle_input(value)
        finally:
            self._in_land_step = False
        self._schedule_transmit(force=fraction >= 1.0)
        if fraction >= 1.0:
            self._land_started_at = None
            self.disarm()
            self.arm_result.configure(text='LAND done · DISARM sent · throttle 1000')
            return
        self.arm_result.configure(
            text=f'LAND ramp → {self.land_floor} ({value}) → DISARM · Space/drag to cancel')
        self._land_after = self.after(20, self._step_land)

    def throttle_input(self, value):
        if not self._in_takeoff_step and self._takeoff_target is not None:
            self.cancel_takeoff('TAKEOFF cancelled · manual throttle')
        if not self._in_land_step and self._land_started_at is not None:
            self.cancel_land('LAND cancelled · manual throttle')
        super().throttle_input(value)
        self._schedule_transmit(force=self.throttle_preview == 1000)

    def yaw_only_input(self, value):
        super().yaw_only_input(value)
        self._schedule_transmit(force=self.yaw == 1500)

    def tilt_input(self, x, y):
        super().tilt_input(x, y)
        self._schedule_transmit(force=self.roll == 1500 and self.pitch == 1500)

    def disarm(self):
        self.cancel_takeoff()
        self.cancel_land()
        self.arm_requested = False
        self._tx_blocked_for_failsafe = False
        self._suppress_tx = True
        try:
            self.right.reset(notify=False)
            self.roll = self.pitch = 1500
            super().disarm()
        finally:
            self._suppress_tx = False
        self.transmit(force_disarm=True)

    def transmit(self, force_disarm=False):
        msp = self.msp
        if self._tx_blocked_for_failsafe and not force_disarm:
            return
        if (not msp.last.get('control')
                or (not force_disarm and time.monotonic() - msp.updated_at >= .8)):
            return
        if 'stamp' not in msp.last:
            return
        packet = dict(stamp=msp.last['stamp'], arm=self.arm_sequence,
                      want_arm=self.arm_requested, mode=self.selected_mode.get(),
                      force_disarm=bool(force_disarm),
                      axes=[self.roll, self.pitch, self.yaw, self.throttle_preview])
        try:
            msp.socket.sendall(json.dumps(packet).encode() + b'\n')
            self.last_input_stamp = packet['stamp']
            self._last_tx_at = time.monotonic()
            self._dirty = False
        except OSError:
            if not self.was_armed:
                self.arm_requested = False

    def send_inputs(self):
        connected = time.monotonic() - self.msp.updated_at < .8 and bool(self.msp.last.get('control'))
        if not connected and not self.was_armed:
            self.arm_requested = False
        if connected and (self._dirty or self.msp.last.get('stamp') != self.last_input_stamp):
            self.transmit()
        self.after(20, self.send_inputs)

    def update_position_status(self):
        snapshot = self.msp.last
        keys = ('116', '119', '150')
        if (time.monotonic() - self.msp.updated_at < .8
                and all(key in snapshot for key in keys)
                and position_hold_active(*(bytes.fromhex(snapshot[key]) for key in keys))):
            self.cards['FLIGHT MODE'].configure(text='POSITION HOLD')

    def update_gyro_warning(self, connected):
        if not connected or self.was_armed:
            self._hdg_history.clear()
            self._gyro_warning = ''
            return
        now = time.monotonic()
        snapshot = self.msp.last
        gyro_warn = ''
        raw = snapshot.get('102')
        if raw:
            data = bytes.fromhex(raw)
            if len(data) >= 12:
                gx, gy, gz = (value / GYRO_RAW_SCALE for value in struct.unpack_from('<3h', data, 6))
                if max(abs(gx), abs(gy), abs(gz)) >= GYRO_DRIFT_WARN_DPS:
                    gyro_warn = f'GYRO DRIFT ({gx:+.2f}, {gy:+.2f}, {gz:+.2f} °/s) · Keep still & reboot FC'
        if not gyro_warn and '108' in snapshot:
            att = bytes.fromhex(snapshot['108'])
            if len(att) == 6:
                hdg = struct.unpack('<3h', att)[2] % 360
                self._hdg_history.append((now, hdg))
                cutoff = now - 2.0
                while len(self._hdg_history) > 2 and self._hdg_history[0][0] < cutoff:
                    self._hdg_history.pop(0)
                t0, h0 = self._hdg_history[0]
                dt = now - t0
                if dt >= 1.5:
                    delta = (hdg - h0 + 180) % 360 - 180
                    rate = delta / dt
                    if abs(rate) >= YAW_DRIFT_WARN_DPS:
                        gyro_warn = f'GYRO/YAW DRIFT ({rate:+.2f} °/s) · Keep still & reboot FC'
        self._gyro_warning = gyro_warn

    def poll(self):
        super().poll()
        self.update_position_status()
        connected = time.monotonic() - self.msp.updated_at < .8 and bool(self.msp.last.get('control'))
        self.update_gyro_warning(connected)
        supported = self.msp.last.get('supported_modes', [])
        if connected and supported and self.selected_mode.get() not in supported and not self.was_armed and not self.arm_requested:
            self.selected_mode.set(supported[0])
        for name, widget in self.mode_buttons.items():
            widget.state(['!disabled'] if connected and name in supported and not self.was_armed and not self.arm_requested else ['disabled'])
        for button in self.disarm_buttons:
            state = 'normal' if connected else 'disabled'
            if button['state'] != state:
                button.configure(state=state)
        if connected and not self.was_armed and not self.arm_requested:
            remote_limit = self.msp.last.get('throttle_limit', self._requested_limit)
            effective_limit = min(self._requested_limit, remote_limit)
            if effective_limit != self.throttle_limit:
                self.throttle_limit = effective_limit
                self.throttle_axis.high = effective_limit
                self.throttle_axis.draw()
                self.throttle_input(min(self.throttle_preview, effective_limit))
                self.takeoff_button.configure(text=f'TAKEOFF ({self.takeoff_target()})')
        if connected and self._gyro_warning:
            self.status.configure(text=self._gyro_warning, fg=ORANGE)
        elif connected and self.status['text'] in ('UART connected · read-only telemetry', self._gyro_warning):
            self.status.configure(text='Jetson connected · MSP RX bench control', fg=CYAN)
            self.cards['RC INPUT'].configure(text='MSP RX')
        elif connected and self.status['text'].startswith(('GYRO DRIFT', 'GYRO/YAW DRIFT')):
            self.status.configure(text='Jetson connected · MSP RX bench control', fg=CYAN)
        error = self.msp.last.get('error')
        if error and self.msp.last.get('arm_sequence') == self.arm_sequence:
            self.cancel_takeoff()
            self.cancel_land()
            if 'Yielded to FC failsafe' in error and self.was_armed:
                self._tx_blocked_for_failsafe = True
            elif not self.was_armed:
                self._tx_blocked_for_failsafe = False
            self.arm_requested = False
            if self.throttle_preview != 1000:
                self._suppress_tx = True
                try:
                    self.throttle_axis.reset(notify=False)
                    self.throttle_input(1000)
                finally:
                    self._suppress_tx = False
            self.arm_result.configure(text=error)
        elif not self.was_armed:
            self._tx_blocked_for_failsafe = False
            if self._takeoff_target is not None:
                self.cancel_takeoff('TAKEOFF cancelled · FC not armed')
            if self._land_started_at is not None:
                self.cancel_land('LAND cancelled · FC not armed')
        if self._land_started_at is not None:
            if not connected or not self.was_armed or not self.arm_requested:
                self.cancel_land('LAND cancelled · FC not armed or link lost')
            else:
                self.arm_result.configure(
                    text=f'LAND ramp → {self.land_floor} ({self.throttle_preview}) → DISARM · Space/drag to cancel')
        elif self._takeoff_target is not None:
            if not connected or not self.was_armed or not self.arm_requested:
                self.cancel_takeoff('TAKEOFF cancelled · FC not armed or link lost')
            else:
                self.arm_result.configure(
                    text=f'TAKEOFF ramp → {self._takeoff_target} ({self.throttle_preview}) · Space/drag to cancel')
        elif self.was_armed and not error:
            self.arm_result.configure(text=('FC ARMED · limited bench controls' if self.arm_requested
                                            else 'DISARM requested'))
        takeoff_state = 'disabled' if self.takeoff_blocker() else 'normal'
        if self.takeoff_button['state'] != takeoff_state:
            self.takeoff_button.configure(state=takeoff_state,
                                          bg=CYAN if takeoff_state == 'normal' else '#2a3342')
        land_state = 'disabled' if self.land_blocker() else 'normal'
        if self.land_button['state'] != land_state:
            self.land_button.configure(state=land_state,
                                       bg=ORANGE if land_state == 'normal' else '#2a3342')
        blocker = self.arm_blocker()
        state = 'disabled' if blocker else 'normal'
        if self.arm_button['state'] != state:
            self.arm_button.configure(state=state,
                                      bg=CYAN if state == 'normal' else '#2a3342')
        if blocker and not self.was_armed and not self.arm_requested and not error:
            self.arm_result.configure(text=blocker)
        elif not blocker and not error:
            self.arm_result.configure(text='Ready to arm · Bench controls')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--serve', action='store_true')
    parser.add_argument('--control', action='store_true', help='Enable props-removed bench control on Jetson when used with --serve')
    parser.add_argument('--throttle-limit', type=int, default=MONITOR_BENCH_THROTTLE_LIMIT,
                        help=f'Max armed throttle (1000-2000, default {MONITOR_BENCH_THROTTLE_LIMIT})')
    parser.add_argument('--takeoff-throttle', type=int, default=DEFAULT_TAKEOFF_THROTTLE,
                        help=f'TAKEOFF ramp target throttle (1000-2000, default {DEFAULT_TAKEOFF_THROTTLE})')
    parser.add_argument('--takeoff-duration', type=float, default=DEFAULT_TAKEOFF_DURATION,
                        help=f'TAKEOFF ramp duration in seconds (0.2-3.0, default {DEFAULT_TAKEOFF_DURATION})')
    parser.add_argument('--land-floor', type=int, default=DEFAULT_LAND_FLOOR,
                        help=f'LAND ramp floor throttle before auto-disarm (1000-1600, default {DEFAULT_LAND_FLOOR})')
    parser.add_argument('--land-duration', type=float, default=DEFAULT_LAND_DURATION,
                        help=f'LAND ramp duration in seconds (0.5-10.0, default {DEFAULT_LAND_DURATION})')
    parser.add_argument('--port', type=int, default=18766)
    parser.add_argument('--uart', default='/dev/ttyTHS1')
    args = parser.parse_args()
    if not 1000 <= args.throttle_limit <= 2000:
        parser.error('--throttle-limit must be between 1000 and 2000')
    if not 1000 <= args.takeoff_throttle <= 2000:
        parser.error('--takeoff-throttle must be between 1000 and 2000')
    if not 0.2 <= args.takeoff_duration <= 3.0:
        parser.error('--takeoff-duration must be between 0.2 and 3.0')
    if not 1000 <= args.land_floor <= 1600:
        parser.error('--land-floor must be between 1000 and 1600')
    if not 0.5 <= args.land_duration <= 10.0:
        parser.error('--land-duration must be between 0.5 and 10.0')
    if args.serve:
        serve(args.port, args.uart, args.control, throttle_limit=args.throttle_limit)
    else:
        msp = SnapshotMSP(args.port)
        try:
            # Allow the initial snapshot to arrive without blocking Tk.
            view = MonitorDesk(msp, throttle_limit=args.throttle_limit,
                               takeoff_throttle=args.takeoff_throttle,
                               takeoff_duration=args.takeoff_duration,
                               land_floor=args.land_floor,
                               land_duration=args.land_duration)
            try:
                view.mainloop()
            finally:
                view.disarm()
                view.worker.shutdown(wait=True)
        finally:
            msp.socket.close()


if __name__ == '__main__':
    main()