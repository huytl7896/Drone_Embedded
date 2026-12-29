"""Local Betaflight SITL MSP transport (standard library only)."""
from __future__ import annotations

import socket
import math
import os
import json
from pathlib import Path
import struct
import threading
import time
from landing import LandingAssistant
from dataclasses import dataclass
from queue import Queue

ARMING_FLAGS = (
    'NOGYRO', 'FAILSAFE', 'RXLOSS', 'NOT_DISARMED', 'BOXFAILSAFE', 'RUNAWAY',
    'CRASH', 'THROTTLE', 'ANGLE', 'BOOTGRACE', 'NOPREARM', 'LOAD', 'CALIB',
    'CLI', 'CMS', 'BST', 'MSP', 'PARALYZE', 'GPS', 'RESCUE_SW', 'DSHOT_TELEM',
    'REBOOT_REQD', 'DSHOT_BBANG', 'NO_ACC_CAL', 'MOTOR_PROTO', 'FLIP_SWITCH',
    'ALT_HOLD_SW', 'POS_HOLD_SW', 'AUTOPILOT_SW', 'ARM_SWITCH',
)


def flow_status():
    """Bridge health is distinct from FC mode confirmation, reported separately."""
    try:
        data = json.loads((Path(__file__).parent/'.state-flow/sensor.json').read_text())
        age = time.time()-data['updated']
        live = (0 <= age < .4 and data['frame_age'] < .15 and data['uart_connected'])
        distance = data['range_m']
        range_ready = (live and data.get('range_age', 0) < .1 and
                       .02 <= distance <= 2.5 and not data['drop_range'])
        return dict(flow_mode=True, flow_available=live and not data['drop_flow'], range_ready=range_ready,
                    flow_ready=range_ready and distance >= .10 and data['quality'] >= 80
                               and not data['drop_flow'],
                    flow_quality=data['quality'], sensor_range=distance)
    except (OSError, ValueError, KeyError, TypeError):
        return dict(flow_mode=True, flow_available=False, range_ready=False, flow_ready=False)


def simulator_available():
    """The local Gazebo motor plugin owns UDP port 9002, not the SITL process."""
    from pathlib import Path
    try:
        entries = Path('/proc/net/udp').read_text().splitlines()[1:]
        return any(line.split()[1] in ('0100007F:232A', '00000000:232A')
                   for line in entries if len(line.split()) > 1)
    except OSError:
        return False


def frame(command: int, payload: bytes = b'') -> bytes:
    body = bytes((len(payload), command)) + payload
    checksum = 0
    for value in body:
        checksum ^= value
    return b'$M<' + body + bytes((checksum,))


class MSP:
    def __init__(self, host='127.0.0.1', port=5761):
        self.sock = socket.create_connection((host, port), timeout=.6)
        self.sock.settimeout(.35)

    def exact(self, count):
        result = bytearray()
        while len(result) < count:
            chunk = self.sock.recv(count - len(result))
            if not chunk:
                raise ConnectionError('SITL closed the connection. Close Betaflight Web before connecting here.')
            result.extend(chunk)
        return bytes(result)

    def request(self, command, payload=b''):
        self.sock.sendall(frame(command, payload))
        deadline = time.monotonic() + .6
        header = b''
        while time.monotonic() < deadline:
            header = (header + self.exact(1))[-3:]
            if header not in (b'$M>', b'$M!'):
                continue
            size, received_command = self.exact(2)
            data = self.exact(size)
            checksum = self.exact(1)[0]
            for value in bytes((size, received_command)) + data:
                checksum ^= value
            if checksum:
                raise ConnectionError('Invalid MSP checksum')
            if received_command != command:
                continue
            if header == b'$M!':
                raise ConnectionError(f'SITL rejected MSP command {command}')
            return data
        raise TimeoutError('SITL did not reply')

    def close(self):
        self.sock.close()


@dataclass(frozen=True)
class ModeRange:
    mode: int
    aux: int
    start: int
    end: int

    @property
    def on(self):
        return (self.start + self.end) // 2

    @property
    def off(self):
        return 1000 if self.start > 1000 else 2000


def mode_ranges(data):
    if len(data) % 4:
        raise ValueError('Invalid mode ranges')
    return [ModeRange(m, a, 900 + 25 * lo, 900 + 25 * hi)
            for m, a, lo, hi in struct.iter_unpack('4B', data) if lo < hi]


def channels_for(roll, pitch, yaw, throttle, mapping, ranges, armed=False, angle=False, position_hold=False, altitude_hold=None, horizon=False):
    """Map logical R/P/Y/T to raw RX order; derive AUX values from FC modes."""
    if angle and horizon:
        raise ValueError("Select ANGLE or HORIZON, not both")
    channels = [1500] * 16
    for target, value in zip(mapping[:4], (roll, pitch, yaw, throttle)):
        channels[target] = max(1000, min(2000, round(value)))
    # Keep every configured mode inactive unless requested explicitly.
    by_aux = {}
    for item in ranges:
        by_aux.setdefault(item.aux, []).append(item)
    for aux, items in by_aux.items():
        if aux + 4 >= len(channels):
            continue
        candidates = [v for v in range(1000, 2001, 25)
                      if all(not (r.start <= v < r.end) for r in items)]
        if not candidates:
            raise ValueError(f'AUX{aux + 1} has no inactive value; simplify Modes first.')
        channels[aux + 4] = candidates[0]
    selected = []
    for mode, enabled in ((0, armed), (1, angle), (2, horizon), (3, position_hold if altitude_hold is None else altitude_hold), (11, position_hold)):
        if enabled:
            item = next((r for r in ranges if r.mode == mode), None)
            if item is None:
                raise ValueError(f'Missing flight mode {mode}. Start SITL using the Flight Desk position profile.')
            if item.aux + 4 >= len(channels):
                raise ValueError('Mode AUX channel is outside the 16-channel simulator input.')
            selected.append(item)
            channels[item.aux + 4] = item.on
    # Prevent overlapping switch ranges from silently enabling another mode.
    for item in ranges:
        active = item.start <= channels[item.aux + 4] < item.end if item.aux < 12 else False
        if active and item not in selected:
            raise ValueError(f'AUX{item.aux + 1} activates overlapping modes; use separate AUX channels.')
    return channels


def decode_status(data):
    if len(data) < 21:
        raise ValueError('Incomplete MSP_STATUS_EX')
    offset = 16 + data[15]
    flags = struct.unpack_from('<I', data, offset + 1)[0]
    mode_bits = struct.unpack_from('<I', data, 6)[0]
    return {'armed': bool(mode_bits & 1),
            'blockers': [name for bit, name in enumerate(ARMING_FLAGS) if flags & (1 << bit)],
            'load': struct.unpack_from('<H', data, 11)[0]}


class StickFilter:
    """Smooth pilot setpoint steps; never filter ARM, AUX or disarm commands."""
    def __init__(self, time_constant=.16):
        self.time_constant = time_constant
        self.reset()

    def reset(self):
        self.channels = dict(roll=1500., pitch=1500., yaw=1500., throttle=1500.)

    def apply(self, values, dt):
        alpha = 1 - math.exp(-min(.05, max(0, dt)) / self.time_constant)
        for key, previous in self.channels.items():
            value = previous + alpha * (values[key] - previous)
            if abs(value - values[key]) < .5:
                value = float(values[key])
            self.channels[key] = value
        return dict(values, **self.channels)


class Controller(threading.Thread):
    """Single socket owner. All RC requests reset on each connection."""
    def __init__(self, events: Queue, port=5761):
        super().__init__(daemon=True)
        self.events, self.port = events, port
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.values = dict(roll=1500, pitch=1500, yaw=1500, throttle=1000,
                           armed=False, angle=False, position_hold=False, altitude_hold=None)
        self.last_input = time.monotonic()
        self.actual_armed = False
        self.flight_started = False
        self.stick_filter = StickFilter()
        self.landing = LandingAssistant()
        self.emergency_latched = False
        self.latest_state = {}
        self.flow_mode = os.environ.get('AEROLOOP_FLOW') == '1'

    def update(self, **values):
        with self.lock:
            if values.pop('emergency_stop', False):
                self.emergency_latched = True
                self.landing.cancel()
                values.update(armed=False, throttle=1000)
            if values.pop('reset_emergency', False) and not self.actual_armed:
                self.emergency_latched = False
                values.update(armed=False, throttle=1000)
            if values.pop('cancel_landing', False):
                self.landing.cancel()
                values.update(roll=1500, pitch=1500, yaw=1500, throttle=1500)
            if values.pop('land', False) and self.actual_armed and not self.emergency_latched:
                self.landing.start(time.monotonic())
            if self.emergency_latched:
                values.update(armed=False, throttle=1000)
            self.values.update(values)
            self.last_input = time.monotonic()

    def heartbeat(self):
        with self.lock:
            self.last_input = time.monotonic()

    def stop(self):
        self.update(armed=False, throttle=1000)
        self.stop_event.set()

    def run(self):
        msp = None
        mapping, ranges = None, None
        try:
            msp = MSP(port=self.port)
            api = msp.request(1)
            variant = msp.request(2)
            if variant != b'BTFL':
                raise ValueError('This app expects Betaflight SITL.')
            features = struct.unpack('<I', msp.request(36))[0]
            if not features & (1 << 14) or features & ((1 << 0) | (1 << 1) | (1 << 3) | (1 << 13)):
                raise ValueError('Select MSP receiver; disable RX_UDP / other receivers in Betaflight CLI.')
            if self.flow_mode and (features & (1 << 7) or features & 0x300 != 0x300):
                raise ValueError('No-GPS profile required: restart SITL using run_flow.sh.')
            mapping = list(msp.request(64))
            if len(mapping) < 4 or set(mapping[:4]) != {0, 1, 2, 3}:
                raise ValueError('Unsupported RX channel map')
            ranges = mode_ranges(msp.request(34))
            # Validate inactive values before allowing the user to arm.
            channels_for(1500, 1500, 1500, 1000, mapping, ranges)
            arm_range = next((r for r in ranges if r.mode == 0), None)
            box_ids = list(msp.request(119))
            supports_hold = {3, 11}.issubset(box_ids) and all(any(r.mode == mode for r in ranges) for mode in (3, 11))
            if supports_hold and (not {3, 11}.issubset(box_ids) or msp.request(42)[0] != 23):
                raise ValueError('Position flight requires the Flight Desk SITL profile and Iris mixer.')
            self.events.put(('connected', {'api': f'{api[1]}.{api[2]}',
                'arm_aux': arm_range.aux + 1 if arm_range else None,
                'angle': any(r.mode == 1 for r in ranges),
                'altitude_hold': 3 in box_ids and any(r.mode == 3 for r in ranges),
                'position_hold': supports_hold}))
            next_poll = 0
            previous_loop = time.monotonic() - .02
            while not self.stop_event.is_set():
                started = time.monotonic()
                dt = started - previous_loop
                previous_loop = started
                with self.lock:
                    values = dict(self.values)
                    if started - self.last_input > .7:
                        values.update(armed=False, throttle=1000)
                        self.values.update(armed=False, throttle=1000)
                    if not values['armed']:
                        self.landing.cancel()
                    values = self.landing.apply(values, started)
                    if self.landing.state == 'LANDED':
                        self.flight_started = False
                    if self.emergency_latched:
                        values.update(armed=False, throttle=1000)
                requested_position = values['position_hold']
                requested_hold = requested_position or bool(values.get('altitude_hold'))
                if not self.actual_armed or not values['armed']:
                    self.flight_started = False
                elif requested_hold and values['throttle'] > 1550:
                    self.flight_started = True
                values['altitude_hold'] = requested_hold and self.actual_armed and self.flight_started
                values['position_hold'] = requested_position and values['altitude_hold']
                if requested_hold and not self.flight_started:
                    values['throttle'] = 1000
                if values['altitude_hold']:
                    values = self.stick_filter.apply(values, dt)
                    # Native altitude control uses ap_hover_throttle as stick neutral.
                    value = values['throttle']
                    values['throttle'] = (1000+(value-1000)*1.2 if value <= 1500
                                          else 1600+(value-1500)*.8)
                    values['angle'] = True
                else:
                    self.stick_filter.reset()
                channels = channels_for(mapping=mapping, ranges=ranges, **values)
                if self.flow_mode and values['position_hold']:
                    # Altitude control works during takeoff, below the flow's
                    # 8 cm minimum. Keep XY centered until image flow is usable.
                    health = flow_status()
                    if not health.get('flow_ready'):
                        values.update(roll=1500, pitch=1500, position_hold=False,
                                      altitude_hold=True)
                        channels = channels_for(mapping=mapping, ranges=ranges, **values)
                msp.request(200, struct.pack('<16H', *channels))
                if started >= next_poll:
                    status = msp.request(150)
                    state = decode_status(status)
                    state['altitude_ready'] = bool(struct.unpack_from('<H', status, 4)[0] & 2)
                    self.actual_armed = state['armed']
                    flags = struct.unpack_from('<I', msp.request(150), 6)[0]
                    active = {mode for bit, mode in enumerate(box_ids[:32]) if flags & (1 << bit)}
                    state['altitude_hold_active'] = 3 in active
                    state['hold_active'] = 3 in active and 11 in active
                    state['flight_started'] = self.flight_started
                    gps = msp.request(106)
                    state['gps_fix'] = gps[0] >= 2
                    state['satellites'] = gps[1]
                    state['speed_xy'] = struct.unpack_from('<H', gps, 12)[0] / 100 if state['gps_fix'] else None
                    if self.flow_mode:
                        state.update(flow_status())
                        state['speed_xy'] = None  # No FC velocity telemetry in this firmware.
                        state['range_m_fc'] = struct.unpack('<i', msp.request(58))[0] / 100
                        state['range_ready'] &= 0 < state['range_m_fc'] <= 2.5
                        state['flow_ready'] &= state['range_ready']
                        state['position_ready'] = state['range_ready'] and state['flow_available']
                        state['hold_active'] &= state['flow_ready']
                        debug = msp.request(254)
                        state['debug'] = struct.unpack('<'+'h'*(len(debug)//2), debug)
                    altitude = msp.request(109)
                    state['altitude'] = struct.unpack_from('<i', altitude)[0] / 100
                    state['requested_arm'] = values['armed']
                    attitude = struct.unpack('<3h', msp.request(108))
                    state['attitude'] = (attitude[0] / 10, attitude[1] / 10)
                    state['heading'] = attitude[2] % 360
                    motors = msp.request(104)
                    state['motors'] = struct.unpack('<' + 'H' * (len(motors) // 2), motors)[:4]
                    rc = msp.request(105)
                    state['rc'] = struct.unpack('<' + 'H' * (len(rc) // 2), rc)[:4]
                    with self.lock:
                        state['pilot_throttle'] = self.values['throttle']
                        self.landing.observe(state, started)
                        state['landing_state'] = self.landing.state
                        state['emergency_stop'] = self.emergency_latched
                        state['can_disarm'] = not self.flight_started or self.landing.touchdown
                        self.latest_state = dict(state)
                    self.events.put(('telemetry', state))
                    next_poll = started + .15
                self.stop_event.wait(max(0, .02 - (time.monotonic() - started)))
        except (OSError, ValueError, struct.error) as exc:
            self.events.put(('error', str(exc)))
        finally:
            if msp:
                if mapping is not None and ranges is not None:
                    try:
                        safe = channels_for(1500, 1500, 1500, 1000, mapping, ranges)
                        for _ in range(3):
                            msp.request(200, struct.pack('<16H', *safe))
                            time.sleep(.02)
                    except (OSError, ValueError):
                        pass
                msp.close()
            self.events.put(('disconnected', None))