import socket
import struct
import unittest
from unittest.mock import patch
from queue import Queue

from transport import MSP, Controller, channels_for, decode_status, frame, mode_ranges, simulator_available, StickFilter


class FragmentedSocket:
    def __init__(self, response):
        self.response = bytearray(response)
        self.sent = bytearray()
        self.closed = False

    def recv(self, count):
        if not self.response:
            return b''
        # Deliver one byte at a time, like a fragmented TCP stream.
        result = bytes(self.response[:1])
        del self.response[:1]
        return result

    def sendall(self, data):
        self.sent.extend(data)

    def settimeout(self, timeout):
        pass

    def close(self):
        self.closed = True


def response(command, payload=b''):
    return frame(command, payload).replace(b'$M<', b'$M>', 1)


class TransportTests(unittest.TestCase):
    def setUp(self):
        self.mapping = [0, 1, 3, 2]  # AETR -> internal R/P/Y/T
        self.ranges = mode_ranges(bytes([0, 0, 32, 48, 1, 1, 32, 48]))

    def test_gazebo_status_requires_motor_plugin_port(self):
        with patch('pathlib.Path.read_text', return_value='header\n 1: 00000000:232B 00000000:0000\n'):
            self.assertFalse(simulator_available())
        with patch('pathlib.Path.read_text', return_value='header\n 1: 0100007F:232A 00000000:0000\n'):
            self.assertTrue(simulator_available())

    def test_aetr_mapping_arm_and_angle(self):
        raw = channels_for(1550, 1450, 1600, 1250, self.mapping,
                           self.ranges, armed=True, angle=True)
        self.assertEqual(raw[:6], [1550, 1450, 1250, 1600, 1900, 1900])
        safe = channels_for(1500, 1500, 1500, 1000, self.mapping, self.ranges)
        self.assertEqual(safe[:6], [1500, 1500, 1000, 1500, 1000, 1000])

    def test_setpoint_filter_softens_steps_but_keeps_held_command(self):
        smooth = StickFilter()
        target = dict(roll=2000, pitch=1500, yaw=1500, throttle=1500, armed=True)
        first = smooth.apply(target, .02)
        self.assertTrue(1500 < first['roll'] < 2000)
        previous = first['roll']
        for _ in range(100):
            result = smooth.apply(target, .02)
            self.assertGreaterEqual(result['roll'], previous)
            previous = result['roll']
        self.assertEqual(result['roll'], 2000)
        neutral = smooth.apply(dict(target, roll=1500, armed=False), .02)
        self.assertTrue(1500 < neutral['roll'] < 2000)
        self.assertFalse(neutral['armed'])
        smooth.reset()
        self.assertEqual(smooth.apply(dict(target, roll=1500), .02)['roll'], 1500)

    def test_position_flight_selects_both_holding_modes(self):
        ranges = mode_ranges(bytes([0, 0, 36, 48, 1, 1, 36, 48,
                                    3, 2, 36, 48, 11, 3, 36, 48]))
        active = channels_for(1500, 1500, 1500, 1600, self.mapping, ranges,
                              armed=True, angle=True, position_hold=True)
        self.assertEqual(active[4:8], [1950] * 4)
        safe = channels_for(1500, 1500, 1500, 1000, self.mapping, ranges)
        self.assertEqual(safe[4:8], [1000] * 4)

    def test_nondefault_map_and_low_arm_range(self):
        ranges = mode_ranges(bytes([0, 2, 0, 8]))
        safe = channels_for(1500, 1500, 1500, 1000, [1, 2, 0, 3], ranges)
        self.assertGreaterEqual(safe[6], 1100)
        active = channels_for(1500, 1500, 1500, 1000, [1, 2, 0, 3], ranges, armed=True)
        self.assertEqual(active[6], 1000)

    def test_missing_arm_and_overlapping_modes_rejected(self):
        with self.assertRaisesRegex(ValueError, 'Missing flight mode 0'):
            channels_for(1500, 1500, 1500, 1000, self.mapping, [], armed=True)
        overlap = mode_ranges(bytes([0, 0, 32, 48, 1, 0, 32, 48]))
        with self.assertRaisesRegex(ValueError, 'overlapping'):
            channels_for(1500, 1500, 1500, 1000, self.mapping, overlap, armed=True)

    def test_status_with_extra_mode_bytes(self):
        data = bytearray(25)
        struct.pack_into('<I', data, 6, 1)
        data[15] = 2
        data[18] = 30
        struct.pack_into('<I', data, 19, (1 << 2) | (1 << 7))
        status = decode_status(data)
        self.assertTrue(status['armed'])
        self.assertEqual(status['blockers'], ['RXLOSS', 'THROTTLE'])

    def test_fragmented_response_and_checksum(self):
        sock = FragmentedSocket(response(1, b'\x00\x01\x31'))
        with patch('transport.socket.create_connection', return_value=sock):
            client = MSP()
            self.assertEqual(client.request(1), b'\x00\x01\x31')
            self.assertEqual(sock.sent, frame(1))
        damaged = bytearray(response(1, b'abc'))
        damaged[-1] ^= 1
        with patch('transport.socket.create_connection', return_value=FragmentedSocket(damaged)):
            with self.assertRaisesRegex(ConnectionError, 'checksum'):
                MSP().request(1)

    def test_busy_uart_and_rejection_are_reported(self):
        with patch('transport.socket.create_connection', return_value=FragmentedSocket(b'')):
            with self.assertRaisesRegex(ConnectionError, 'Close Betaflight Web'):
                MSP().request(1)
        rejected = response(1).replace(b'$M>', b'$M!')
        with patch('transport.socket.create_connection', return_value=FragmentedSocket(rejected)):
            with self.assertRaisesRegex(ConnectionError, 'rejected'):
                MSP().request(1)

    def test_stop_sends_disarm_even_after_arm_request(self):
        calls = []
        events = Queue()
        worker = Controller(events)
        status = bytearray(25)
        status[16] = 30

        class FakeMSP:
            def __init__(self, **kwargs):
                pass

            def request(self, command, payload=b''):
                calls.append((command, payload))
                responses = {1: b'\x00\x01\x31', 2: b'BTFL',
                    36: struct.pack('<I', 1 << 14), 64: bytes([0, 1, 3, 2]),
                    34: bytes([0, 0, 32, 48]), 150: bytes(status),
                    119: bytes([0, 1, 3, 11]), 106: bytes([2, 12])+bytes(14), 109: bytes(6),
                    108: bytes(6), 104: struct.pack('<8H', *([1000]*8)),
                    105: struct.pack('<16H', *([1500]*16)), 200: b''}
                if command == 105:
                    worker.stop_event.set()
                return responses[command]

            def close(self):
                calls.append(('close', b''))

        worker.update(armed=True)
        with patch('transport.MSP', FakeMSP):
            worker.run()
        rc_frames = [struct.unpack('<16H', p) for c, p in calls if c == 200]
        self.assertEqual(rc_frames[0][4], 1900)
        self.assertEqual(len(rc_frames), 4)
        self.assertTrue(all(ch[2] == 1000 and ch[4] == 1000 for ch in rc_frames[-3:]))
        self.assertEqual(calls[-1][0], 'close')

    def test_position_flight_waits_for_takeoff_then_centers_on_hover(self):
        events = Queue()
        worker = Controller(events)
        frames = []
        status = bytearray(25)
        struct.pack_into('<I', status, 6, 1)
        status[16] = 30

        class FakeMSP:
            def __init__(self, **kwargs):
                pass

            def request(self, command, payload=b''):
                if command == 200:
                    frames.append(struct.unpack('<16H', payload))
                    if len(frames) == 2:
                        worker.update(throttle=1800)
                    elif len(frames) == 3:
                        worker.update(throttle=1500)
                    elif len(frames) == 4:
                        worker.stop_event.set()
                    return b''
                return {
                    1: b'\x00\x01\x31', 2: b'BTFL', 36: struct.pack('<I', 1 << 14),
                    64: bytes([0, 1, 3, 2]),
                    34: bytes([0, 0, 36, 48, 1, 1, 36, 48, 3, 2, 36, 48, 11, 3, 36, 48]),
                    119: bytes([0, 1, 3, 11]), 42: bytes([23, 0]),
                    150: bytes(status), 106: bytes([2, 12])+bytes(14), 109: bytes(6),
                    108: bytes(6), 104: struct.pack('<8H', *([1055]*8)),
                    105: struct.pack('<16H', *([1500]*16)),
                }[command]

            def close(self):
                pass

        worker.update(armed=True, throttle=1500, angle=True, position_hold=True)
        with patch('transport.MSP', FakeMSP):
            worker.run()
        self.assertEqual([f[2] for f in frames[:2]], [1000, 1000])
        self.assertGreater(frames[2][2], 1600)
        self.assertLess(frames[2][2], 1840)
        self.assertGreaterEqual(frames[3][2], 1600)
        self.assertLess(frames[3][2], frames[2][2])
        self.assertEqual(frames[1][6:8], (1000, 1000))
        self.assertEqual(frames[2][6:8], (1950, 1950))
        self.assertTrue(all(f[2] == 1000 and f[4] == 1000 for f in frames[-3:]))


if __name__ == '__main__':
    unittest.main()
