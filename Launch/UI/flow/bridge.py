#!/usr/bin/env python3
"""Image-derived MTF MSP bridge. Flight input contains no world pose/velocity."""
import argparse
import csv
from collections import deque
import json
import math
from pathlib import Path
import select
import socket
import struct
import time

import cv2
import numpy as np


def crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (0xD5 if crc & 128 else 0)) & 255
    return crc


def msp2(command, payload):
    body = struct.pack('<BHH', 0, command, len(payload)) + payload
    return b'$X<' + body + bytes([crc8(body)])


class ImageFlow:
    """Track ground features, reject poor tracks, fit affine motion about center."""
    def __init__(self):
        self.previous = None
        self.timestamp = None
        self.remainder = np.zeros(2)

    def process(self, image, timestamp, hfov):
        previous, old_time = self.previous, self.timestamp
        self.previous, self.timestamp = image.copy(), timestamp
        if previous is None or image.shape != previous.shape or not .005 < timestamp-old_time < .1:
            self.remainder[:] = 0
            return 0, 0, 0
        points = cv2.goodFeaturesToTrack(previous, 160, .02, 5, blockSize=5)
        if points is None or len(points) < 12:
            return 0, 0, 0
        target, valid, _ = cv2.calcOpticalFlowPyrLK(previous, image, points, None,
            winSize=(21, 21), maxLevel=3)
        if target is None:
            return 0, 0, 0
        back, back_valid, _ = cv2.calcOpticalFlowPyrLK(image, previous, target, None,
            winSize=(21, 21), maxLevel=3)
        good = valid.ravel().astype(bool) & back_valid.ravel().astype(bool)
        good &= np.linalg.norm(back-points, axis=2).ravel() < 1.
        if good.sum() < 12:
            return 0, 0, 0
        a, b = points[good].reshape(-1, 2), target[good].reshape(-1, 2)
        matrix, mask = cv2.estimateAffinePartial2D(a, b, method=cv2.RANSAC,
                                                 ransacReprojThreshold=1.)
        if matrix is None or mask.sum() < 12:
            return 0, 0, 0
        center = (np.array(image.shape[::-1], dtype=float)-1)/2
        du, dv = matrix[:, :2] @ center + matrix[:, 2] - center
        focal = image.shape[1]/(2*math.tan(hfov/2))
        # Camera +X down, +Y craft left, +Z craft forward. In this firmware
        # the MT X axis projects toward craft LEFT (see velEast/velNorth in
        # position_estimator.c); its roll compensation has the same sign.
        # The MT driver divides integrated counts by 200.
        integrated = np.array([du, dv])/focal*200 + self.remainder
        counts = np.rint(integrated).astype(int)
        self.remainder = integrated-counts
        quality = round(255*min(1., mask.sum()/60)*mask.mean())
        return quality, int(counts[0]), int(counts[1])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=9070)
    parser.add_argument('--uart', type=int, default=5762)
    parser.add_argument('--latency-ms', type=float, default=55,
        help='Transport delay; plus half of 20 ms frame integration = 65 ms centroid')
    parser.add_argument('--drop-flow', action='store_true')
    parser.add_argument('--drop-range', action='store_true')
    parser.add_argument('--debug-image', action='store_true')
    parser.add_argument('--csv', type=Path)
    args = parser.parse_args()
    log_file = args.csv.open('w') if args.csv else None
    log = csv.writer(log_file) if log_file else None
    if log: log.writerow(['sim_time', 'quality', 'motion_x', 'motion_y', 'range_m'])
    cv2.setNumThreads(1)
    status_path = Path(__file__).resolve().parents[1]/'.state-flow/sensor.json'
    status_path.parent.mkdir(exist_ok=True)
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.bind(('127.0.0.1', args.port)); udp.setblocking(False)
    tcp = None
    pending = deque()
    tracker = ImageFlow()
    last_time = -1.
    last_range = -1.
    range_time = -1.
    last_status = 0.
    last_frame = 0.
    quality = 0
    last_image = 0.
    faults = {}
    while True:
        readable, _, _ = select.select([udp]+([tcp] if tcp else []), [], [], .005)
        now = time.monotonic()
        if tcp in readable:
            try:
                if not tcp.recv(4096):
                    tcp.close(); tcp = None; pending.clear()
            except OSError:
                tcp.close(); tcp = None; pending.clear()
        if udp in readable:
            packet = udp.recv(65536)
            if packet[:4] == b'TOF1' and len(packet) == 16:
                stamp, last_range = struct.unpack('<df', packet[4:])
                range_time = stamp
            elif packet[:4] == b'FLO1' and len(packet) >= 20:
                stamp, w, h, fov = struct.unpack('<dHHf', packet[4:20])
                if w*h != len(packet)-20 or not 0 < fov < math.pi:
                    continue
                if stamp < last_time:
                    tracker = ImageFlow(); pending.clear()
                    last_time = -1.
                # Gazebo can render a sensor more than once between updates.
                # Duplicate/near-duplicate timestamps are not new measurements:
                # emitting them as quality=0 would repeatedly drop POS HOLD.
                if last_time >= 0 and stamp-last_time < .01:
                    continue
                last_time = stamp
                image = np.frombuffer(packet[20:], np.uint8).reshape(h,w)
                if faults.get('blank_image'):
                    image = np.zeros_like(image)
                noise = min(80., max(0., float(faults.get('image_noise_std', 0))))
                if noise:
                    image = np.clip(image.astype(float)+np.random.normal(0,noise,image.shape),0,255).astype(np.uint8)
                if args.debug_image and now-last_image > 1:
                    cv2.imwrite(str(status_path.with_name('frame.png')), image)
                    last_image = now
                quality, x, y = tracker.process(image, stamp, fov)
                fresh_range = last_range if abs(stamp-range_time) < .1 else -1.
                if not .08 <= fresh_range <= 2.5:
                    quality = 0
                if log:
                    log.writerow([stamp, quality, x, y, fresh_range]); log_file.flush()
                messages = b''
                if not (args.drop_range or faults.get('drop_range')):
                    messages += msp2(0x1F01, struct.pack('<Bi', 255 if fresh_range > 0 else 0,
                                    round(fresh_range*1000) if fresh_range > 0 else -1))
                if not (args.drop_flow or faults.get('drop_flow')):
                    messages += msp2(0x1F02, struct.pack('<Bii', quality, x, y))
                pending.append((now+args.latency_ms/1000, messages))
                last_frame = now
        if tcp is None:
            try:
                tcp = socket.create_connection(('127.0.0.1', args.uart), .03)
                tcp.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                tcp.settimeout(.05)
                pending.clear()
            except OSError:
                tcp = None
        # Drop overdue measurements before sending, rather than replaying a
        # queued burst after a scheduling stall.
        while pending and now-pending[0][0] > .1:
            pending.popleft()
        while pending and pending[0][0] <= now:
            _, message = pending.popleft()
            if tcp:
                try:
                    tcp.sendall(message)
                except OSError:
                    tcp.close(); tcp = None; pending.clear(); break
        if now-last_status > .1:
            try:
                faults = json.loads(status_path.with_name('faults.json').read_text())
                if not isinstance(faults, dict): faults = {}
            except (OSError, ValueError):
                faults = {}
            status = dict(updated=time.time(), frame_age=now-last_frame, quality=quality,
                          range_m=last_range, uart_connected=tcp is not None,
                          range_age=abs(last_time-range_time),
                          drop_flow=args.drop_flow or bool(faults.get('drop_flow')),
                          drop_range=args.drop_range or bool(faults.get('drop_range')))
            temp = status_path.with_suffix('.tmp')
            temp.write_text(json.dumps(status)); temp.replace(status_path)
            last_status = now


if __name__ == '__main__':
    main()
