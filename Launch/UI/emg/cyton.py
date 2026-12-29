"""Direct OpenBCI Cyton USB dongle reader (pyserial only, no OpenBCI GUI needed)."""
from __future__ import annotations

from collections import deque
from pathlib import Path
from queue import Queue
import threading
import time

import numpy as np
from scipy import signal

FS = 250
PACKET_SIZE = 33
START_BYTE = 0xA0
SCALE_UV = 4.5 / (24.0 * (2**23 - 1)) * 1e6  # ADS1299 gain 24x -> uV/count


def default_cyton_port() -> str:
    ports = sorted(str(p) for p in Path('/dev').glob('ttyUSB*'))
    return ports[0] if ports else '/dev/ttyUSB0'


def parse_sample_packet(packet: bytes) -> tuple[int, list[float]]:
    if len(packet) != PACKET_SIZE or packet[0] != START_BYTE or not 0xC0 <= packet[32] <= 0xCF:
        raise ValueError('Invalid Cyton packet framing')
    sample_index = packet[1]
    channels: list[float] = []
    for ch in range(8):
        offset = 2 + ch * 3
        value = (packet[offset] << 16) | (packet[offset + 1] << 8) | packet[offset + 2]
        if value & 0x800000:
            value -= 0x1000000
        channels.append(value * SCALE_UV)
    return sample_index, channels


class CytonPacketDecoder:
    """Resynchronizing streaming parser for 33-byte OpenBCI Cyton binary packets."""

    def __init__(self):
        self._buf = bytearray()
        self.dropped_bytes = 0

    def reset(self):
        self._buf.clear()

    def feed(self, data: bytes) -> list[tuple[int, list[float]]]:
        if not data:
            return []
        self._buf.extend(data)
        out: list[tuple[int, list[float]]] = []
        buf = self._buf
        while len(buf) >= PACKET_SIZE:
            if buf[0] != START_BYTE:
                nxt = buf.find(START_BYTE, 1)
                if nxt < 0:
                    self.dropped_bytes += len(buf)
                    buf.clear()
                    break
                self.dropped_bytes += nxt
                del buf[:nxt]
                continue
            if not 0xC0 <= buf[32] <= 0xCF:
                self.dropped_bytes += 1
                del buf[0]
                continue
            out.append(parse_sample_packet(bytes(buf[:PACKET_SIZE])))
            del buf[:PACKET_SIZE]
        return out


class EmgEnvelopeProcessor:
    """Causal bandpass + 50/100 Hz rejection + rolling RMS -> normalized 0..1 envelope."""

    def __init__(self, n_channels: int = 4, rms_samples: int = 50):
        self.n_channels = n_channels
        self.rms_samples = rms_samples
        self._sos = [
            signal.butter(4, [20, 110], btype='bandpass', fs=FS, output='sos'),
            signal.butter(4, [45, 55], btype='bandstop', fs=FS, output='sos'),
            signal.butter(4, [95, 105], btype='bandstop', fs=FS, output='sos'),
        ]
        self.reset()

    def reset(self):
        self._states = None
        self._ring = deque(maxlen=self.rms_samples)
        self._seen = 0
        self._ema = None

    def feed(self, samples: np.ndarray) -> tuple[float, ...] | None:
        x = np.asarray(samples, dtype=float)
        if x.ndim == 1:
            x = x[None, :]
        if x.shape[1] < self.n_channels:
            raise ValueError(f'Expected at least {self.n_channels} channels')
        x = x[:, :self.n_channels]
        if not len(x) or not np.isfinite(x).all():
            return None
        if self._states is None:
            self._states = [
                signal.sosfilt_zi(self._sos[0])[:, :, None] * x[0],
                *[np.zeros((len(s), 2, self.n_channels)) for s in self._sos[1:]],
            ]
        y = x
        for i, sos in enumerate(self._sos):
            y, self._states[i] = signal.sosfilt(sos, y, axis=0, zi=self._states[i])
        for row in y:
            self._ring.append(row)
            self._seen += 1
        if len(self._ring) < self.rms_samples or self._seen < FS // 2:
            return None
        arr = np.asarray(self._ring, dtype=float)
        rms = np.sqrt(np.mean(arr * arr, axis=0))
        # Fixed log-scaled mapping prevents adaptive ceiling drift between poses.
        if self._ema is None:
            self._ema = rms
        else:
            self._ema = 0.75 * self._ema + 0.25 * rms
        norm = np.clip(np.log1p(self._ema) / np.log1p(500.0), 0.0, 1.0)
        return tuple(float(v) for v in norm)


class CytonSerialReader:
    """Background serial reader for OpenBCI Cyton via USB dongle (115200 baud)."""

    def __init__(self, port: str, baud: int = 115200, n_channels: int = 4):
        import serial  # imported here so unit tests without hardware still import cleanly

        self.port = port
        self.baud = baud
        self.n_channels = n_channels
        self.samples: Queue[np.ndarray] = Queue(maxsize=256)
        self.decoder = CytonPacketDecoder()
        self.error = ''
        self.packet_count = 0
        self.last_sample_at = 0.0
        self._stop = threading.Event()
        self._serial = serial.Serial(port, baud, timeout=0.1)
        try:
            self._handshake()
        except BaseException:
            self._safe_close_serial()
            raise
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _handshake(self):
        ser = self._serial
        ser.write(b's')
        time.sleep(0.15)
        ser.reset_input_buffer()
        ser.write(b'v')
        deadline = time.monotonic() + 1.5
        reply = bytearray()
        while time.monotonic() < deadline:
            chunk = ser.read(256)
            if chunk:
                reply.extend(chunk)
                if b'$$$' in reply:
                    break
        text = reply.decode('ascii', errors='replace').strip()
        if 'Failure:' in text:
            raise ConnectionError(
                'Cyton dongle is connected, but Cyton board did not respond. '
                'Power ON the Cyton board (switch to PC) and retry.'
            )
        ser.reset_input_buffer()
        ser.write(b'b')

    def _run(self):
        ser = self._serial
        try:
            while not self._stop.is_set():
                chunk = ser.read(512)
                if not chunk:
                    continue
                packets = self.decoder.feed(chunk)
                if not packets:
                    continue
                now = time.monotonic()
                self.last_sample_at = now
                self.packet_count += len(packets)
                block = np.asarray([ch[:self.n_channels] for _, ch in packets], dtype=float)
                if self.samples.full():
                    try:
                        self.samples.get_nowait()
                    except Exception:
                        pass
                self.samples.put_nowait(block)
        except Exception as exc:
            self.error = str(exc)

    def _safe_close_serial(self):
        try:
            self._serial.write(b's')
            time.sleep(0.05)
        except Exception:
            pass
        try:
            self._serial.close()
        except Exception:
            pass

    def close(self):
        self._stop.set()
        if hasattr(self, '_thread') and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._safe_close_serial()
