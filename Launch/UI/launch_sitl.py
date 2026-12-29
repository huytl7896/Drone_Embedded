#!/usr/bin/env python3
"""Start SITL with the Flight Desk's isolated position-control profile."""
import fcntl
import os
from pathlib import Path
import shutil
import socket
import subprocess
import time

HERE = Path(__file__).resolve().parent
FLOW = os.environ.get('AEROLOOP_FLOW') == '1'
ALTITUDE = os.environ.get('AEROLOOP_ALTITUDE') == '1'
STATE = HERE / ('.state-flow' if FLOW else '.state-altitude' if ALTITUDE else '.state')
BINARY = (STATE / 'build/betaflight_SITL.elf' if FLOW else
          Path.home() / 'betaflight/obj/main/betaflight_SITL.elf')


def prepare():
    STATE.mkdir(exist_ok=True)
    marker = STATE / ('flow-profile-v2' if FLOW else 'altitude-profile-v1' if ALTITUDE else 'position-profile-v4')
    if marker.exists():
        return
    with socket.socket() as probe:
        probe.settimeout(.3)
        if probe.connect_ex(('127.0.0.1', 5761)) == 0:
            raise RuntimeError('SITL is already running. Stop it before preparing the position profile.')
    seed = Path.home() / 'betaflight/eeprom.bin'
    if not (STATE/'eeprom.bin').exists() and seed.exists():
        shutil.copy2(seed, STATE/'eeprom.bin')
    process = subprocess.Popen([str(BINARY)], cwd=STATE)
    client = None
    try:
        deadline = time.monotonic()+8
        while time.monotonic() < deadline:
            try:
                client = socket.create_connection(('127.0.0.1',5761),.3)
                break
            except OSError:
                time.sleep(.2)
        if client is None:
            raise RuntimeError('Could not connect to SITL for profile setup')
        client.settimeout(.2)
        def command(text):
            client.sendall(text.encode())
            time.sleep(.12)
            output=b''
            while True:
                try:
                    chunk = client.recv(65536)
                    if not chunk:break
                    output += chunk
                    if output.endswith(b'# '):break
                except socket.timeout:break
            decoded=output.decode(errors='replace')
            print(decoded,flush=True)
            if '###ERROR' in decoded or 'INVALID' in decoded:
                raise RuntimeError('SITL rejected profile command: '+text)
        command('#')
        commands = [
            'feature -RX_UDP', 'feature -RX_SERIAL', 'feature -RX_PPM',
            'feature -RX_PARALLEL_PWM', 'feature RX_MSP', 'feature GPS',
            # Iris rotor order is FR/CCW, RL/CCW, FL/CW, RR/CW.
            # Betaflight QUADX assumes RR, FR, RL, FL instead.
            'mixer CUSTOM', 'mmix reset',
            'mmix 0 1 -1 -1 1', 'mmix 1 1 1 1 1',
            'mmix 2 1 1 -1 -1', 'mmix 3 1 -1 1 -1',
            'set yaw_motors_reversed = OFF',
            'aux 0 0 0 1800 2100 0 0', 'aux 1 1 1 1800 2100 0 0',
            'aux 2 3 2 1800 2100 0 0', 'aux 3 11 3 1800 2100 0 0',
            'set ap_hover_throttle = 1600', 'set ap_max_velocity = 200',
            'set ap_max_angle = 20', 'set ap_yaw_mode = FIXED',
            'set alt_hold_climb_rate = 10',
            'set gps_provider = VIRTUAL', 'set altitude_source = BARO_ONLY',
            'set mag_hardware = AUTO', 'set align_mag = DEFAULT',
            'set mag_align_roll = 0', 'set mag_align_pitch = 0', 'set mag_align_yaw = 0',
            # Ideal virtual mag needs a nonzero calibration sentinel in this
            # firmware; one count is negligible against its 4096-count field.
            'set mag_calibration = 1,1,1', 'set mag_declination = 0',
        ]
        if FLOW:
            commands += [
                'feature -GPS',
                'feature RANGEFINDER', 'feature OPTICALFLOW',
                'set rangefinder_hardware = MTF02',
                'set opticalflow_hardware = MT',
                'set rangefinder_uart = UART2',
                'set opticalflow_uart = UART2',
                'set opticalflow_rotation = 0', 'set opticalflow_flip_x = OFF',
                'set poshold_position_source = OPTICALFLOW_ONLY',
                'set poshold_opticalflow_max_range = 250',
                'set poshold_opticalflow_quality_min = 30',
                'set altitude_source = RANGEFINDER_PREFER',
                'set rangefinder_max_range_cm = 250',
                'set ap_max_velocity = 100',
                'set alt_hold_climb_rate = 5',
                'set debug_mode = VELOCITY_EST',
            ]
        if ALTITUDE and not FLOW:
            commands += ['feature -GPS', 'set altitude_source = BARO_ONLY',
                         'set alt_hold_climb_rate = 5']
        for line in commands:command(line+'\n')
        command('save\n')
        client.close()
        client = None
        process.wait(timeout=5)
        marker.write_text('Position + altitude hold; hover PWM 1600; max XY speed 2m/s; climb 1m/s.\n')
    finally:
        if client:client.close()
        if process.poll() is None:
            process.terminate()
        process.wait(timeout=5)


def main():
    STATE.mkdir(exist_ok=True)
    lock=(STATE/'launcher.lock').open('w')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    prepare()
    os.chdir(STATE)
    os.execv(str(BINARY),[str(BINARY)])


if __name__ == '__main__':main()
