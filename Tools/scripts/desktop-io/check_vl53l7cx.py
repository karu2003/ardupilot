#!/usr/bin/env python3
"""Validate real DISTANCE_SENSOR packets from the desktop-io VL53L7CX example."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile
import time
from pymavlink import mavutil


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=14677)
    parser.add_argument('--bus', default='/dev/dln2/i2c-*')
    args = parser.parse_args()
    binary = Path(__file__).resolve().parents[3] / 'build/desktop-io/examples/VL53L7CX'
    endpoint = f'127.0.0.1:{args.port}'
    rx = mavutil.mavlink_connection('udpin:' + endpoint)
    samples = {}
    with tempfile.TemporaryDirectory() as work:
        proc = subprocess.Popen([str(binary), '--serial0', 'udp:' + endpoint,
                                 '--bus-path', 'i2c0=' + args.bus], cwd=work,
                                env=dict(os.environ, VL53L7CX_MAVLINK='1'))
        try:
            deadline = time.monotonic() + 14
            while time.monotonic() < deadline:
                if proc.poll() is not None:
                    raise SystemExit(f'FAIL: example exited with {proc.returncode}')
                msg = rx.recv_match(type='DISTANCE_SENSOR', blocking=True, timeout=0.5)
                if msg is None:
                    continue
                if not (msg.type == mavutil.mavlink.MAV_DISTANCE_SENSOR_LASER and
                        msg.orientation in (0, 1, 7) and msg.id == 10 + msg.orientation and
                        msg.min_distance == 2 and msg.max_distance == 350):
                    raise SystemExit(f'FAIL: unexpected packet: {msg}')
                if msg.current_distance == msg.max_distance:
                    continue  # ArduPilot also sends the range limit for an expired sector
                if not msg.min_distance <= msg.current_distance < msg.max_distance:
                    raise SystemExit(f'FAIL: out-of-range distance: {msg}')
                if msg.id not in samples:
                    print(msg, flush=True)
                samples.setdefault(msg.id, {})[msg.time_boot_ms] = msg.current_distance
                if len(samples.get(10, {})) >= 15:
                    break
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
            rx.close()
    for sensor_id, readings in sorted(samples.items()):
        print(f'ID {sensor_id}: {len(readings)} samples, {min(readings.values())}..{max(readings.values())} cm')
    front = samples.get(10, {})
    if len(front) < 10 or max(front) - min(front) < 800:
        raise SystemExit('FAIL: insufficient front returns; check I2C and place a target ahead')
    print('PASS: MAVLink DISTANCE_SENSOR (132), front sector, distinct timestamps and valid ranges')


if __name__ == '__main__':
    main()
