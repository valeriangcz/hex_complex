#!/usr/bin/env python3
"""Capture WIT native 0x59 quaternions, without converting from Euler angles.

Requires numpy and pyserial. By default this only reads. --enable temporarily
adds quaternion output and selects 10 Hz, restoring the original registers on
normal exit or Ctrl-C. No flash-save, calibration or baud commands are sent.
Quaternion order and rotation direction must be verified on the actual device.
"""
import argparse
import collections
import json
import math
from pathlib import Path
import struct
import time

import numpy as np
import serial


class Wire:
    def __init__(self, port):
        self.port = port
        self.buffer = bytearray()
        self.bad_checksums = 0

    def command(self, register, value):
        self.port.write(b'\xff\xaa' + bytes([register]) + struct.pack('<H', value))
        self.port.flush()
        time.sleep(0.08)

    def unlock(self):
        self.command(0x69, 0xB588)

    def frames(self):
        self.buffer.extend(self.port.read(max(1, self.port.in_waiting)))
        while len(self.buffer) >= 11:
            if self.buffer[0] != 0x55:
                del self.buffer[0]
                continue
            frame = bytes(self.buffer[:11])
            if sum(frame[:10]) & 255 != frame[10]:
                self.bad_checksums += 1
                del self.buffer[0]
                continue
            del self.buffer[:11]
            yield frame

    def read_registers(self, start):
        # Discard stale responses before issuing a new, untagged read request.
        self.buffer.clear()
        self.port.reset_input_buffer()
        self.unlock()
        self.command(0x27, start)
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            for frame in self.frames():
                if frame[1] == 0x5F:
                    return struct.unpack('<4H', frame[2:10])
        raise RuntimeError('No register response; configuration was not verified')


def quaternion_matrix(q):
    """Hamilton scalar-first q; candidate rotation from sensor to world."""
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])


def euler_matrix(degrees):
    r, p, y = np.deg2rad(degrees)
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([
        [cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
        [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
        [-sp, cp*sr, cp*cr],
    ])


def angle_deg(a, b):
    return math.degrees(math.acos(np.clip((np.trace(a.T @ b)-1)/2, -1, 1)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/ttyUSB0')
    parser.add_argument('--baud', type=int, default=115200)
    parser.add_argument('--seconds', type=float, default=60)
    parser.add_argument('--enable', action='store_true')
    parser.add_argument('--output', default='/home/val/BIH_ws/hex_complex/docs/wit_native_so3.jsonl')
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error('--seconds must be positive')
    counts = collections.Counter()
    samples = []
    original = None
    previous_q = previous_R = previous_t = None
    latest = {}
    Path(args.output).parent.mkdir(parents=True, exist_ok=True)
    with serial.Serial(args.port, args.baud, timeout=0.05, exclusive=True) as port, open(args.output, 'w') as log:
        wire = Wire(port)
        try:
            original = wire.read_registers(2)
            print(json.dumps({'original_registers_0x02_to_0x05': original}), flush=True)
            if args.enable:
                wire.unlock()
                wire.command(3, 6)  # 10 Hz: five 11-byte packets fit at 9600 8N1.
                wire.command(2, original[0] | 0x0200)
                actual = wire.read_registers(2)
                if actual[:3] != (original[0] | 0x0200, 6, original[2]):
                    raise RuntimeError('Temporary configuration readback mismatch: ' + repr(actual))
            start = time.monotonic()
            last_print = start - 1
            while time.monotonic() - start < args.seconds:
                for frame in wire.frames():
                    now = time.monotonic()
                    counts[hex(frame[1])] += 1
                    values = np.array(struct.unpack('<4h', frame[2:10]), dtype=float)
                    if frame[1] == 0x51:
                        latest['accel_m_s2'] = (values[:3] / 32768 * 16 * 9.8).tolist()
                        latest['accel_t'] = now - start
                    elif frame[1] == 0x52:
                        latest['gyro_rad_s'] = (values[:3] / 32768 * 2000 * math.pi / 180).tolist()
                        latest['gyro_t'] = now - start
                    elif frame[1] == 0x53:
                        latest['euler_deg'] = (values[:3] / 32768 * 180).tolist()
                        latest['euler_t'] = now - start
                    elif frame[1] == 0x59:
                        q_raw = values / 32768
                        norm = float(np.linalg.norm(q_raw))
                        if not 0.9 < norm < 1.1:
                            raise RuntimeError('Invalid native quaternion norm: ' + str(norm))
                        q = q_raw / norm
                        if previous_q is not None and q @ previous_q < 0:
                            q = -q  # Same rotation; maintain sign continuity.
                        R = quaternion_matrix(q)
                        row = dict(latest, t=now-start, raw_hex=frame.hex(' '),
                                   q_raw_wxyz=q_raw.tolist(), q_wxyz=q.tolist(), q_norm=norm,
                                   R_WI=R.tolist(), gravity_dir_I=(R.T @ [0., 0., -1.]).tolist(),
                                   determinant=float(np.linalg.det(R)),
                                   orthogonality_error=float(np.linalg.norm(R.T @ R-np.eye(3))))
                        if 'euler_deg' in latest:
                            row['q_euler_error_deg'] = angle_deg(R, euler_matrix(latest['euler_deg']))
                        if previous_R is not None:
                            row['step_deg'] = angle_deg(previous_R, R)
                            row['dt'] = now - previous_t
                        log.write(json.dumps(row) + '\n')
                        log.flush()
                        samples.append(row)
                        previous_q, previous_R, previous_t = q, R, now
                        if now - last_print >= 5:
                            print(json.dumps({k: row[k] for k in ('t', 'q_norm', 'gravity_dir_I', 'euler_deg', 'q_euler_error_deg') if k in row}), flush=True)
                            last_print = now
        except KeyboardInterrupt:
            print('Interrupted; restoring configuration.', flush=True)
        finally:
            if args.enable and original is not None:
                wire.unlock()
                wire.command(2, original[0])
                wire.command(3, original[1])
                restored = wire.read_registers(2)
                if restored[:3] != original[:3]:
                    raise RuntimeError('RESTORE FAILED: ' + repr(restored))
                print(json.dumps({'restored_registers_0x02_to_0x05': restored}), flush=True)
        summary = {'counts': dict(counts), 'bad_checksums': wire.bad_checksums,
                   'native_samples': len(samples), 'output': args.output}
        if samples:
            for key in ('q_norm', 'q_euler_error_deg', 'step_deg', 'orthogonality_error'):
                vals = [s[key] for s in samples if key in s]
                if vals:
                    summary[key] = {'min': min(vals), 'max': max(vals), 'median': float(np.median(vals))}
            pitches = [s['euler_deg'][1] for s in samples if 'euler_deg' in s]
            summary['pitch_range_deg'] = [min(pitches), max(pitches)] if pitches else None
            summary['samples_abs_pitch_ge_85'] = sum(abs(p) >= 85 for p in pitches)
        print(json.dumps(summary), flush=True)
        Path(args.output + '.summary.json').write_text(json.dumps(summary, indent=2) + '\n')
        if not samples:
            raise SystemExit('No native quaternion packets received')


if __name__ == '__main__':
    main()
