#!/usr/bin/env python3
"""lidar_probe.py: talk to the RPLIDAR C1 directly over serial, no ROS.

    python3 lidar_probe.py [--port /dev/ttyUSB0] [--revs 3] [--plot scan.png]

Prints device info and health, runs a scan for a few revolutions and prints a
summary (points per rev, range stats, nearest object by sector). Useful to
check the sensor before blaming ROS.

RPLIDAR protocol (Slamtec "RPLIDAR Interface Protocol", C1 = 460800 baud):
  request   A5 <cmd> [len payload checksum]
  response  A5 5A <len:30 bits | mode:2 bits, LE> <type>, then data
  GET_INFO   0x50 -> 20 bytes: model, fw_minor, fw_major, hw, serial[16]
  GET_HEALTH 0x52 -> 3 bytes: status (0 ok, 1 warn, 2 error), error code u16
  SCAN       0x20 -> stream of 5-byte nodes:
                     b0: quality<<2 | !S<<1 | S   (S = start of a new rev)
                     b1-2: angle_q6<<1 | 1 (check bit)   angle = q6/64 deg
                     b3-4: distance_q2                  dist = q2/4 mm
  STOP       0x25, RESET 0x40. The C1's motor spins up by itself on SCAN.
"""

import argparse
import math
import struct
import sys
import time

import serial

SYNC = b'\xa5\x5a'


def request(ser, cmd):
    ser.write(bytes([0xA5, cmd]))


def read_descriptor(ser):
    d = ser.read(7)
    if len(d) != 7 or d[:2] != SYNC:
        raise IOError(f'bad response descriptor: {d.hex()}')
    word = struct.unpack('<I', d[2:6])[0]
    return word & 0x3FFFFFFF, word >> 30, d[6]


def stop(ser):
    request(ser, 0x25)
    time.sleep(0.05)
    ser.reset_input_buffer()


def get_info(ser):
    request(ser, 0x50)
    n, _, _ = read_descriptor(ser)
    b = ser.read(n)
    model, fw_min, fw_maj, hw = b[0], b[1], b[2], b[3]
    return dict(model=model, firmware=f'{fw_maj}.{fw_min:02d}', hardware=hw,
                serial=b[4:20].hex().upper())


def get_health(ser):
    request(ser, 0x52)
    n, _, _ = read_descriptor(ser)
    status, err = struct.unpack('<BH', ser.read(n))
    return {0: 'OK', 1: 'WARNING', 2: 'ERROR'}.get(status, status), err


def scan(ser, revs):
    """Yield one list of (angle_deg, dist_m, quality) per revolution."""
    request(ser, 0x20)
    n, mode, _ = read_descriptor(ser)
    if n != 5:
        raise IOError(f'unexpected scan node size {n}')
    rev, got, bad = [], 0, 0
    deadline = time.monotonic() + 10 + revs * 2
    while got <= revs and time.monotonic() < deadline:
        b = ser.read(5)
        if len(b) < 5:
            continue
        s, ns = b[0] & 1, (b[0] >> 1) & 1
        if s == ns or not (b[1] & 1):
            bad += 1                       # lost sync: skip a byte and retry
            ser.read(1)
            continue
        if s and rev:
            if got:                        # the first rev is partial
                yield rev
            got += 1
            rev = []
        q = b[0] >> 2
        ang = (struct.unpack('<H', b[1:3])[0] >> 1) / 64.0
        dist = struct.unpack('<H', b[3:5])[0] / 4000.0
        rev.append((ang, dist, q))
    if bad:
        print(f'  ({bad} out-of-sync nodes skipped)', file=sys.stderr)


def summarize(rev):
    pts = [(a, d) for a, d, q in rev if d > 0]
    print(f'  {len(rev)} nodes, {len(pts)} with range', end='')
    if not pts:
        print()
        return
    ds = [d for _, d in pts]
    print(f'; range {min(ds):.3f}..{max(ds):.3f} m')
    sectors = {}
    for a, d in pts:
        k = int(((a + 22.5) % 360) // 45)
        sectors[k] = min(d, sectors.get(k, 99))
    names = ['front 0', 'fl 45', 'left 90', 'bl 135', 'back 180', 'br 225', 'right 270', 'fr 315']
    print('  nearest by sector (deg, lidar frame, CW-positive angles): ' +
          ', '.join(f'{names[k]}={sectors[k]:.2f}m' for k in sorted(sectors)))


def plot(rev, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    xs = [d * math.cos(math.radians(-a)) for a, d, _ in rev if d > 0]
    ys = [d * math.sin(math.radians(-a)) for a, d, _ in rev if d > 0]
    fig, ax = plt.subplots(figsize=(6, 6))
    ax.scatter(xs, ys, s=2)
    ax.plot([0], [0], 'r^')
    ax.set_aspect('equal')
    ax.grid(True)
    ax.set_title('RPLIDAR C1 scan (m, x = lidar front)')
    fig.savefig(path, dpi=120)
    print(f'  wrote {path}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='/dev/ttyUSB0')
    ap.add_argument('--baud', type=int, default=460800)
    ap.add_argument('--revs', type=int, default=3)
    ap.add_argument('--plot')
    a = ap.parse_args()

    with serial.Serial(a.port, a.baud, timeout=1) as ser:
        ser.dtr = False                    # some adapters gate the motor on DTR
        stop(ser)
        info = get_info(ser)
        print(f'info: model 0x{info["model"]:02X} fw {info["firmware"]} '
              f'hw {info["hardware"]} serial {info["serial"]}')
        print('health: %s (error code %d)' % get_health(ser))
        t0 = time.monotonic()
        last = None
        for i, rev in enumerate(scan(ser, a.revs)):
            print(f'rev {i + 1} at {time.monotonic() - t0:.2f}s:')
            summarize(rev)
            last = rev
        stop(ser)
        if last and a.plot:
            plot(last, a.plot)


if __name__ == '__main__':
    main()
