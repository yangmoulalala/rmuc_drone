#!/usr/bin/env python3
"""Check camera projection/range and reject malformed intrinsic arguments."""
import json
import math
from pathlib import Path
import subprocess
import tempfile


def main():
    root = Path(__file__).resolve().parents[1]
    binary = root / 'onboard/build/native/drone_shadow'
    frame = root / 'onboard/fixtures/lamp_samples-000.nv12'
    source=frame.read_bytes()
    with tempfile.TemporaryDirectory(prefix='drone-camera-640-') as temporary:
        padded=bytearray([150])*(640*480)+bytearray([128])*(640*480//2)
        for y in range(240):
            padded[(y+120)*640+160:(y+120)*640+480]=source[y*320:(y+1)*320]
        for y in range(120):
            row = source[76800+y*320:76800+(y+1)*320]
            swapped = bytearray(320)
            swapped[0::2] = row[1::2]
            swapped[1::2] = row[0::2]
            padded[640*480+(y+60)*640+160:640*480+(y+60)*640+480]=swapped
        frame=Path(temporary)/'fixture-640.nv12';frame.write_bytes(padded)
        command = [str(binary), '--input', str(frame), '--fx', '400', '--fy', '400',
                   '--cx', '320', '--cy', '240', '--log', '/dev/stdout', '--status', '/dev/null']
        result = subprocess.run(command, text=True, capture_output=True, check=True)
        row = json.loads(result.stdout.splitlines()[-1])
        assert row['valid'] and row['lamp_pair']
        expected = [(row['cx'] - 320) / (400 * 0.8540813798),
                    (240 - row['cy']) / (400 * 0.4804207761)]
        assert max(abs(x-y) for x, y in zip(row['uv'], expected)) < 0.0001
        distance = 400 * .056 / row['lamp_px'] * math.sqrt(
            1 + ((row['cx']-320)/400)**2 + ((row['cy']-240)/400)**2)
        assert abs(distance-row['z']) < .001
        cases = [
            ['--fx', 'nan'],
            ['--fx', '400', '--fy', '400', '--cx', 'oops', '--cy', '120'],
            ['--fx', '400'],
            ['--fx', '-1', '--fy', '400', '--cx', '160', '--cy', '120'],
            ['--pixel-format', 'raw10', '--input', str(frame)],
            ['--pixel-format', 'oops'],
        ]
        for flags in cases:
            result = subprocess.run([str(binary), *flags], capture_output=True)
            assert result.returncode == 2, flags
        print('Camera projection/range and malformed intrinsic arguments PASS')

if __name__ == '__main__':
    main()