"""Upright physical camera -> distorted RAW pixels -> policy -> FLU body ray.

Unlike inverse-projection tests, expected directions start in the physical
upright camera frame, independently of the adapter's implementation. Current
hardware was confirmed upright at Viewer rotation 0 with the FC/body level.
"""
import ctypes as c
import math
from pathlib import Path
import subprocess
import tempfile

from tools.test_camera_distortion import Model, Detection, Measurement, forward
import json


def main():
    root = Path(__file__).resolve().parents[1]
    cfg = json.loads((root/'cfg/hardware-current.json').read_text())['cam']
    model = Model(640, 480, cfg['fx'], cfg['fy'], cfg['cx'], cfg['cy'],
                  (c.c_float*5)(*cfg['distortion']))
    with tempfile.TemporaryDirectory() as temporary:
        library = Path(temporary)/'orientation.so'
        subprocess.run(['cc', '-shared', '-fPIC', '-O2', '-Wall', '-Wextra', '-Werror',
                        str(root/'onboard/camera_model.c'), str(root/'onboard/obs.c'),
                        '-lm', '-o', str(library)], check=True)
        lib = c.CDLL(str(library))
        ptr = c.c_void_p
        lib.camera_measure_lamps.argtypes = [ptr, ptr, c.c_float, ptr]
        lib.camera_sensor_to_policy_uv.argtypes = [ptr, ptr]
        lib.obs_reset.argtypes = [ptr, c.c_float, c.c_float]
        lib.obs_frame.argtypes = [ptr, ptr, ptr, ptr, c.c_int, c.c_int, c.c_float,
                                 c.c_float, ptr, c.c_float, c.c_float, ptr]
        tilt = math.radians(14)
        count = 0
        for depth in (.5, 1., 3.):
            for x in (-.15, 0., .15):
                for y in (-.1, 0., .1):
                    detection = Detection(valid=1, lamp_pair=1)
                    for lamp in range(2):
                        ends = [forward(model, x+(lamp-.5)*.12/depth,
                                        y+end*.028/depth) for end in (-1, 1)]
                        detection.lamp_quads[lamp*8:lamp*8+8] = [*ends[0], *ends[1], *ends[1], *ends[0]]
                    measurement = Measurement()
                    assert lib.camera_measure_lamps(c.byref(model), c.byref(detection), .056,
                                                    c.byref(measurement)) == 0
                    uv = (c.c_float*2)()
                    lib.camera_sensor_to_policy_uv(measurement.uv, uv)
                    assert abs(uv[0]-x/.8540813798) < 2e-6
                    assert abs(uv[1]+y/.4804207761) < 2e-6
                    assert max(abs(uv[i]-measurement.uv[i]) for i in range(2)) < 1e-8
                    # Asymmetric principal point and tangential distortion:
                    # using image-centre coordinates is NOT equivalent to K/D.
                    state = c.create_string_buffer(512)
                    zero = (c.c_float*3)(0, 0, 0)
                    out = (c.c_float*42)()
                    lib.obs_reset(state, .110, 2.8)
                    lib.obs_frame(state, zero, zero, uv, 1, 0, measurement.range_m,
                                  1., zero, 1., 1/30, out)
                    expected = [depth*(math.cos(tilt)+math.sin(tilt)*y),
                                -depth*x, depth*(math.sin(tilt)-math.cos(tilt)*y)]
                    assert max(abs(out[35+i]-expected[i]) for i in range(3)) < 2e-5
                    # FLU y is left-positive: image right must point body-right.
                    if x:
                        assert out[36]*x < 0
                    lib.camera_sensor_to_policy_uv(measurement.uv, measurement.uv)
                    assert max(abs(measurement.uv[i]-uv[i]) for i in range(2)) < 1e-8
                    count += 1
    print(f'Camera mount PASS: {count} upright physical left/right/up/down rays through RAW K/D, 0 deg adapter and FLU body observations')


if __name__ == '__main__':
    main()
