"""Independent forward projection, inverse geometry and bench authorization checks."""
import ctypes as c
import json
import math
from pathlib import Path
import subprocess
import tempfile


class Model(c.Structure):
    _fields_ = [('width', c.c_int), ('height', c.c_int),
                *[(name, c.c_float) for name in ('fx', 'fy', 'cx', 'cy')],
                ('distortion', c.c_float*5)]


class Detection(c.Structure):
    _fields_ = [*[(name, c.c_int) for name in ('valid', 'quad_ok', 'x0', 'y0', 'x1', 'y1', 'area')],
                *[(name, c.c_float) for name in ('cx', 'cy', 'fill', 'yellow_ratio', 'contrast', 'score')],
                ('lamp_pair', c.c_int), ('lamp_length_px', c.c_float), ('lamp_centers', c.c_float*4),
                ('lamp_boxes', c.c_int*8), ('lamp_quads', c.c_float*16), ('board_quad', c.c_float*8)]


class Measurement(c.Structure):
    _fields_ = [('xy', c.c_float*2), ('uv', c.c_float*2), ('range_m', c.c_float)]


def forward(model, x, y):
    k1, k2, p1, p2, k3 = model.distortion
    r2 = x*x+y*y
    radial = 1+k1*r2+k2*r2*r2+k3*r2**3
    return (model.fx*(x*radial+2*p1*x*y+p2*(r2+2*x*x))+model.cx,
            model.fy*(y*radial+p1*(r2+2*y*y)+2*p2*x*y)+model.cy)


def main():
    root = Path(__file__).resolve().parents[1]
    library = root/'onboard/build/native/camera_model_test.so'
    subprocess.run(['cc', '-shared', '-fPIC', '-O2', '-Wall', '-Wextra', '-Werror',
                    '-I',str(root/'onboard'),'-o', str(library), str(root/'onboard/camera_model.c'), '-lm'], check=True)
    lib = c.CDLL(str(library))
    lib.camera_model_validate.argtypes = [c.POINTER(Model)]
    lib.camera_model_matches_hardware.argtypes = [c.POINTER(Model)]
    lib.camera_unproject.argtypes = [c.POINTER(Model), c.c_float, c.c_float, c.POINTER(c.c_float)]
    lib.camera_model_load.argtypes = [c.POINTER(Model), c.c_char_p, c.c_char_p, c.c_int, c.c_int]
    lib.camera_measure_lamps.argtypes = [c.POINTER(Model), c.POINTER(Detection), c.c_float, c.POINTER(Measurement)]
    cfg = json.loads((root/'cfg/hardware-current.json').read_text())['cam']
    model = Model(cfg['width'], cfg['height'], cfg['fx'], cfg['fy'], cfg['cx'], cfg['cy'],
                  (c.c_float*5)(*cfg['distortion']))
    assert lib.camera_model_validate(c.byref(model)) == 0
    assert lib.camera_model_matches_hardware(c.byref(model)) == 1
    model.distortion[0] += .01
    assert lib.camera_model_matches_hardware(c.byref(model)) == 0
    model.distortion[0] -= .01
    count = 0
    for ix in range(-20, 21):
        for iy in range(-16, 17):
            x, y = ix*.02, iy*.02
            px, py = forward(model, x, y)
            if not (0 <= px <= 639 and 0 <= py <= 479):
                continue
            xy = (c.c_float*2)()
            assert lib.camera_unproject(c.byref(model), px, py, xy) == 0, (px, py)
            assert max(abs(xy[0]-x), abs(xy[1]-y)) < 3e-7, (x, y, list(xy))
            count += 1
    for px, py in [(-1, 10), (640, 10), (10, 480), (float('nan'), 1)]:
        assert lib.camera_unproject(c.byref(model), px, py, (c.c_float*2)()) != 0
    # Generate ideal centreline endpoint quads using a separate double-precision
    # forward camera, varying distance, off-axis position and arbitrary roll.
    for depth in (.4, 1, 3):
        for cx, cy in ((0, 0), (.15, -.08), (-.15, .08)):
            for angle in (0, .7, 1.5, 2.8):
                detection = Detection(valid=1, lamp_pair=1)
                ca, sa = math.cos(angle), math.sin(angle)
                for lamp in range(2):
                    ends = []
                    for end in (-1, 1):
                        ox, oy = (lamp-.5)*.12, end*.028
                        ends.append(forward(model, cx+(ca*ox-sa*oy)/depth,
                                            cy+(sa*ox+ca*oy)/depth))
                    if lamp:
                        ends.reverse()  # Detector orientations can disagree.
                    detection.lamp_quads[lamp*8:lamp*8+8] = [*ends[0], *ends[1], *ends[1], *ends[0]]
                measured = Measurement()
                assert lib.camera_measure_lamps(c.byref(model), c.byref(detection), .056, c.byref(measured)) == 0
                assert max(abs(measured.xy[0]-cx), abs(measured.xy[1]-cy)) < 1e-6
                expected = depth*math.sqrt(1+cx*cx+cy*cy)
                assert abs(measured.range_m-expected) < 2e-5, (expected, measured.range_m)
                assert abs(measured.uv[0]-cx/.8540813798) < 2e-6
                assert abs(measured.uv[1]+cy/.4804207761) < 2e-6
    detection.lamp_pair = 0
    assert lib.camera_measure_lamps(c.byref(model), c.byref(detection), .056, c.byref(measured)) != 0
    detection.lamp_pair = 1
    detection.lamp_quads[:] = [100]*16
    assert lib.camera_measure_lamps(c.byref(model), c.byref(detection), .056, c.byref(measured)) != 0
    with tempfile.TemporaryDirectory(prefix='drone-camera-test-') as temporary:
        path = Path(temporary)/'model'
        text = 'DRONE_CAMERA_V1 nv12 640 480 bench\n400 400 320 240\n0 0 0 0 0\n'
        rejected = [text.replace('bench', 'accepted'), text+'junk', text.replace('400 400', 'nan 400'),
                    text.replace('640 480', '320 240'), text.replace('nv12', 'raw10'),
                    text.replace('0 0 0 0 0', '-10 0 0 0 0'), text[:-4]]
        for content in [text, *rejected]:
            path.write_text(content)
            rc = lib.camera_model_load(c.byref(Model()), str(path).encode(), b'nv12', 640, 480)
            assert (rc == 0) == (content == text), content
        path.write_text(text)
        # Use the established real detector fixture to exercise runtime wiring.
        source = (root/'onboard/fixtures/lamp_samples-000.nv12').read_bytes()
        padded = bytearray([150])*(640*480)+bytearray([128])*(640*480//2)
        for y in range(240):
            padded[(y+120)*640+160:(y+120)*640+480] = source[y*320:(y+1)*320]
        for y in range(120):
            padded[307200+(y+60)*640+160:307200+(y+60)*640+480] = source[76800+y*320:76800+(y+1)*320]
        frame = Path(temporary)/'frame.nv12'
        frame.write_bytes(padded)
        command = [str(root/'onboard/build/native/drone_shadow'), '--input', str(frame),
                   '--camera-model', str(path), '--log', '/dev/stdout', '--status', str(Path(temporary)/'status')]
        # A valid but different model must be rejected by the trained runtime.
        rejected_run = subprocess.run(command, capture_output=True, text=True)
        assert rejected_run.returncode == 2 and 'mismatched bench camera model' in rejected_run.stderr
        path.write_text('DRONE_CAMERA_V1 nv12 640 480 bench\n' +
                        ' '.join(str(cfg[k]) for k in ('fx','fy','cx','cy')) + '\n' +
                        ' '.join(map(str,cfg['distortion'])) + '\n')
        result = subprocess.run(command, capture_output=True, text=True, check=True)
        row = json.loads(result.stdout.splitlines()[-1])
        assert row['valid'] and row['camera_geometry_valid'] and row['camera_model_loaded']
        assert row['camera_calibrated'] == 0
        assert row['control_state'] != 'policy_active'
        assert subprocess.run(command+['--fx', '400'], capture_output=True).returncode == 2
    print(f'Camera distortion PASS: {count} inverse rays, 36 lamp poses, parser and bench guard')


if __name__ == '__main__':
    main()
