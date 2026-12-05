"""640-pixel centre-only detection, range proxy and runtime/viewer integration.

Synthetic raster tests establish contracts, not real-camera detection rates.
"""
import ctypes as c
import io
import json
import math
from pathlib import Path
import subprocess
import tempfile

import numpy as np
from PIL import Image

from tools.test_camera_distortion import Detection, Measurement, Model, forward
from tools.live_preview import parse_header, make_jpeg


class Config(c.Structure):
    _fields_ = [(n, c.c_uint8) for n in ('dark', 'yellow_y', 'yellow_u', 'yellow_v')] + [
        ('min_area', c.c_int), ('max_area', c.c_int)] + [
        (n, c.c_float) for n in ('min_aspect', 'max_aspect', 'fill', 'yellow', 'contrast')] + [
        ('require_lamps', c.c_int), ('board_width', c.c_float),
        ('board_height', c.c_float), ('lamp_length', c.c_float)]


def render(distance=5, angle=0, center=(320, 240), fault=None):
    # Independent frontal projection onto Bayer-sized 2x2 cells. Lamps here
    # are unresolved compact spots, intentionally without long white cores.
    yy, xx = np.indices((240, 320), dtype=float)
    xx = 2*xx+.5-center[0]; yy = 2*yy+.5-center[1]
    a = math.radians(angle)
    x = xx*math.cos(a)+yy*math.sin(a)
    y = -xx*math.sin(a)+yy*math.cos(a)
    span = 820*.135/distance
    height = 823*.125/distance
    luma = np.full((240, 320), 145, np.uint8)
    board = (abs(x)<span/2+1) & (abs(y)<height/2)
    luma[board] = 25
    if fault == 'no_board': luma[:] = 145
    if fault == 'dark_background': luma[:] = 25
    chroma = np.full((240, 320, 2), 128, np.uint8)
    radius = 2.8 if fault != 'merged' else span
    for side in (-1, 1):
        if fault == 'single' and side == 1: continue
        spot = (x-side*span/2)**2+y*y < radius**2
        if fault == 'dim':
            luma[spot] = 55
            chroma[spot] = [110, 165]
        elif fault == 'white':
            luma[spot] = 135
            chroma[spot] = [128, 128]
        elif fault == 'purple':
            luma[spot] = 135
            chroma[spot] = [170, 128]
        elif fault == 'yellow':
            luma[spot] = 135
            chroma[spot] = [50, 150]
        elif fault == 'pure_red':
            luma[spot] = 75
            chroma[spot] = [85, 235]
        else:
            luma[spot] = 135
            chroma[spot] = [95, 205]
    return luma.repeat(2, 0).repeat(2, 1).tobytes()+chroma.tobytes()


def main():
    root = Path(__file__).resolve().parents[1]
    build = root/'onboard/build/native'
    build.mkdir(parents=True, exist_ok=True)
    library = build/'point_target_test.so'
    subprocess.run(['cc', '-shared', '-fPIC', '-O2', '-Wall', '-Wextra', '-Werror',
                    str(root/'onboard/vision.c'), str(root/'onboard/camera_model.c'),
                    '-o', str(library), '-lm'], check=True)
    lib = c.CDLL(str(library))
    lib.vision_default_config.argtypes = [c.POINTER(Config)]
    lib.vision_detect_nv12.argtypes = [c.c_void_p, c.c_int, c.c_int, c.POINTER(Config), c.POINTER(Detection)]
    lib.camera_measure_target.argtypes = [c.POINTER(Model), c.POINTER(Detection),
                                        c.c_float, c.c_float, c.POINTER(Measurement)]
    lib.camera_measure_lamps.argtypes = [c.POINTER(Model), c.POINTER(Detection), c.c_float, c.POINTER(Measurement)]
    config = Config(); lib.vision_default_config(c.byref(config))
    def detect(frame):
        d = Detection()
        assert lib.vision_detect_nv12(frame, 640, 480, c.byref(config), c.byref(d)) == 0
        return d
    count = 0
    for distance in (4, 5, 6, 8, 10):
        for angle in range(-180, 180, 15):
            for center in ((320, 240), (501, 351), (121.5, 131.5)):
                d = detect(render(distance, angle, center))
                assert d.valid and d.lamp_pair == 2, (distance, angle, center)
                assert math.hypot(d.cx-center[0], d.cy-center[1]) < 1.5
                assert not d.quad_ok and not d.lamp_length_px and not any(d.lamp_quads) and not any(d.board_quad)
                count += 1
    for fault in ('no_board', 'dark_background', 'single', 'dim', 'white', 'purple', 'yellow', 'merged'):
        assert not detect(render(fault=fault)).valid, fault
    pure_red = detect(render(fault='pure_red'))
    assert pure_red.valid and pure_red.lamp_pair == 2, 'pure red distant pair'
    # Distant white cores with just one dim red fringe cell per lamp.
    # Only the upper board boundary is visible against dark furniture.
    def fringe_frame(fault=None):
        y=np.full((240,320),30,np.uint8)
        y[:114,:]=48
        y[114:127,152:166]=25
        uv=np.full((240,320,2),128,np.uint8)
        if fault=='no_edge':y[:]=25
        if fault=='single_bright_sample':
            y[:]=25;y[111,156]=100
        for x in (152,164):
            if fault=='single' and x==164:continue
            y[118:122,x]=245 if fault!='no_core' else 60
            y[120,x+1]=85
            uv[120,x+1]=([150,125] if fault == 'purple_fringe' else
                          [50,150] if fault == 'yellow_fringe' else
                          [128,128] if fault == 'white' else [100,180])
        return y.repeat(2,0).repeat(2,1).tobytes()+uv.tobytes()
    for turns in range(4):
        frame=fringe_frame()
        # Preserve NV12 cells while rotating 180 degrees or reflecting axes.
        y=np.frombuffer(frame,np.uint8,count=640*480).reshape(480,640)
        uv=np.frombuffer(frame,np.uint8,offset=640*480).reshape(240,320,2)
        if turns&1:y=y[::-1];uv=uv[::-1]
        if turns&2:y=y[:,::-1];uv=uv[:,::-1]
        d=detect(y.tobytes()+uv.tobytes())
        assert d.valid and d.lamp_pair==2, ('dim red fringe with one visible edge',turns)
    for fault in ('no_edge','single_bright_sample','single','no_core','white','purple_fringe','yellow_fringe'):
        assert not detect(fringe_frame(fault)).valid, ('fringe rejection',fault)
    # Two equally supported targets must not cause an arbitrary target jump.
    first = np.frombuffer(render(center=(200, 200)), np.uint8).copy()
    second = np.frombuffer(render(center=(440, 300)), np.uint8)
    y1 = first[:640*480].reshape(480, 640); y2 = second[:640*480].reshape(480, 640)
    y1[:, 320:] = y2[:, 320:]
    first[640*480:].reshape(240, 640)[:, 320:] = second[640*480:].reshape(240, 640)[:, 320:]
    assert not detect(first.tobytes()).valid
    cfg = json.loads((root/'cfg/hardware-current.json').read_text())['cam']
    model = Model(640, 480, cfg['fx'], cfg['fy'], cfg['cx'], cfg['cy'], (c.c_float*5)(*cfg['distortion']))
    # Independently project two centre points through real K/D, including roll
    # and off-axis slant range. The endpoint-only API must reject these points.
    for depth in (4, 6, 10):
        for angle in (0, .7, 1.6):
            x, y = .12, -.08
            d = Detection(valid=1, lamp_pair=2)
            for i, side in enumerate((-1, 1)):
                px, py = forward(model, x+side*.0675/depth*math.cos(angle),
                                 y+side*.0675/depth*math.sin(angle))
                d.lamp_centers[2*i] = px; d.lamp_centers[2*i+1] = py
            out = Measurement()
            assert lib.camera_measure_lamps(c.byref(model), c.byref(d), .056, c.byref(out)) != 0
            assert lib.camera_measure_target(c.byref(model), c.byref(d), .056, .135, c.byref(out)) == 0
            assert abs(out.range_m-depth*math.sqrt(1+x*x+y*y)) < .001
            assert abs(out.uv[0]-x/.8540813798) < 1e-5
            assert abs(out.uv[1]+y/.4804207761) < 1e-5
    d.lamp_centers[2] = d.lamp_centers[0]; d.lamp_centers[3] = d.lamp_centers[1]
    assert lib.camera_measure_target(c.byref(model), c.byref(d), .056, .135, c.byref(out)) != 0
    with tempfile.TemporaryDirectory() as temporary:
        frame = render(center=(380, 220)); path = Path(temporary)/'point.nv12'; path.write_bytes(frame)
        command = [str(build/'drone_shadow'), '--input', str(path), '--fx', '820', '--fy', '823',
                   '--cx', '320', '--cy', '240', '--status', '/dev/null']
        result = subprocess.run(command+['--log', '/dev/stdout'], capture_output=True, text=True, check=True)
        row = json.loads(result.stdout.splitlines()[-1])
        assert row['valid'] and row['lamp_pair'] == 2 and row['camera_geometry_valid']
        assert abs(row['uv'][0]-60/(820*.8540813798)) < .003
        assert abs(row['z']-5) < .4, row['z']
        # With the hardware K/D model loaded, a point must also reach the real
        # calibrated runtime branch; a missing model must not invent a range.
        model_path = Path(temporary)/'model.txt'
        model_path.write_text('DRONE_CAMERA_V1 nv12 640 480 bench '+
                              ' '.join(map(str, [cfg[k] for k in ('fx', 'fy', 'cx', 'cy')]+cfg['distortion']))+'\n')
        base = [str(build/'drone_shadow'), '--input', str(path), '--log', '/dev/stdout', '--status', '/dev/null']
        calibrated = json.loads(subprocess.check_output(base+['--camera-model', str(model_path)], text=True).splitlines()[-1])
        assert calibrated['valid'] and calibrated['camera_geometry_valid'] and 4 < calibrated['z'] < 6
        missing = json.loads(subprocess.check_output(base, text=True).splitlines()[-1])
        assert missing['valid'] and not missing['camera_geometry_valid']
        stream = subprocess.check_output(command+['--stream-every', '1', '--log', '/dev/null'])
        header, payload = stream.split(b'\n', 1); meta = parse_header(header)
        assert meta['point_only'] and not meta['lamp_pair']
        for rotation in (0, 180):
            meta['display_rotation_deg'] = rotation
            image = np.array(Image.open(io.BytesIO(make_jpeg(payload, meta))))
            x, y = round(meta['cx']), round(meta['cy'])
            if rotation: x, y = 639-x, 479-y
            red, green, blue = map(int, image[y, x])
            assert green > red+40 and green > blue+40
            # Verify no red board outline is drawn above/below the red spot row.
            for band in (image[y-24:y-7, x-30:x+30], image[y+8:y+25, x-30:x+30]):
                roi = band.astype(int)
                assert not ((roi[..., 0]>roi[..., 1]+80)&(roi[..., 0]>roi[..., 2]+80)).any()
    print(f'Point targets PASS: {count} raster poses, clutter/ambiguity rejection, K/D range, runtime uv and point-only viewer')


if __name__ == '__main__':
    main()
