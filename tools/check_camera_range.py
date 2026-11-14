"""Measure a bench camera candidate through the existing preview; never controls the board."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import statistics
import subprocess
import tempfile
import time
from zoneinfo import ZoneInfo

import urllib.request

from tools.calibrate_camera import detect_chessboard


def read_model(data, mode):
    import numpy as np
    fields = data.decode('ascii').split()
    if len(fields) != 14 or fields[:5] != ['DRONE_CAMERA_V1', mode, '640', '480', 'bench']:
        raise ValueError('Expected a matching 640x480 bench model')
    values = np.asarray(fields[5:], dtype=float)
    if not np.isfinite(values).all() or min(values[:2]) <= 0:
        raise ValueError('Invalid camera coefficients')
    fx, fy, cx, cy = values[:4]
    return np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]]), values[4:]


def measure_chessboard(gray, matrix, distortion, columns=9, rows=7, square_m=.02):
    import cv2
    import numpy as np
    found, points = detect_chessboard(gray, columns, rows)
    if not found:
        return {'geometry_valid': False}, None
    objects = np.zeros((columns*rows, 3), np.float32)
    objects[:, :2] = np.mgrid[:columns, :rows].T.reshape(-1, 2)*square_m
    ok, rotation, translation = cv2.solvePnP(objects, points, matrix, distortion)
    if not ok:
        return {'geometry_valid': False}, points
    transform = cv2.Rodrigues(rotation)[0]
    center = transform @ np.array([(columns-1)*square_m/2, (rows-1)*square_m/2, 0]) + translation.ravel()
    projected = cv2.projectPoints(objects, rotation, translation, matrix, distortion)[0]
    errors = np.linalg.norm(projected.reshape(-1, 2)-points.reshape(-1, 2), axis=1)
    valid = bool(np.isfinite(center).all() and center[2] > 0)
    return {'geometry_valid': valid, 'range_m': float(np.linalg.norm(center)),
            'optical_depth_m': float(center[2]), 'center_camera_m': center.tolist(),
            'reprojection_p95_px': float(np.percentile(errors, 95)),
            'camera_calibrated': False, 'stage': 'bench'}, points


def summarize(samples, distance):
    valid = [sample['range_m'] for sample in samples if sample.get('geometry_valid')]
    return {'samples': len(samples), 'valid_samples': len(valid),
            'median_range_m': statistics.median(valid) if valid else None,
            'median_error_percent': (statistics.median(valid)/distance-1)*100 if valid else None,
            'range_min_m': min(valid) if valid else None, 'range_max_m': max(valid) if valid else None}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--preview-url', default='http://127.0.0.1:8765')
    parser.add_argument('--mode', choices=('raw10', 'nv12'), default='raw10')
    parser.add_argument('--target', choices=('lamps', 'chessboard'), default='lamps')
    parser.add_argument('--columns', type=int, default=9)
    parser.add_argument('--rows', type=int, default=7)
    parser.add_argument('--square-mm', type=float, default=20)
    parser.add_argument('--snapshot', type=Path, help='Save latest frame with detected chessboard corners')
    parser.add_argument('--distance-m', type=float, required=True,
                        help='Measured straight-line lens-to-target-centre distance, metres')
    parser.add_argument('--position', choices=('center', 'left', 'right', 'top', 'bottom'), default='center')
    parser.add_argument('--seconds', type=float, default=8)
    parser.add_argument('--out', type=Path, required=True, help='Append-only JSONL measurement log')
    args = parser.parse_args()
    if not 0 < args.distance_m < 30 or not 0 < args.seconds <= 60:
        parser.error('Use a finite distance in (0,30) m and duration in (0,60] seconds')
    if min(args.columns, args.rows) < 3 or not 0 < args.square_mm < 1000:
        parser.error('Invalid chessboard geometry')
    binary = Path(__file__).resolve().parents[1]/'onboard/build/native/camera_geometry_probe'
    if args.target == 'lamps' and not binary.is_file():
        parser.error('Build first: make -C onboard all')
    model_bytes = args.model.read_bytes()
    matrix, distortion = read_model(model_bytes, args.mode)
    samples = []
    with tempfile.TemporaryDirectory(prefix='drone-range-') as temporary:
        directory = Path(temporary)
        # Freeze model bytes for the entire measurement and retain their hash.
        model = directory/'camera_model'
        model.write_bytes(model_bytes)
        frame = directory/'frame.nv12'
        deadline = time.monotonic()+args.seconds
        while time.monotonic() < deadline:
            base = args.preview_url.rstrip('/')
            # Metadata and raw payload are published separately; dimensions are
            # stable in a session. The probe needs the complete NV12 payload.
            with urllib.request.urlopen(base+'/frame.json', timeout=5) as response:
                meta = json.load(response)
            with urllib.request.urlopen(base+'/status', timeout=5) as response:
                status = json.load(response)
            if not status.get('running') or status.get('age', 100) > 2:
                raise ValueError('Preview stopped or frame is stale')
            if (meta.get('width'), meta.get('height')) != (640, 480):
                raise ValueError('Preview must be the same 640x480 capture mode as the model')
            with urllib.request.urlopen(base+'/raw.nv12', timeout=5) as response:
                raw = response.read()
            if len(raw) != 640*480*3//2:
                raise ValueError('Incomplete NV12 frame')
            if args.target == 'chessboard':
                import cv2
                import numpy as np
                gray = np.frombuffer(raw, np.uint8, count=640*480).reshape(480, 640)
                sample, points = measure_chessboard(gray, matrix, distortion, args.columns,
                                                    args.rows, args.square_mm*.001)
                sample['luma_min_max'] = [int(gray.min()), int(gray.max())]
                if args.snapshot:
                    display = cv2.normalize(gray, None, 0, 255, cv2.NORM_MINMAX)
                    image = cv2.cvtColor(display, cv2.COLOR_GRAY2BGR)
                    if points is not None:
                        cv2.drawChessboardCorners(image, (args.columns, args.rows),
                                                 points.reshape(-1, 1, 2), True)
                    image = cv2.rotate(image, cv2.ROTATE_180)
                    label = f'{sample["range_m"]*100:.1f} cm' if sample['geometry_valid'] else 'Board not found'
                    cv2.putText(image, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 255, 0), 2)
                    args.snapshot.parent.mkdir(parents=True, exist_ok=True)
                    if not cv2.imwrite(str(args.snapshot), image):
                        raise OSError(f'Cannot save snapshot: {args.snapshot}')
            else:
                frame.write_bytes(raw)
                result = subprocess.run([str(binary), str(model), args.mode, str(frame)],
                                        check=True, capture_output=True, text=True, timeout=5)
                sample = json.loads(result.stdout)
            samples.append(sample)
            print(f'{sample["range_m"]:.3f} m' if sample['geometry_valid'] else
                  (f'Chessboard not detected ({args.columns}x{args.rows}; '
                   f'luma {sample["luma_min_max"]}); check lighting, focus and full board'
                   if args.target == 'chessboard' else
                   'No usable lamp pair: show the 135x125 mm target with both 56 mm lamps'), flush=True)
            time.sleep(.5)
    report = {'at': datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),
              'stage': 'bench', 'mode': args.mode, 'position': args.position, 'target': args.target,
              'inner_corners': [args.columns, args.rows], 'square_m': args.square_mm*.001,
              'measured_distance_m': args.distance_m, 'model_path': str(args.model),
              'model_sha256': hashlib.sha256(model_bytes).hexdigest(),
              'camera_mode_verified_by_tool': False,
              'limits': 'Source preview must retain the calibration capture mode/focus. '
                        'Chessboard uses fitted pose and the stated square size; it does not '
                        'independently prove intrinsics or lamp ranging accuracy. Lamp target '
                        'uses a length proxy and needs fixed orientation. No policy approval or board update.',
              **summarize(samples, args.distance_m), 'observations': samples}
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open('a') as output:
        output.write(json.dumps(report)+'\n')
    print(json.dumps({k: report[k] for k in ('samples', 'valid_samples', 'median_range_m',
                                           'median_error_percent')}, indent=2))
    print(f'Measurement appended: {args.out}')
    raise SystemExit(0 if report['valid_samples'] else 2)


if __name__ == '__main__':
    main()
