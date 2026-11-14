"""Fit a reproducible, bench-only distorted camera model from saved images.

This never exports an accepted flight calibration. Batch holdouts and five-fold
errors remain visible, including failures; physical range/axis checks are separate.
"""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

from tools.calibrate_camera import corner_distances, detect_chessboard


def score_views(template, corners, matrix, distortion):
    errors, per_view = [], []
    for points in corners:
        ok, rotation, translation = cv2.solvePnP(template, points, matrix, distortion)
        if not ok:
            raise ValueError('Validation pose fit failed')
        predicted = cv2.projectPoints(template, rotation, translation, matrix, distortion)[0]
        residual = corner_distances(predicted, points)
        errors.extend(residual.tolist())
        per_view.append(float(np.percentile(residual, 95)))
    return {'p95_px': float(np.percentile(errors, 95)),
            'rms_px': float(np.sqrt(np.mean(np.square(errors)))), 'per_view_p95_px': per_view}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--images', type=Path, action='append', required=True,
                        help='Repeat for each separately captured batch')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--mode', choices=('raw10', 'nv12'), default='raw10')
    parser.add_argument('--columns', type=int, default=9)
    parser.add_argument('--rows', type=int, default=7)
    parser.add_argument('--square-mm', type=float, default=20)
    args = parser.parse_args()
    if args.columns < 3 or args.rows < 3 or not 0 < args.square_mm < 1000:
        parser.error('Invalid board geometry')
    if args.out.exists() and (not args.out.is_dir() or any(args.out.iterdir())):
        parser.error(f'Choose a new/empty output directory: {args.out}')
    corners, sources, batches, seen = [], [], [], set()
    for batch, directory in enumerate(args.images):
        if not directory.is_dir():
            parser.error(f'Image directory does not exist: {directory}')
        if directory.resolve() == args.out.resolve():
            parser.error('--out cannot be an input image directory')
        for path in sorted(directory.iterdir()):
            if path.suffix.lower() not in ('.png', '.jpg', '.jpeg'):
                continue
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            if digest in seen:
                continue
            image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
            if image is None or image.shape != (480, 640):
                parser.error(f'Not a 640x480 image: {path}')
            found, points = detect_chessboard(image, args.columns, args.rows)
            if not found:
                parser.error(f'Board not detected: {path}')
            corners.append(np.asarray(points, np.float32).reshape(-1, 1, 2))
            sources.append({'path': str(path), 'sha256': digest, 'batch': batch})
            batches.append(batch)
            seen.add(digest)
    if len(corners) < 15:
        parser.error('Need at least 15 distinct usable images')
    template = np.zeros((args.columns*args.rows, 3), np.float32)
    template[:, :2] = np.mgrid[:args.columns, :args.rows].T.reshape(-1, 2)*args.square_mm*.001
    # The earlier session comparisons showed little benefit and unstable edge
    # extrapolation from k3. Preserve k1/k2 and both tangential coefficients.
    flags = cv2.CALIB_FIX_K3

    def fit(indices):
        return cv2.calibrateCamera([template]*len(indices), [corners[i] for i in indices],
                                   (640, 480), None, None, flags=flags)

    folds = []
    for fold in range(5):
        train = [i for i in range(len(corners)) if i % 5 != fold]
        held = [i for i in range(len(corners)) if i % 5 == fold]
        rms, matrix, distortion, _, _ = fit(train)
        folds.append({'fold': fold, 'training_rms_px': float(rms),
                      **score_views(template, [corners[i] for i in held], matrix, distortion)})
    batch_checks = []
    if len(set(batches)) > 1:
        for batch in sorted(set(batches)):
            train = [i for i, b in enumerate(batches) if b != batch]
            held = [i for i, b in enumerate(batches) if b == batch]
            if len(train) < 15 or not held:
                parser.error('Each batch holdout needs at least 15 remaining training images')
            _, matrix, distortion, _, _ = fit(train)
            batch_checks.append({'held_out_batch': batch, 'views': len(held),
                                 **score_views(template, [corners[i] for i in held], matrix, distortion)})
    rms, matrix, distortion, _, _ = fit(list(range(len(corners))))
    values = [matrix[0, 0], matrix[1, 1], matrix[0, 2], matrix[1, 2], *distortion.ravel()]
    if not np.isfinite(values).all():
        parser.error('Non-finite camera model')
    report = {'stage': 'bench', 'runtime_pinhole_accepted': False,
              'approved_for_policy': False, 'mode': args.mode, 'image_size': [640, 480],
              'inner_corners': [args.columns, args.rows], 'square_m': args.square_mm*.001,
              'model': 'opencv_k1_k2_p1_p2_k3_fixed_zero', 'opencv': cv2.__version__,
              'views': len(corners), 'training_all_rms_px': float(rms),
              'camera_matrix': matrix.tolist(), 'distortion_opencv': distortion.ravel().tolist(),
              'five_folds': folds, 'batch_holdouts': batch_checks, 'source_images': sources,
              'image_error_limits_met': bool(rms <= .8 and all(f['p95_px'] <= 1 for f in folds)
                                            and batch_checks and all(b['p95_px'] <= 1 for b in batch_checks)),
              'limits': 'Bench candidate only. Batch results are model-development validation, not '
                        'flight acceptance. Range is a lamp-length proxy with unmodelled plane '
                        'foreshortening, bloom and detector endpoint error. Installation angle '
                        'and physical range/axes need independent checks.'}
    args.out.mkdir(parents=True, exist_ok=True)
    model_path = args.out/f'camera_model_{args.mode}_640x480'
    with model_path.open('x') as output:
        output.write(f'DRONE_CAMERA_V1 {args.mode} 640 480 bench\n')
        output.write(' '.join(f'{value:.12g}' for value in values[:4])+'\n')
        output.write(' '.join(f'{value:.12g}' for value in values[4:])+'\n')
    (args.out/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({k: report[k] for k in ('stage', 'views', 'training_all_rms_px',
                                           'image_error_limits_met', 'approved_for_policy')}, indent=2))
    print(f'Bench model: {model_path}; full validation details: {args.out / "report.json"}')


if __name__ == '__main__':
    main()
