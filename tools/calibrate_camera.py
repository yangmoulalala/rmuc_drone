#!/usr/bin/env python3
"""Calibrate saved 640x480 current-mode chessboard images; never deploy guessed intrinsics.

Use at least 15 different views of a 9x6-inner-corner board, covering the image
and several tilts/distances. Output includes held-out reprojection error and a
distortion check: the current runtime uses a pinhole projection without lens
undistortion, so significant lens distortion prevents exporting its four values.
"""
import argparse
import hashlib
import json
from pathlib import Path
import time
import urllib.request

import cv2
import numpy as np


def detect_chessboard(image, columns, rows):
    """Retry dark/low-contrast frames with a linear brightness stretch.

    RAW10 preview luma can occupy only 0..40 of the 8-bit range. OpenCV's
    NORMALIZE_IMAGE flag alone does not reliably handle those frames. Stretch
    intensities only: corner coordinates and saved calibration pixels stay raw.
    """
    flags = cv2.CALIB_CB_NORMALIZE_IMAGE
    found, points = cv2.findChessboardCornersSB(image, (columns, rows), flags)
    if found:
        return found, points
    low, high = int(image.min()), int(image.max())
    if high-low < 8 or (low == 0 and high == 255):
        return False, None
    stretched = cv2.normalize(image, None, 0, 255, cv2.NORM_MINMAX)
    return cv2.findChessboardCornersSB(stretched, (columns, rows), flags)


def corner_distances(first, second):
    """Compare OpenCV 4/5 point arrays without broadcasting corner dimensions."""
    first = np.asarray(first, np.float32).reshape(-1, 2)
    second = np.asarray(second, np.float32).reshape(-1, 2)
    if first.shape != second.shape:
        raise ValueError('Corner counts do not match')
    return np.linalg.norm(first-second, axis=1)


def fit_views(corners, size, columns=9, rows=6, square_m=.015):
    if len(corners) < 15:
        raise ValueError('Need at least 15 distinct usable views; 20–30 is preferable')
    if size != (640, 480):
        raise ValueError('This calibration contract requires 640x480 current-mode images')
    template = np.zeros((columns*rows, 3), np.float32)
    template[:, :2] = np.mgrid[:columns, :rows].T.reshape(-1, 2)*square_m
    corners = [np.asarray(c, np.float32).reshape(-1, 1, 2) for c in corners]
    if any(c.shape != (columns*rows, 1, 2) or not np.isfinite(c).all() for c in corners):
        raise ValueError('Malformed corners')
    centers = np.array([c.mean(axis=0)[0] for c in corners])
    spans = np.array([np.ptp(c[:, 0], axis=0) for c in corners])
    if np.ptp(centers[:, 0]) < size[0]*.15 or np.ptp(centers[:, 1]) < size[1]*.15:
        raise ValueError('Insufficient position diversity: move the board across the image')
    if spans[:, 0].max()/max(spans[:, 0].min(), 1) < 1.4:
        raise ValueError('Insufficient scale diversity: vary board distance')
    held_out = list(range(0, len(corners), 5))
    train = [i for i in range(len(corners)) if i not in held_out]
    rms, matrix, distortion, _, _ = cv2.calibrateCamera(
        [template]*len(train), [corners[i] for i in train], size, None, None)
    if not np.isfinite(matrix).all() or not np.isfinite(distortion).all():
        raise ValueError('Non-finite camera fit')
    fx, fy, cx, cy = matrix[0, 0], matrix[1, 1], matrix[0, 2], matrix[1, 2]
    plausible = (size[0]*.15 < fx < size[0]*5 and size[1]*.15 < fy < size[1]*5
                 and 0 <= cx < size[0] and 0 <= cy < size[1])
    errors = []
    for i in held_out:
        ok, rotation, translation = cv2.solvePnP(template, corners[i], matrix, distortion)
        if not ok:
            raise ValueError('Held-out pose fit failed')
        projected, _ = cv2.projectPoints(template, rotation, translation, matrix, distortion)
        errors.extend(corner_distances(projected, corners[i]).tolist())
    # Current observation geometry has no lens correction. Check across the
    # entire field of view, not just the chessboard's central observed points.
    grid = np.stack(np.meshgrid(np.linspace(0, size[0]-1, 25),
                               np.linspace(0, size[1]-1, 19)), -1).reshape(-1, 1, 2)
    undistorted = cv2.undistortPoints(grid.astype(np.float32), matrix, distortion, P=matrix)
    distortion_max = float(corner_distances(undistorted, grid).max())
    held_p95 = float(np.percentile(errors, 95))
    accepted = bool(plausible and rms <= .8 and held_p95 <= 1.0 and distortion_max <= 1.0)
    report = {'image_size': size, 'views': len(corners), 'training_indices': train,
              'held_out_indices': held_out, 'inner_corners': [columns, rows], 'square_m': square_m,
              'intrinsics': dict(fx=float(fx), fy=float(fy), cx=float(cx), cy=float(cy)),
              'distortion_opencv': distortion.ravel().tolist(), 'training_rms_px': float(rms),
              'held_out_p95_px': held_p95, 'max_full_image_undistortion_px': distortion_max,
              'runtime_pinhole_accepted': accepted,
              'limits': 'Image fit only; installation angle, metric range and physical axes need separate checks. '
                        'If distortion exceeds 1 px, runtime observation undistortion is needed before deployment.'}
    return report


def prepare_directories(images, out, capture=False, resume_capture=False):
    if resume_capture and not capture:
        raise ValueError('--resume-capture requires --capture-url')
    if images.resolve() == out.resolve():
        raise ValueError('--images and --out must be different directories')
    if not capture and not images.is_dir():
        raise ValueError(f'Image directory does not exist: {images}')
    destinations = [out, images] if capture else [out]
    # Check all destinations first; only explicit resume may reuse saved images.
    for path in destinations:
        if path.exists() and (not path.is_dir() or
                              (any(path.iterdir()) and not (path == images and resume_capture))):
            raise ValueError(f'Destination is not an empty directory: {path}. '
                             'Choose a new path to preserve existing images/results.')
    for path in destinations:
        path.mkdir(parents=True, exist_ok=True)


def read_preview(base):
    base = base.rstrip('/')
    with urllib.request.urlopen(base+'/frame.json', timeout=5) as response:
        meta = json.load(response)
    if (meta.get('width'), meta.get('height')) != (640, 480):
        raise ValueError('Preview is not current 640x480 mode')
    with urllib.request.urlopen(base+'/raw.nv12', timeout=5) as response:
        raw = response.read()
    if len(raw) != 640*480*3//2:
        raise ValueError('Incomplete NV12 capture')
    return np.frombuffer(raw, np.uint8, count=640*480).reshape(480, 640)


def write_diagnostic(path, image, columns, rows, found, points):
    diagnostic = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    if found:
        cv2.drawChessboardCorners(diagnostic, (columns, rows),
                                 np.asarray(points, np.float32).reshape(-1, 1, 2), True)
    # Match the orientation of live_preview, while keeping calibration inputs raw.
    diagnostic = np.rot90(diagnostic, 2).copy()
    label = f'{"FOUND" if found else "NOT FOUND"}: {columns}x{rows} inner corners'
    cv2.rectangle(diagnostic, (0, 0), (640, 25), (0, 0, 0), -1)
    cv2.putText(diagnostic, label, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, .5,
                (0, 255, 0) if found else (0, 180, 255), 1)
    if not cv2.imwrite(str(path), diagnostic):
        raise OSError(f'Could not write diagnostic image: {path}')


def check_preview(base, out, columns, rows, seconds=0):
    path = out/'preview-check.png'
    deadline = time.monotonic()+seconds
    attempts = 0
    print(f'Checking preview for up to {seconds:g}s: place the complete '
          f'{columns}x{rows} board in view and hold still.', flush=True)
    while True:
        image = read_preview(base)
        found, points = detect_chessboard(image, columns, rows)
        attempts += 1
        write_diagnostic(path, image, columns, rows, found, points)
        if found or attempts == 1 or attempts % 5 == 0:
            print(f'{"FOUND" if found else "NOT FOUND"}: {columns}x{rows} inner corners. '
                  f'Diagnostic: {path}', flush=True)
        if found or time.monotonic() >= deadline:
            break
        time.sleep(.5)
    if not found:
        print('Show the entire board and its white border, center it, hold still, '
              'and check focus/lighting before starting a timed capture.', flush=True)
    return found


def capture_views(base, images, columns, rows, seconds, diagnostic_dir=None):
    previous = None
    numbered = [(int(path.stem[5:]), path) for path in images.glob('view-*.png')
                if path.stem[5:].isdigit()]
    count = max((number for number, _ in numbered), default=-1)+1
    if numbered:
        last_path = max(numbered, key=lambda item: item[0])[1]
        last_image = cv2.imread(str(last_path), cv2.IMREAD_GRAYSCALE)
        if last_image is not None and last_image.shape == (480, 640):
            found, points = detect_chessboard(last_image, columns, rows)
            if found:
                previous = points
    base = base.rstrip('/')
    deadline = time.monotonic()+seconds
    attempts = detections = saved = 0
    diagnostic_path = diagnostic_dir/'capture-last.png' if diagnostic_dir else None
    print(f'Capturing {seconds:g}s, board {columns}x{rows} inner corners; '
          f'next image: view-{count:03d}.png', flush=True)
    while time.monotonic() < deadline:
        image = read_preview(base)
        found, points = detect_chessboard(image, columns, rows)
        attempts += 1
        detections += int(found)
        if found and (previous is None or corner_distances(points, previous).mean() > 8):
            ok, encoded = cv2.imencode('.png', image)
            if not ok:
                raise OSError('Could not encode calibration image')
            # Exclusive creation also prevents overwrites if another capture races us.
            with (images/f'view-{count:03d}.png').open('xb') as output:
                output.write(encoded.tobytes())
            previous = points
            count += 1
            saved += 1
            print(f'Saved view {count}: vary position, tilt and distance', flush=True)
        if attempts == 1 or attempts % 5 == 0:
            status = ('board detected; vary position, tilt and distance' if found else
                      f'no {columns}x{rows} board; show all corners and white border, hold still')
            print(f'Checked {attempts} frames | detected {detections} | '
                  f'saved {saved} new views | {status}', flush=True)
            if diagnostic_path:
                write_diagnostic(diagnostic_path, image, columns, rows, found, points)
        time.sleep(.5)
    if diagnostic_path and attempts:
        write_diagnostic(diagnostic_path, image, columns, rows, found, points)
    summary = {'checked_frames': attempts, 'detected_frames': detections, 'saved_views': saved,
               'last_diagnostic': str(diagnostic_path) if diagnostic_path and attempts else None}
    if not detections:
        print('No complete chessboard detected. Run --check-preview before another timed capture.', flush=True)
    print(f'Capture finished: {attempts} frames checked, {detections} detections, '
          f'{saved} new views.', flush=True)
    return summary


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--images', type=Path, help='Saved images; required except with --check-preview')
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--mode', choices=('raw10', 'nv12'), default='raw10')
    ap.add_argument('--columns', type=int, default=9)
    ap.add_argument('--rows', type=int, default=6)
    ap.add_argument('--square-mm', type=float, default=15)
    ap.add_argument('--capture-url', help='Existing live_preview URL; capture unannotated NV12 luma first')
    ap.add_argument('--capture-seconds', type=float, default=90)
    ap.add_argument('--resume-capture', action='store_true',
                    help='Append to existing captures from the same camera mode and board; preserve old images')
    ap.add_argument('--check-preview', action='store_true',
                    help='Wait briefly for a live chessboard, save a corner overlay and exit without fitting')
    ap.add_argument('--check-seconds', type=float, default=15,
                    help='Maximum wait for --check-preview (default: 15 seconds)')
    args = ap.parse_args()
    if args.columns < 3 or args.rows < 3 or not 0 < args.square_mm < 1000:
        ap.error('Invalid board geometry')
    if not np.isfinite(args.capture_seconds) or args.capture_seconds <= 0:
        ap.error('--capture-seconds must be finite and positive')
    if not np.isfinite(args.check_seconds) or args.check_seconds <= 0:
        ap.error('--check-seconds must be finite and positive')
    if args.check_preview:
        if not args.capture_url or args.resume_capture:
            ap.error('--check-preview requires --capture-url and cannot use --resume-capture')
        try:
            if args.out.exists() and (not args.out.is_dir() or any(args.out.iterdir())):
                raise ValueError(f'Destination is not an empty directory: {args.out}. Choose a new path.')
            args.out.mkdir(parents=True, exist_ok=True)
            found = check_preview(args.capture_url, args.out, args.columns, args.rows,
                                  seconds=args.check_seconds)
        except (OSError, ValueError) as error:
            ap.exit(1, f'Preview check failed: {error}\n')
        raise SystemExit(0 if found else 2)
    if args.images is None:
        ap.error('--images is required except with --check-preview')
    try:
        prepare_directories(args.images, args.out, capture=bool(args.capture_url),
                            resume_capture=args.resume_capture)
    except (OSError, ValueError) as error:
        ap.error(str(error))
    capture_summary = None
    if args.capture_url:
        capture_summary = capture_views(args.capture_url, args.images, args.columns, args.rows,
                                        args.capture_seconds, diagnostic_dir=args.out)
    used, rejected, corners, hashes = [], [], [], set()
    for path in sorted(args.images.iterdir()):
        if path.suffix.lower() not in ('.png', '.jpg', '.jpeg'):
            continue
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        if digest in hashes:
            rejected.append({'path': str(path), 'reason': 'duplicate image'}); continue
        hashes.add(digest)
        image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if image is None or image.shape != (480, 640):
            rejected.append({'path': str(path), 'reason': 'not a 640x480 image'}); continue
        found, points = detect_chessboard(image, args.columns, args.rows)
        if not found:
            rejected.append({'path': str(path), 'reason': 'corners not found'}); continue
        corners.append(points); used.append({'path': str(path), 'sha256': digest})
    try:
        report = fit_views(corners, (640, 480), args.columns, args.rows, args.square_mm*.001)
    except ValueError as error:
        report = {'runtime_pinhole_accepted': False, 'error': str(error)}
        if capture_summary and not corners and not capture_summary['detected_frames']:
            report['error'] = (f'No complete {args.columns}x{args.rows} chessboard detected in '
                               f'{capture_summary["checked_frames"]} frames. '
                               'Run --check-preview and inspect capture-last.png before retrying.')
    report.update(mode=args.mode, used_images=used, rejected_images=rejected, opencv=cv2.__version__)
    if capture_summary is not None:
        report['capture'] = capture_summary
    if report['runtime_pinhole_accepted']:
        values = report['intrinsics']
        (args.out/f'camera_intrinsics_{args.mode}_640x480').write_text(
            ' '.join(f'{values[key]:.9g}' for key in ('fx','fy','cx','cy'))+'\n')
    (args.out/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    raise SystemExit(0 if report['runtime_pinhole_accepted'] else 2)


if __name__ == '__main__':
    main()
