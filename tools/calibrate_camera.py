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
        errors.extend(np.linalg.norm(projected-corners[i], axis=2).ravel().tolist())
    # Current observation geometry has no lens correction. Check across the
    # entire field of view, not just the chessboard's central observed points.
    grid = np.stack(np.meshgrid(np.linspace(0, size[0]-1, 25),
                               np.linspace(0, size[1]-1, 19)), -1).reshape(-1, 1, 2)
    undistorted = cv2.undistortPoints(grid.astype(np.float32), matrix, distortion, P=matrix)
    distortion_max = float(np.linalg.norm(undistorted-grid, axis=2).max())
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


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--images', type=Path, required=True)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--mode', choices=('raw10', 'nv12'), default='raw10')
    ap.add_argument('--columns', type=int, default=9)
    ap.add_argument('--rows', type=int, default=6)
    ap.add_argument('--square-mm', type=float, default=15)
    ap.add_argument('--capture-url', help='Existing live_preview URL; capture unannotated NV12 luma first')
    ap.add_argument('--capture-seconds', type=float, default=90)
    args = ap.parse_args()
    if args.columns < 3 or args.rows < 3 or not 0 < args.square_mm < 1000:
        ap.error('Invalid board geometry')
    args.out.mkdir(parents=True, exist_ok=False)
    if args.capture_url:
        args.images.mkdir(parents=True, exist_ok=False)
        base=args.capture_url.rstrip('/')
        deadline=time.monotonic()+args.capture_seconds
        previous=None
        count=0
        while time.monotonic()<deadline:
            with urllib.request.urlopen(base+'/frame.json',timeout=5) as response:
                meta=json.load(response)
            if (meta.get('width'),meta.get('height'))!=(640,480):
                raise ValueError('Preview is not current 640x480 mode')
            with urllib.request.urlopen(base+'/raw.nv12',timeout=5) as response:
                raw=response.read()
            if len(raw)!=640*480*3//2:
                raise ValueError('Incomplete NV12 capture')
            image=np.frombuffer(raw,np.uint8,count=640*480).reshape(480,640)
            found,points=cv2.findChessboardCornersSB(image,(args.columns,args.rows),
                                                      cv2.CALIB_CB_NORMALIZE_IMAGE)
            if found and (previous is None or np.linalg.norm(points-previous,axis=2).mean()>8):
                cv2.imwrite(str(args.images/f'view-{count:03d}.png'),image)
                previous=points;count+=1
                print(f'Saved view {count}: vary position, tilt and distance',flush=True)
            time.sleep(.5)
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
        found, points = cv2.findChessboardCornersSB(image, (args.columns, args.rows),
                                                  cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not found:
            rejected.append({'path': str(path), 'reason': 'corners not found'}); continue
        corners.append(points); used.append({'path': str(path), 'sha256': digest})
    try:
        report = fit_views(corners, (640, 480), args.columns, args.rows, args.square_mm*.001)
    except ValueError as error:
        report = {'runtime_pinhole_accepted': False, 'error': str(error)}
    report.update(mode=args.mode, used_images=used, rejected_images=rejected, opencv=cv2.__version__)
    if report['runtime_pinhole_accepted']:
        values = report['intrinsics']
        (args.out/f'camera_intrinsics_{args.mode}_640x480').write_text(
            ' '.join(f'{values[key]:.9g}' for key in ('fx','fy','cx','cy'))+'\n')
    (args.out/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    raise SystemExit(0 if report['runtime_pinhole_accepted'] else 2)


if __name__ == '__main__':
    main()
