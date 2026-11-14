"""Check chessboard centre distance against a known camera and rigid poses."""
import ctypes as c
from unittest.mock import patch

import cv2
import numpy as np

from tools.check_camera_range import measure_chessboard, read_model, summarize
from tools.calibrate_camera import detect_chessboard
from tools.test_camera_distortion import Model
from pathlib import Path


def main():
    # Reproduce the live RAW preview's narrow 0..40 luma range. The fallback
    # must find all 63 corners without changing pixels or their coordinates.
    bright = np.full((480, 640), 230, np.uint8)
    for row in range(8):
        for column in range(10):
            bright[100+row*30:130+row*30, 160+column*30:190+column*30] = 0 if (row+column)%2 else 230
    dark = (bright.astype(float)*40/255).astype(np.uint8)
    original = dark.copy()
    detector = cv2.findChessboardCornersSB
    def fail_raw(image, *args, **kwargs):
        if int(image.max()) <= 40:
            return False, None
        return detector(image, *args, **kwargs)
    with patch('cv2.findChessboardCornersSB', side_effect=fail_raw) as calls:
        found, dark_points = detect_chessboard(dark, 9, 7)
    assert found and calls.call_count == 2
    np.testing.assert_array_equal(dark, original)
    found, bright_points = detect_chessboard(bright, 9, 7)
    assert found
    # A symmetric board can be indexed from either end after brightness changes.
    if np.linalg.norm(dark_points-bright_points[::-1]) < np.linalg.norm(dark_points-bright_points):
        bright_points = bright_points[::-1]
    np.testing.assert_allclose(dark_points, bright_points, atol=.1)
    assert not detect_chessboard(np.full((480, 640), 30, np.uint8), 9, 7)[0]
    model_bytes = (b'DRONE_CAMERA_V1 raw10 640 480 bench\n'
                   b'819.7184 823.4611 289.0905 237.5085\n'
                   b'-.4204185 .2465725 -.0017505 .002185 0\n')
    matrix, distortion = read_model(model_bytes, 'raw10')
    for data in (model_bytes.replace(b'bench', b'accepted'), model_bytes+b'junk',
                 model_bytes.replace(b'819.7184', b'nan')):
        try:
            read_model(data, 'raw10')
        except ValueError:
            pass
        else:
            raise AssertionError('Invalid model accepted')
    objects = np.zeros((63, 3), np.float32)
    objects[:, :2] = np.mgrid[:9, :7].T.reshape(-1, 2)*.02
    for angle in ((0, 0, 0), (.2, -.25, .4), (-.3, .2, -.5)):
        rotation = np.asarray(angle, dtype=float)
        transform = cv2.Rodrigues(rotation)[0]
        for depth in (.3, .5, 1):
            center = np.array([.02, -.01, depth])
            translation = center-transform@np.array([.08, .06, 0])
            corners = cv2.projectPoints(objects, rotation, translation, matrix, distortion)[0]
            with patch('cv2.findChessboardCornersSB', return_value=(True, corners)):
                report, _ = measure_chessboard(np.zeros((480, 640), np.uint8), matrix, distortion)
            assert report['geometry_valid'] and report['reprojection_p95_px'] < .001
            np.testing.assert_allclose(report['center_camera_m'], center, atol=2e-6)
            assert abs(report['range_m']-np.linalg.norm(center)) < 2e-6
    report, _ = measure_chessboard(np.zeros((480, 640), np.uint8), matrix, distortion)
    assert not report['geometry_valid']
    report = summarize([{'geometry_valid': True, 'range_m': .29},
                        {'geometry_valid': True, 'range_m': .31}, {'geometry_valid': False}], .3)
    assert report['valid_samples'] == 2 and abs(report['median_error_percent']) < 1e-10
    assert summarize([], .3)['median_range_m'] is None
    # Compare the actual C inverse to OpenCV's independent forward projector.
    library = Path(__file__).resolve().parents[1]/'onboard/build/native/camera_model_test.so'
    lib = c.CDLL(str(library))
    lib.camera_unproject.argtypes = [c.POINTER(Model), c.c_float, c.c_float, c.POINTER(c.c_float)]
    model = Model(640, 480, matrix[0, 0], matrix[1, 1], matrix[0, 2], matrix[1, 2],
                  (c.c_float*5)(*distortion))
    rays = np.array([[x, y, 1] for x in np.linspace(-.35, .35, 15)
                     for y in np.linspace(-.26, .26, 13)])
    pixels = cv2.projectPoints(rays, np.zeros(3), np.zeros(3), matrix, distortion)[0].reshape(-1, 2)
    for ray, pixel in zip(rays, pixels):
        result = (c.c_float*2)()
        assert lib.camera_unproject(c.byref(model), *pixel, result) == 0
        np.testing.assert_allclose(list(result), ray[:2], atol=3e-7)
    print('Range check PASS: dark-board fallback and unchanged coordinates/pixels, '
          'nine chessboard poses, no-board, summary, 195 OpenCV/C rays')


if __name__ == '__main__':
    main()
