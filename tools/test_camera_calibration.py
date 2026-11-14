"""Known-camera recovery, held-out fit and rejection of incomplete calibration."""
from contextlib import redirect_stdout
import io
import json
import cv2
import numpy as np
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
from tools.calibrate_camera import check_preview, capture_views, corner_distances, fit_views, main as calibrate_main, prepare_directories


def check_directories():
    with TemporaryDirectory() as directory:
        root = Path(directory)
        images, out = root/'images', root/'result'
        prepare_directories(images, out, capture=True)
        # Retry after a capture failed before saving any data.
        prepare_directories(images, out, capture=True)
        saved = images/'view-000.png'
        saved.write_bytes(b'existing capture')
        try:
            prepare_directories(images, root/'new-result', capture=True)
        except ValueError:
            pass
        else:
            raise AssertionError('Existing capture directory accepted')
        assert saved.read_bytes() == b'existing capture'
        assert not (root/'new-result').exists()
        prepare_directories(images, out, capture=True, resume_capture=True)
        assert saved.read_bytes() == b'existing capture'
        # Recalculation reads saved images, but cannot overwrite old intrinsics.
        prepare_directories(images, out)
        intrinsics = out/'camera_intrinsics_raw10_640x480'
        intrinsics.write_text('previous calibration\n')
        try:
            prepare_directories(images, out)
        except ValueError:
            pass
        else:
            raise AssertionError('Existing calibration directory accepted')
        assert intrinsics.read_text() == 'previous calibration\n'
        try:
            prepare_directories(images, out, capture=True, resume_capture=True)
        except ValueError:
            pass
        else:
            raise AssertionError('Resume overwrote existing calibration')


def check_capture():
    points = np.array([[0, 0], [10, 20]], np.float32)
    assert np.allclose(corner_distances(points, (points+[3, 4]).reshape(-1, 1, 2)), 5)
    assert np.allclose(corner_distances(points.reshape(-1, 1, 2), points), 0)
    try:
        corner_distances(points, points[:1])
    except ValueError:
        pass
    else:
        raise AssertionError('Different corner counts broadcast silently')

    y, x = np.indices((8*30, 10*30))
    board = ((x//30+y//30) % 2*255).astype(np.uint8)

    def frame(offset):
        image = np.full((480, 640), 255, np.uint8)
        image[100:340, offset:offset+300] = board
        return image.tobytes()+bytes(640*480//2)

    def run_capture(images, frames, check_out=None, diagnostic_out=None, check_seconds=0):
        frames_iter = iter(frames)

        def urlopen(url, timeout):
            if url.endswith('/frame.json'):
                return io.BytesIO(json.dumps({'width': 640, 'height': 480}).encode())
            assert url.endswith('/raw.nv12')
            return io.BytesIO(next(frames_iter))

        with patch('tools.calibrate_camera.urllib.request.urlopen', side_effect=urlopen), \
             patch('tools.calibrate_camera.time.monotonic', side_effect=[0]+list(range(len(frames)+1))), \
             patch('tools.calibrate_camera.time.sleep'), redirect_stdout(io.StringIO()):
            if check_out is not None:
                return check_preview('http://preview/', check_out, 9, 7, seconds=check_seconds)
            return capture_views('http://preview/', images, 9, 7, len(frames),
                                 diagnostic_dir=diagnostic_out or images.parent/'result')

    with TemporaryDirectory() as directory:
        root = Path(directory)
        images, out = root/'images', root/'result'
        prepare_directories(images, out, capture=True)
        # Use the installed OpenCV detector on real checkerboard pixels. An
        # unchanged frame is skipped; the moved board must save the second view.
        summary = run_capture(images, [frame(100), frame(100), frame(120)])
        assert (summary['checked_frames'], summary['detected_frames'], summary['saved_views']) == (3, 3, 2)
        assert sorted(p.name for p in images.iterdir()) == ['view-000.png', 'view-001.png']
        saved = {p.name: p.read_bytes() for p in images.iterdir()}
        # Diagnostics are outputs too: a resumed run uses a new result directory.
        resumed_out = root/'result-resume'
        prepare_directories(images, resumed_out, capture=True, resume_capture=True)
        summary = run_capture(images, [frame(120), frame(140)], diagnostic_out=resumed_out)
        assert summary['saved_views'] == 1
        assert sorted(p.name for p in images.iterdir()) == [
            'view-000.png', 'view-001.png', 'view-002.png']
        assert all((images/name).read_bytes() == data for name, data in saved.items())
        assert np.array_equal(cv2.imread(str(images/'view-002.png'), 0),
                              np.frombuffer(frame(140), np.uint8, count=640*480).reshape(480, 640))
        blank = bytes([90])*(640*480)+bytes(640*480//2)
        summary = run_capture(images, [blank, blank])
        assert (summary['checked_frames'], summary['detected_frames'], summary['saved_views']) == (2, 0, 0)
        assert (out/'capture-last.png').is_file()
        assert len(list(images.glob('*.png'))) == 3
        assert all((images/name).read_bytes() == data for name, data in saved.items())
        good_check, bad_check = root/'check-good', root/'check-missing'
        good_check.mkdir(); bad_check.mkdir()
        assert run_capture(images, [frame(100)], check_out=good_check)
        assert not run_capture(images, [blank], check_out=bad_check)
        assert cv2.imread(str(good_check/'preview-check.png')).shape == (480, 640, 3)
        assert cv2.imread(str(bad_check/'preview-check.png')).shape == (480, 640, 3)
        assert not (bad_check/'report.json').exists()
        waiting_check = root/'check-wait'
        waiting_check.mkdir()
        assert run_capture(images, [blank, frame(100)], check_out=waiting_check, check_seconds=2)
        # Exercise the CLI's zero-detection report, not just its capture helper.
        cli_images, cli_out = root/'cli-images', root/'cli-result'
        def blank_preview(url, timeout):
            if url.endswith('/frame.json'):
                return io.BytesIO(json.dumps({'width': 640, 'height': 480}).encode())
            return io.BytesIO(blank)
        with patch('sys.argv', ['calibrate_camera', '--images', str(cli_images),
                               '--out', str(cli_out), '--capture-url', 'http://preview',
                               '--capture-seconds', '1', '--columns', '9', '--rows', '7']), \
             patch('tools.calibrate_camera.urllib.request.urlopen', side_effect=blank_preview), \
             patch('tools.calibrate_camera.time.monotonic', side_effect=[0, 0, 1]), \
             patch('tools.calibrate_camera.time.sleep'), redirect_stdout(io.StringIO()):
            try:
                calibrate_main()
            except SystemExit as error:
                assert error.code == 2
            else:
                raise AssertionError('Zero detections accepted by CLI')
        report = json.loads((cli_out/'report.json').read_text())
        assert report['used_images'] == [] and report['rejected_images'] == []
        assert report['capture']['checked_frames'] == 1
        assert report['capture']['detected_frames'] == report['capture']['saved_views'] == 0
        assert 'No complete 9x7 chessboard' in report['error']
        assert (cli_out/'capture-last.png').is_file()
        assert not list(cli_images.iterdir())


def main():
    check_directories()
    check_capture()
    rng = np.random.default_rng(8137)
    obj = np.zeros((54, 3), np.float32)
    obj[:, :2] = np.mgrid[:9, :6].T.reshape(-1, 2)*.015
    camera = np.array([[420.,0,320],[0,425,240],[0,0,1]])
    corners = []
    for _ in range(35):
        rotation = rng.uniform(-.5,.5,3)
        position = np.array([rng.uniform(-.16,.04),rng.uniform(-.12,.03),rng.uniform(.28,.60)])
        p, _ = cv2.projectPoints(obj,rotation,position,camera,np.zeros(5))
        if p.min() < 5 or p[:,0,0].max()>635 or p[:,0,1].max()>475:
            continue
        corners.append((p+rng.normal(0,.001,p.shape)).astype(np.float32))
    report = fit_views(corners,(640,480))
    assert report['runtime_pinhole_accepted'], report
    for name,value in dict(fx=420,fy=425,cx=320,cy=240).items():
        assert abs(report['intrinsics'][name]-value)<1, report
    assert report['held_out_p95_px']<.05
    # OpenCV may return flattened points even when its input has N x 1 x 2 shape.
    project_points, undistort_points = cv2.projectPoints, cv2.undistortPoints
    with patch('tools.calibrate_camera.cv2.projectPoints',
               side_effect=lambda *a, **kw: (project_points(*a, **kw)[0].reshape(-1, 2), None)), \
         patch('tools.calibrate_camera.cv2.undistortPoints',
               side_effect=lambda *a, **kw: undistort_points(*a, **kw).reshape(-1, 2)):
        flat_report = fit_views([c.reshape(-1, 2) for c in corners], (640, 480))
    assert flat_report['runtime_pinhole_accepted']
    assert abs(flat_report['held_out_p95_px']-report['held_out_p95_px']) < 1e-6
    assert abs(flat_report['max_full_image_undistortion_px']-
               report['max_full_image_undistortion_px']) < 1e-6
    try:
        fit_views(corners[:3],(640,480))
    except ValueError:
        pass
    else:
        raise AssertionError('Insufficient views accepted')
    try:
        fit_views([corners[0]]*20,(640,480))
    except ValueError:
        pass
    else:
        raise AssertionError('Identical poses accepted')
    distorted=[]
    for i in range(len(corners)):
        ok,r,t=cv2.solvePnP(obj,corners[i],camera,np.zeros(5))
        assert ok
        p,_=cv2.projectPoints(obj,r,t,camera,np.array([-.15,.03,0,0,0]))
        distorted.append(p)
    assert not fit_views(distorted,(640,480))['runtime_pinhole_accepted']
    print('PASS: empty-directory retry, consecutive capture/resume, empty-scene diagnostics, '
          'preview preflight, OpenCV point shapes, '
          'saved-data preservation, known-camera recovery, '
          'held-out reprojection, pose diversity and unsupported distortion rejection')


if __name__ == '__main__':
    main()
