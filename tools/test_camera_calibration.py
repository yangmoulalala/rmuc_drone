"""Known-camera recovery, held-out fit and rejection of incomplete calibration."""
import cv2
import numpy as np
from tools.calibrate_camera import fit_views


def main():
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
    print('PASS: known-camera recovery, held-out reprojection, pose diversity and unsupported distortion rejection')


if __name__ == '__main__':
    main()
