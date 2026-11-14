"""Measured mount/sensor -> canonical observation -> C body-ray consistency."""
import ctypes
import math
from pathlib import Path
import re
import subprocess
import tempfile

import cv2
import numpy as np
import torch

from sim.camera import project, rotation_matrices, sensor_pixels, lamp_range_from_corners
from sim.params import load


def main():
    root = Path(__file__).resolve().parents[1]
    p = load(root/'cfg/hardware-current.json')
    assert p.cam.tilt_deg == 14 and p.body.mass == .110
    assert (p.cam.offset_x, p.cam.offset_z) == (.025, .020)
    assert (p.body.prop_dia, p.body.thickness, p.body.collision_box_side) == (.045, .065, .110)
    header = (root/'onboard/hardware_config.h').read_text()
    for name, value in [('CAMERA_TILT_DEG', p.cam.tilt_deg),
                        ('CAMERA_TILT_SIN', math.sin(math.radians(p.cam.tilt_deg))),
                        ('CAMERA_TILT_COS', math.cos(math.radians(p.cam.tilt_deg))),
                        ('HARDWARE_MASS_KG', p.body.mass),
                        ('CAMERA_OFFSET_X_M', p.cam.offset_x),
                        ('CAMERA_OFFSET_Z_M', p.cam.offset_z)]:
        c_value = float(re.search(r'#define '+name+r' ([0-9.]+)f', header)[1])
        assert abs(c_value-value) < 1e-9, name
    model = (root/'artifacts/hardware-calibration/bench-model-20261114/camera_model_raw10_640x480')
    if model.exists():
        lines = model.read_text().splitlines()
        np.testing.assert_allclose([p.cam.fx,p.cam.fy,p.cam.cx,p.cam.cy],
                                   np.fromstring(lines[1], sep=' '), atol=1e-9, rtol=0)
        np.testing.assert_array_equal(p.cam.distortion, np.fromstring(lines[2], sep=' '))
    assert (p.cam.target_width,p.cam.target_height,p.cam.lamp_length)==(.135,.125,.056)
    # Old experiment configs remain explicit and reproducible.
    assert load(root/'cfg/hardware-109g-raw640-70fps.json').cam.tilt_deg == 12
    assert load(root/'cfg/tuned.json').cam.tilt_deg == 12
    R = rotation_matrices(14, 'cpu', torch.float64)
    torch.testing.assert_close(R.T@R, torch.eye(3, dtype=torch.float64))
    torch.testing.assert_close(R[:,2], torch.tensor([math.cos(math.radians(14)),0.,
                                                    math.sin(math.radians(14))], dtype=torch.float64))
    gen = np.random.default_rng(20261114)
    xc = np.column_stack([gen.uniform(-.35,.35,256), gen.uniform(-.24,.24,256), np.ones(256)])
    xc *= gen.uniform(.3,15,(256,1))
    offset = torch.tensor([p.cam.offset_x,0.,p.cam.offset_z], dtype=torch.float64)
    xb = torch.from_numpy(xc)@R.T
    pts = (xb+offset)[None]
    u,v,z = project(torch.zeros(1,3,dtype=torch.float64),
                    torch.tensor([[1.,0.,0.,0.]],dtype=torch.float64), pts, p.cam, R)
    us,vs = sensor_pixels(u,v,p.cam)
    K = np.array([[p.cam.fx,0,p.cam.cx],[0,p.cam.fy,p.cam.cy],[0,0,1]])
    expected,_ = cv2.projectPoints(xc, np.zeros(3), np.zeros(3), K, np.array(p.cam.distortion))
    np.testing.assert_allclose(np.stack([us.numpy()[0],vs.numpy()[0]],-1),
                               expected.reshape(-1,2), atol=1e-9, rtol=0)
    # Reproduce the runtime's two 56 mm vertical lamp spans. The full board
    # dimensions and the traversable opening are separate geometries.
    distances=torch.tensor([.5,1.,2.5,10.],dtype=torch.float64)
    hx,hy=p.cam.target_width/2,p.cam.lamp_length/2
    lamps=torch.stack([torch.tensor([hx,-hy,0.],dtype=torch.float64),
                       torch.tensor([hx,hy,0.],dtype=torch.float64),
                       torch.tensor([-hx,hy,0.],dtype=torch.float64),
                       torch.tensor([-hx,-hy,0.],dtype=torch.float64)])
    lamps=lamps[None].repeat(len(distances),1,1)
    lamps[:,:,2]=distances[:,None]
    lu=p.cam.fx*lamps[:,:,0]/lamps[:,:,2]+p.cam.cx
    lv=p.cam.fy*lamps[:,:,1]/lamps[:,:,2]+p.cam.cy
    predicted=lamp_range_from_corners(lu,lv,p.cam)
    torch.testing.assert_close(predicted,distances,atol=1e-12,rtol=0)
    uv = np.stack([(u.numpy()[0]-p.cam.cx)/(p.cam.fx*.8540813798),
                   -(v.numpy()[0]-p.cam.cy)/(p.cam.fy*.4804207761)],-1).astype('float32')
    class State(ctypes.Structure):
        _fields_ = [('initialized',ctypes.c_int),('uv',ctypes.c_float*2),
                    ('logr',ctypes.c_float),('have',ctypes.c_int),
                    ('o',ctypes.c_float*3),('odot',ctypes.c_float*3),
                    ('actions',ctypes.c_float*16),('age',ctypes.c_float)]
    with tempfile.TemporaryDirectory() as tmp:
        lib = Path(tmp)/'obs.so'
        subprocess.run(['cc','-shared','-fPIC','-O2',str(root/'onboard/obs.c'),'-lm','-o',str(lib)],check=True)
        c = ctypes.CDLL(str(lib))
        ptr=ctypes.c_void_p
        c.obs_reset.argtypes=[ptr,ctypes.c_float,ctypes.c_float]
        c.obs_frame.argtypes=[ptr,ptr,ptr,ptr,ctypes.c_int,ctypes.c_int,ctypes.c_float,
                              ctypes.c_float,ptr,ctypes.c_float,ctypes.c_float,ptr]
        zero=np.zeros(3,np.float32)
        for i in range(len(xc)):
            state=State();out=np.empty(42,np.float32)
            c.obs_reset(ctypes.byref(state),p.body.mass,p.body.max_thrust)
            c.obs_frame(ctypes.byref(state),zero.ctypes.data,zero.ctypes.data,uv[i].ctypes.data,
                        1,0,float(np.linalg.norm(xc[i])),1.,zero.ctypes.data,1.,1/30,out.ctypes.data)
            np.testing.assert_allclose(out[35:38],xb[i].numpy(),atol=7e-6,rtol=2e-6)
    print('PASS: 14 deg/110 g metadata, measured offsets, calibrated RAW projection vs OpenCV, '
          '256 optical rays -> C body observations, historical 12 deg configs preserved')


if __name__ == '__main__':
    main()
