"""Validate coherent metadata/images, slow-reader isolation and reconnects."""
import ctypes as c
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time
import numpy as np

from tools.live_preview import parse_header, make_jpeg
from tools.test_camera_distortion import Detection


class Publisher(c.Structure):
    _fields_ = [('fd', c.c_int), ('shared', c.c_void_p)]


def main():
    root = Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory() as temporary:
        library = Path(temporary)/'viewer.so'
        subprocess.run(['cc', '-shared', '-fPIC', '-O2', '-Wall', '-Wextra', '-Werror',
                        str(root/'onboard/viewer_ipc.c'), '-o', str(library)], check=True)
        lib = c.CDLL(str(library))
        lib.viewer_publisher_open.argtypes = [c.POINTER(Publisher), c.c_char_p]
        lib.viewer_publisher_close.argtypes = [c.POINTER(Publisher)]
        lib.viewer_publish.argtypes = [c.POINTER(Publisher), c.c_void_p, c.c_uint, c.POINTER(Detection), c.c_char_p]
        publisher = Publisher()
        path = Path(temporary)/'latest.shm'
        assert lib.viewer_publisher_open(c.byref(publisher), str(path).encode()) == 0
        data = c.create_string_buffer(640*480*3//2)
        detection = Detection(valid=1,x0=100,y0=80,x1=200,y1=180,cx=150,cy=130,area=10000)
        command = [str(root/'onboard/build/native/viewer_stream'), str(path), '1']
        relay = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        errors, frames = [], []

        def reader():
            try:
                while True:
                    header = relay.stdout.readline()
                    if not header:
                        break
                    meta = parse_header(header)
                    frame = relay.stdout.read(meta['frame_bytes'])
                    assert len(frame) == meta['frame_bytes']
                    assert frame.count(meta['number'] % 256) == len(frame)
                    assert meta['debug']['number'] == meta['number']
                    assert (meta['width'],meta['height'],meta['cx'],meta['cy'],meta['area'])==(320,240,75.,65.,2500)
                    frames.append(meta['number'])
            except BaseException as exc:
                errors.append(exc)

        thread = threading.Thread(target=reader, daemon=True)
        thread.start()
        try:
            for number in range(1, 51):
                c.memset(data, number % 256, len(data))
                lib.viewer_publish(c.byref(publisher), data, number, c.byref(detection),
                                   json.dumps({'number': number}).encode())
                time.sleep(.006)
            assert len(frames) >= 2 and not errors, (frames, errors)
            relay.send_signal(signal.SIGSTOP)
            started = time.monotonic()
            for number in range(51, 251):
                c.memset(data, number % 256, len(data))
                lib.viewer_publish(c.byref(publisher), data, number, c.byref(detection),
                                   json.dumps({'number': number}).encode())
            assert time.monotonic()-started < 1.0
            relay.send_signal(signal.SIGCONT)
            time.sleep(.1)
            assert not errors, errors
        finally:
            relay.kill(); relay.wait(timeout=3); thread.join(timeout=3)
        # A fresh read-only consumer can receive the latest frame immediately;
        # the publisher remains the same and no camera lifecycle is involved.
        relay = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        try:
            meta = parse_header(relay.stdout.readline())
            assert meta['number'] == 250
            assert len(relay.stdout.read(meta['frame_bytes'])) == meta['frame_bytes']
            pixels=np.frombuffer(data,dtype=np.uint8)
            y=pixels[:640*480].reshape(480,640)
            uv=pixels[640*480:].reshape(240,320,2)
            y[:]=(np.indices(y.shape).sum(0)%256).astype(np.uint8)
            uv[:,:,0]=(np.indices(uv.shape[:2])[0]%256).astype(np.uint8)
            uv[:,:,1]=(np.indices(uv.shape[:2])[1]%256).astype(np.uint8)
            def reduce(image):
                return ((image[::2,::2].astype(np.uint16)+image[1::2,::2]+image[::2,1::2]+image[1::2,1::2]+2)//4).astype(np.uint8)
            expected=reduce(y).tobytes()+reduce(uv).tobytes()
            lib.viewer_publish(c.byref(publisher),data,251,c.byref(detection),b'{"number":251}')
            meta=parse_header(relay.stdout.readline())
            assert meta['number']==251
            assert relay.stdout.read(meta['frame_bytes'])==expected
        finally:
            relay.kill(); relay.wait(timeout=3)
        relay=subprocess.Popen(command+['full'],stdout=subprocess.PIPE,stderr=subprocess.PIPE)
        try:
            meta=parse_header(relay.stdout.readline())
            assert (meta['width'],meta['height'],meta['cx'])==(640,480,150.)
            assert relay.stdout.read(meta['frame_bytes'])==data.raw
        finally:
            relay.kill();relay.wait(timeout=3)
            lib.viewer_publisher_close(c.byref(publisher))
    print('Viewer IPC PASS: coherent same-frame metadata/pixels, stalled reader cannot block publisher, reconnect reads latest frame')


if __name__ == '__main__':
    main()
