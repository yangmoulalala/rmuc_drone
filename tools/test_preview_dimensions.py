#!/usr/bin/env python3
"""Check preview framing across supported 320 and 640 NV12 payloads."""
import io
import threading
from unittest.mock import Mock, patch
from PIL import Image
from live_preview import (parse_header, run_reader, make_jpeg, first_frame_failure,
                          shadow_pause_allowed)

class Channel:
    def __init__(self, data): self.data=io.BytesIO(data)
    def recv(self, size): return self.data.read(size)

class State:
    running=True
    error=""
    def __init__(self):
        self.frames=[]
        self.condition=threading.Condition()
        self.display_rotation_deg=0
    def publish(self, jpeg, raw_frame, meta):
        image=Image.open(io.BytesIO(jpeg))
        assert image.size==(meta["width"],meta["height"])
        assert len(raw_frame)==meta["frame_bytes"]
        self.frames.append(meta)
        if len(self.frames)==2: self.running=False
    def close(self): self.running=False

def header(number, size):
    return f"FRAME {number} 0 0 0 0 0 0 0 0 0 0 0 {size}\n".encode()

def main():
    disabled = '{"event":"start","pid":123,"mode":"policy","output_enabled":0}\n'
    assert shadow_pause_allowed('runtime_owners=123\n' + disabled)
    assert shadow_pause_allowed('runtime_owners=\n')
    assert not shadow_pause_allowed('')
    assert not shadow_pause_allowed('runtime_owners=456\n' + disabled)
    assert not shadow_pause_allowed('runtime_owners=123 456\n' + disabled)
    assert not shadow_pause_allowed('runtime_owners=123\n')
    assert not shadow_pause_allowed('runtime_owners=123\n' + disabled.replace(':0}', ':1}'))
    ready = 'runtime_owners=123\npid=123\nmode=policy\narmed=0\noverride_active=0\n'
    assert shadow_pause_allowed(ready)
    recoverable = disabled.replace(':0}', ':0,"output_initialization_version":2}')
    assert not shadow_pause_allowed('runtime_owners=123\n' + recoverable)
    assert shadow_pause_allowed(ready + recoverable)
    assert not shadow_pause_allowed(ready.replace('armed=0','armed=1') + recoverable)

    assert not shadow_pause_allowed(ready.replace('armed=0', 'armed=1') + disabled)
    assert not shadow_pause_allowed(ready.replace('override_active=0', 'override_active=1') + disabled)
    print('Shadow camera handoff accepts confirmed disabled output; rejects armed, takeover, unknown and stale owners PASS')
    # EOF may precede SSH exit status. Preserve remote stderr and expose the
    # publisher's startup failure, even when the relay cannot explain its EOF.
    channel = Mock()
    channel.recv_stderr_ready.side_effect = [False, True, False]
    channel.exit_status_ready.side_effect = [False, True]
    channel.recv_stderr.return_value = b'Policy viewer frames are stale\n'
    diagnostic = Mock()
    diagnostic.read.return_value = (
        b'{"event":"output_refused","reason":"required_snapshot_or_rc_readback_missing"}\n')
    client = Mock()
    client.exec_command.return_value = (None, diagnostic, None)
    with patch('live_preview.time.sleep'):
        message = first_frame_failure(client, channel, 'viewer', 'Board camera stream closed')
    assert 'Policy viewer frames are stale' in message
    assert 'required_snapshot_or_rc_readback_missing' in message
    assert 'not active on the board' in message
    diagnostic.channel.close.assert_called_once()
    channel = Mock()
    channel.recv_stderr_ready.return_value = False
    channel.exit_status_ready.return_value = True
    client.exec_command.side_effect = OSError('SSH disconnected')
    assert 'Board camera stream closed' in first_frame_failure(
        client, channel, 'viewer', 'Board camera stream closed')
    client.reset_mock()
    first_frame_failure(client, channel, 'shadow', 'Board camera stream closed')
    client.exec_command.assert_not_called()
    print('Preview startup errors preserve delayed stderr, explain FC refusal and tolerate disconnected diagnostics PASS')
    stream=bytearray()
    for number,(width,height) in enumerate([(320,240),(640,480)],1):
        size=width*height*3//2
        stream.extend(header(number,size));stream.extend(bytes([128])*size)
    state=State();run_reader(Channel(stream),state)
    assert not state.error and [x["number"] for x in state.frames]==[1,2]
    try: parse_header(header(1,123))
    except ValueError: pass
    else: raise AssertionError("unsupported size accepted")
    # Asymmetric pixels catch accidental extra rotation. Annotations must follow
    # the selected display direction, independently of the policy ray adapter.
    for width,height in ((320,240),(640,480)):
        y=bytearray(width*height)
        for row in range(height):
            left,right=(30,70) if row<height//2 else (140,220)
            y[row*width:(row+1)*width]=bytes([left])*(width//2)+bytes([right])*(width//2)
        frame=bytes(y)+bytes([128])*(width*height//2)
        meta=parse_header(header(1,len(frame)))
        for rotation in (0,180):
            meta.update(display_rotation_deg=rotation,valid=0)
            image=Image.open(io.BytesIO(make_jpeg(frame,meta)))
            values=(30,70,140,220) if rotation==0 else (220,140,70,30)
            for point,expected in zip(((20,80),(width-20,80),
                                      (20,height-30),(width-20,height-30)),values):
                assert abs(image.getpixel(point)[0]-expected)<5,(width,rotation,point,image.getpixel(point))
            meta.update(valid=1,x0=80,y0=130,x1=120,y1=170,cx=100.,cy=150.)
            image=Image.open(io.BytesIO(make_jpeg(frame,meta)))
            center=(100,150) if rotation==0 else (width-1-100,height-1-150)
            red,green,blue=image.getpixel(center)
            assert green>red+40 and green>blue+40
    print("Preview 320/640 framing, JPEG dimensions and unsupported size rejection PASS")
    print("Viewer pixels and detection annotations follow both 0/180 display settings PASS")

if __name__=="__main__": main()
