#!/usr/bin/env python3
"""Check preview framing across supported 320 and 640 NV12 payloads."""
import io
import threading
from PIL import Image
from live_preview import parse_header, run_reader, make_jpeg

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
