#!/usr/bin/env python3
"""Check preview framing across supported 320 and 640 NV12 payloads."""
import io
from PIL import Image
from live_preview import parse_header, run_reader

class Channel:
    def __init__(self, data): self.data=io.BytesIO(data)
    def recv(self, size): return self.data.read(size)

class State:
    running=True
    error=""
    def __init__(self): self.frames=[]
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
    print("Preview 320/640 framing, JPEG dimensions and unsupported size rejection PASS")

if __name__=="__main__": main()
