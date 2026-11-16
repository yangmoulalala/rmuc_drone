#!/usr/bin/env python3
"""Show the RV1103 camera and its detector result in a local MJPEG page."""

import argparse
import io
import json
import math
import platform
import signal
import socket
import sys
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import paramiko
from PIL import Image, ImageDraw, ImageFont


WIDTH = 640
HEIGHT = 480
FRAME_BYTES = WIDTH * HEIGHT * 3 // 2


class PreviewState:
    def __init__(self, display_rotation_deg=0):
        self.condition = threading.Condition()
        self.jpeg = None
        self.sequence = 0
        self.running = True
        self.error = ""
        self.last_frame = 0.0
        self.raw_frame = None
        self.meta = None
        self.display_rotation_deg = display_rotation_deg

    def publish(self, jpeg, raw_frame=None, meta=None):
        with self.condition:
            self.jpeg = jpeg
            self.raw_frame = raw_frame
            self.meta = meta
            self.sequence += 1
            self.last_frame = time.monotonic()
            self.condition.notify_all()

    def close(self):
        with self.condition:
            self.running = False
            self.condition.notify_all()


def nv12_to_rgb(frame, width=WIDTH, height=HEIGHT):
    y = np.frombuffer(frame, dtype=np.uint8, count=width * height).reshape(height, width)
    uv = np.frombuffer(frame, dtype=np.uint8, offset=width * height).reshape(height // 2, width)
    u = uv[:, 0::2].repeat(2, axis=0).repeat(2, axis=1).astype(np.float32) - 128.0
    v = uv[:, 1::2].repeat(2, axis=0).repeat(2, axis=1).astype(np.float32) - 128.0
    yf = y.astype(np.float32)
    r = yf + 1.402 * v
    g = yf - 0.344136 * u - 0.714136 * v
    b = yf + 1.772 * u
    return np.clip(np.stack((r, g, b), axis=2), 0, 255).astype(np.uint8)


def parse_header(line):
    fields = line.decode("ascii").strip().split()
    if len(fields) not in (14, 28, 53) or fields[0] != "FRAME":
        raise ValueError("invalid frame header")
    frame_bytes = int(fields[13])
    dimensions = {320 * 240 * 3 // 2: (320, 240),
                  640 * 480 * 3 // 2: (640, 480)}
    if frame_bytes not in dimensions:
        raise ValueError("unsupported frame dimensions")
    width, height = dimensions[frame_bytes]
    meta = {
        "width": width, "height": height, "frame_bytes": frame_bytes,
        "number": int(fields[1]),
        "valid": int(fields[2]),
        "x0": int(fields[3]), "y0": int(fields[4]),
        "x1": int(fields[5]), "y1": int(fields[6]),
        "cx": float(fields[7]), "cy": float(fields[8]),
        "area": int(fields[9]), "fill": float(fields[10]),
        "yellow": float(fields[11]), "contrast": float(fields[12]),
    }
    meta["lamp_pair"] = len(fields) >= 28 and int(fields[14]) == 1
    meta["lamp_length"] = float(fields[15]) if len(fields) >= 28 else 0
    meta["lamp_boxes"] = list(map(int, fields[20:28])) if len(fields) >= 28 else []
    meta["lamp_quads"] = []
    meta["board_quad"] = []
    if len(fields) == 53:
        if fields[28] != 'GEOM2':
            raise ValueError('unsupported camera geometry')
        meta['lamp_quads'] = list(map(float, fields[29:45]))
        meta['board_quad'] = list(map(float, fields[45:53]))
    return meta


def read_exact(channel, size):
    chunks = []
    remaining = size
    while remaining:
        chunk = channel.recv(remaining)
        if not chunk:
            return None
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def make_jpeg(frame, meta):
    width, height = meta.get("width", WIDTH), meta.get("height", HEIGHT)
    rgb = nv12_to_rgb(frame, width, height)
    rotation = meta.get('display_rotation_deg', 0)
    if rotation not in (0, 180):
        raise ValueError('unsupported display rotation')
    def point(x, y):
        return (width-1-x, height-1-y) if rotation == 180 else (x, y)
    def box(a, b, c, d):
        return (*point(c, d), *point(a, b)) if rotation == 180 else (a, b, c, d)
    image = Image.fromarray(np.rot90(rgb, 2) if rotation == 180 else rgb, "RGB")
    draw = ImageDraw.Draw(image)
    if meta["valid"]:
        x0, y0, x1, y1 = box(meta['x0'], meta['y0'], meta['x1'], meta['y1'])
        def polygon(coords, colour, stroke_width):
            points = [point(coords[k], coords[k+1])
                      for k in range(0, len(coords), 2)]
            draw.line(points+[points[0]],fill=colour,width=stroke_width)
        if meta.get('board_quad') and meta.get('lamp_pair'):
            polygon(meta['board_quad'],(255,40,40),2)
        else:
            draw.rectangle((x0, y0, x1, y1), outline=(255, 40, 40), width=2)
        cx, cy = point(meta['cx'], meta['cy'])
        draw.ellipse((cx - 4, cy - 4, cx + 4, cy + 4), fill=(40, 255, 80))
        if meta.get("lamp_pair"):
            if meta.get('lamp_quads'):
                for k in (0,8):
                    polygon(meta['lamp_quads'][k:k+8],(80,220,255),1)
            else:
                for k in (0, 4):
                    a,b,c,d = meta["lamp_boxes"][k:k+4]
                    draw.rectangle(box(a,b,c,d),
                                   outline=(80,220,255),width=1)
    label = (f"frame {meta['number']}  {'TARGET' if meta['valid'] else 'no target'}\n"
             f"area {meta['area']}  fill {meta['fill']:.2f}\n"
             + (f"LED pair  {meta['lamp_length']:.1f}px  56mm reference"
              if meta.get('lamp_pair') else
              f"yellow {meta['yellow']:.2f}  contrast {meta['contrast']:.1f}"))
    if meta.get('board_quad') and meta.get('lamp_pair'):
        q=meta['board_quad']
        angle=math.degrees(math.atan2(q[3]-q[1],q[2]-q[0]))
        angle=(angle+90)%180-90
        label+=f"\nBoard outline (estimated)  angle {angle:.1f} deg"
    draw.rectangle((5, 5, 255, 61 if meta.get('board_quad') else 48), fill=(0, 0, 0))
    draw.multiline_text((9, 8), label, fill=(255, 255, 255), spacing=1)
    output = io.BytesIO()
    image.save(output, format="JPEG", quality=82, optimize=True)
    return output.getvalue()


def run_reader(channel, state):
    try:
        while state.running:
            line = bytearray()
            while not line.endswith(b"\n"):
                chunk = channel.recv(1)
                if not chunk:
                    raise OSError("Board camera stream closed")
                line.extend(chunk)
                if len(line) > 1024:
                    raise ValueError("oversized frame header")
            if not line.startswith(b"FRAME "):
                continue
            meta = parse_header(line)
            frame = read_exact(channel, meta["frame_bytes"])
            if frame is None:
                raise OSError("Incomplete camera frame")
            with state.condition:
                meta['display_rotation_deg'] = state.display_rotation_deg
            state.publish(make_jpeg(frame, meta), frame, meta)
    except Exception as exc:
        state.error = str(exc)
        print(f"preview reader stopped: {exc}", file=sys.stderr)
    finally:
        state.close()


class Handler(BaseHTTPRequestHandler):
    state = None

    def log_message(self, fmt, *args):
        return

    def do_POST(self):
        if self.path != '/rotate':
            self.send_error(404)
            return
        # Display only: never change camera, policy or UART configuration.
        with self.state.condition:
            self.state.display_rotation_deg = 180-self.state.display_rotation_deg
        self.send_response(204)
        self.end_headers()

    def do_GET(self):
        if self.path in ('/raw.nv12','/frame.json'):
            with self.state.condition:
                body = self.state.raw_frame if self.path=='/raw.nv12' else json.dumps(self.state.meta).encode()
            if not body:
                self.send_error(503,'No camera frame')
                return
            self.send_response(200)
            self.send_header('Content-Type','application/octet-stream' if self.path=='/raw.nv12' else 'application/json')
            self.send_header('Content-Length',str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path == "/status":
            body = json.dumps({"frames": self.state.sequence,
                               "running": self.state.running,
                               "error": self.state.error,
                               "display_rotation_deg": self.state.display_rotation_deg,
                               "age": round(time.monotonic()-self.state.last_frame, 1)}).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path == "/snapshot.jpg":
            if not self.state.jpeg:
                self.send_error(503, "No camera frame")
                return
            body = self.state.jpeg
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path == "/":
            body = (b"<!doctype html><meta charset=utf-8><title>RV1103 preview</title>"
                    b"<style>body{margin:0;background:#202124;color:#ddd;font:14px sans-serif}"
                    b"img{display:block;width:min(960px,100vw);height:auto;margin:auto}</style>"
                    b"<p><button id='rotate' onclick=\"fetch('/rotate',{method:'POST'})\">Rotate 180&deg;</button> "
                    b"<span id='status'>Connecting camera...</span></p><img id='video' src='/mjpeg'>"
                    b"<script>setInterval(async()=>{try{let s=await(await fetch('/status')).json();"
                    b"document.getElementById('status').textContent=s.error||"
                    b"('Frames: '+s.frames+' | Last frame: '+s.age+'s ago | View rotation: '+s.display_rotation_deg+'deg');"
                    b"}catch(e){}},1000);</script>")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path != "/mjpeg":
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Cache-Control", "no-cache, private")
        self.send_header("Pragma", "no-cache")
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        sequence = 0
        try:
            while self.state.running:
                with self.state.condition:
                    self.state.condition.wait_for(
                        lambda: not self.state.running or self.state.sequence != sequence,
                        timeout=5.0)
                    if not self.state.jpeg:
                        continue
                    sequence = self.state.sequence
                    jpeg = self.state.jpeg
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                self.wfile.write(f"Content-Length: {len(jpeg)}\r\n\r\n".encode())
                self.wfile.write(jpeg)
                self.wfile.write(b"\r\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            return


def remote_running(client):
    _, stdout, _ = client.exec_command("test -f /run/drone-policy-supervisor.pid && kill -0 $(cat /run/drone-policy-supervisor.pid) 2>/dev/null")
    return stdout.channel.recv_exit_status() == 0


def preview_addresses(port):
    addresses = [("local", f"http://127.0.0.1:{port}/")]
    if "microsoft" in platform.release().lower():
        try:
            # UDP connect selects the default route without sending a packet.
            # Windows can reach this address even if WSL localhost forwarding fails.
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                probe.connect(("192.0.2.1", 9))
                address = probe.getsockname()[0]
            addresses.insert(0, ("Windows / WSL", f"http://{address}:{port}/"))
        except OSError:
            pass
    return addresses


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="172.32.0.93")
    parser.add_argument("--user", default="root")
    parser.add_argument("--password", default="luckfox")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--every", type=int, default=4,
                        help="send every Nth camera frame (default: 4)")
    parser.add_argument('--rotation', type=int, choices=(0, 180), default=0,
                        help='initial display rotation only (default: 0; webpage button toggles 180 degrees)')
    args = parser.parse_args()
    if args.every < 1:
        parser.error("--every must be positive")

    state = PreviewState(args.rotation)
    Handler.state = state
    addresses = preview_addresses(args.port)
    # Bind first: a second launch must not stop the working camera/policy.
    try:
        server = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    except OSError as exc:
        parser.exit(1, f"Port {args.port} is occupied. Open {addresses[0][1]} "
                    f"or choose --port {args.port + 1}. ({exc})\n")
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    policy_was_running = False
    remote_pid = "/run/drone-preview-" + uuid.uuid4().hex + ".pid"
    stdout = None
    def stop_signal(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop_signal)
    try:
        client.connect(args.host, username=args.user, password=args.password,
                       timeout=8, banner_timeout=8, auth_timeout=8,
                       allow_agent=False, look_for_keys=False)
        policy_was_running = remote_running(client)
        if policy_was_running:
            client.exec_command("/oem/drone/stop_policy.sh")[1].channel.recv_exit_status()
        command = (f"/oem/drone/run_preview.sh {args.every} {remote_pid}")
        _, stdout, stderr = client.exec_command(command)
        stdout.channel.settimeout(12)
        reader = threading.Thread(target=run_reader, args=(stdout.channel, state), daemon=True)
        reader.start()
        with state.condition:
            state.condition.wait_for(lambda: state.jpeg is not None or not state.running, timeout=15)
        if state.jpeg is None:
            details = stderr.read().decode(errors="replace") if stdout.channel.exit_status_ready() else ""
            raise RuntimeError("No first camera frame. " + state.error + " " + details)
        for label, url in addresses:
            print(f"Preview ({label}): {url}", flush=True)
        print("First frame received. Ctrl-C stops preview and restores previous policy state.", flush=True)
        server.timeout = 0.5
        while state.running:
            server.handle_request()
        if state.error:
            raise RuntimeError(state.error)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print(f"Preview failed: {exc}", file=sys.stderr, flush=True)
        return 1
    finally:
        state.close()
        server.server_close()
        try:
            command = (f"if [ -f {remote_pid} ]; then kill -TERM $(cat {remote_pid}); fi; "
                       f"i=0; while [ -f {remote_pid} ] && [ $i -lt 50 ]; do "
                       "i=$((i + 1)); sleep 0.1; done")
            client.exec_command(command)[1].channel.recv_exit_status()
            if stdout:
                stdout.channel.close()
            if policy_was_running:
                client.exec_command("/oem/drone/start_policy.sh")[1].channel.recv_exit_status()
        except Exception as exc:
            print(f"Remote cleanup failed: {exc}", file=sys.stderr)
        client.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
