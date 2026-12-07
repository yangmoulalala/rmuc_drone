#!/usr/bin/env python3
"""View the running policy's shared camera and same-frame diagnostics over MJPEG."""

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


WIDTH = 800
HEIGHT = 424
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
    geometry, separator, debug = line.decode("ascii").strip().partition(" DEBUG1 ")
    fields = geometry.split()
    if len(fields) not in (14, 28, 53) or fields[0] != "FRAME":
        raise ValueError("invalid frame header")
    frame_bytes = int(fields[13])
    dimensions = {320 * 240 * 3 // 2: (320, 240),
                  640 * 480 * 3 // 2: (640, 480),
                  400 * 212 * 3 // 2: (400, 212),
                  800 * 424 * 3 // 2: (800, 424),
                  576 * 160 * 3 // 2: (576, 160),
                  1152 * 320 * 3 // 2: (1152, 320)}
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
    meta["point_only"] = len(fields) >= 28 and int(fields[14]) == 2
    meta["lamp_length"] = float(fields[15]) if len(fields) >= 28 else 0
    meta["lamp_boxes"] = list(map(int, fields[20:28])) if len(fields) >= 28 else []
    meta["lamp_quads"] = []
    meta["board_quad"] = []
    if len(fields) == 53:
        if fields[28] != 'GEOM2':
            raise ValueError('unsupported camera geometry')
        meta['lamp_quads'] = list(map(float, fields[29:45]))
        meta['board_quad'] = list(map(float, fields[45:53]))
    if separator:
        meta['debug'] = json.loads(debug)
        if not isinstance(meta['debug'], dict):
            raise ValueError('invalid viewer debug metadata')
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
    if meta.get('debug') and width == 320:
        # Transport a thumbnail, draw readable diagnostics at VGA on the PC.
        # /raw.nv12 and /frame.json still describe the true 320-pixel payload.
        rgb = rgb.repeat(2, axis=0).repeat(2, axis=1)
        meta = dict(meta)
        for key in ('x0', 'y0', 'x1', 'y1', 'cx', 'cy', 'lamp_length'):
            meta[key] *= 2
        for key in ('lamp_boxes', 'lamp_quads', 'board_quad'):
            meta[key] = [value*2 for value in meta.get(key, [])]
        meta['area'] *= 4
        width, height = width*2, height*2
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
        elif not meta.get('point_only'):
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
              if meta.get('lamp_pair') else 'Target centre only | coarse range'
              if meta.get('point_only') else
              f"yellow {meta['yellow']:.2f}  contrast {meta['contrast']:.1f}"))
    if meta.get('board_quad') and meta.get('lamp_pair'):
        q=meta['board_quad']
        angle=math.degrees(math.atan2(q[3]-q[1],q[2]-q[0]))
        angle=(angle+90)%180-90
        label+=f"\nBoard outline (estimated)  angle {angle:.1f} deg"
    draw.rectangle((5, 5, 255, 61 if meta.get('board_quad') else 48), fill=(0, 0, 0))
    draw.multiline_text((9, 8), label, fill=(255, 255, 255), spacing=1)
    debug = meta.get('debug')
    if debug:
        try:
            font = ImageFont.truetype('DejaVuSansMono.ttf', 6 if width <= 320 else 12)
        except OSError:
            font = ImageFont.load_default()
        control = debug['control_state']
        colour = ((70, 235, 140) if control in ('policy_active', 'position_hold') else
                  (255, 200, 60) if control in ('policy_coasting', 'target_recovery',
                                                'position_hold_flow_grace', 'position_hold_altitude_only',
                                                'position_hold_inertial_height') else (255, 110, 100))
        uv, raw_uv = debug['uv'], debug['sensor_uv']
        raw_xy = debug.get('sensor_xy', [meta['cx'], meta['cy']])
        view_x, view_y = point(meta['cx'], meta['cy'])
        position = (f"RAW xy {raw_xy[0]:.1f},{raw_xy[1]:.1f} | VIEW xy {view_x:.1f},{view_y:.1f}"
                    if meta['valid'] else "RAW / VIEW xy unavailable")
        ray = f"Policy uv {uv[0]:+.3f},{uv[1]:+.3f} | RAW uv {raw_uv[0]:+.3f},{raw_uv[1]:+.3f}" if meta['valid'] else 'Policy / RAW uv unavailable'
        distance = f"{debug['range_m']:.3f}m" if debug['geometry_valid'] else '--'
        if meta.get('point_only') and debug['geometry_valid']:
            distance += ' (coarse width estimate)'
        lines = [
            f"{debug['mode'].upper()} | {control} | ARM {debug['armed']} TAKEOVER {debug['override']} FS {debug['failsafe']} ANGLE {debug['angle']}",
            f"Target {meta['valid']} geom {debug['geometry_valid']} | loss {debug['loss_ms']}ms / {debug['grace_ms']}ms | recover {debug['coasting']}",
            position + f" | sensor {debug['sensor_roll_deg']} view {rotation}deg",
            ray + ' | range ' + distance,
            'Sent R/P/T/Y   ' + ' / '.join(map(str, debug['sent_rc'])) + f" | {debug['battery']:.2f}V",
            'Plan R/P/Y/T   ' + ' / '.join(map(str, debug['proposal_rc'])) + f" | valid {debug['proposal_valid']}",
            f"Att R/P/Y {debug['att'][0]:+.1f}/{debug['att'][1]:+.1f}/{debug['att'][2]:+.1f} | {debug['fps']:.1f} camera fps | age {debug['capture_age_ms']:.1f}ms",
            f"MSP att/gyro {debug['attitude_age_ms']}/{debug['gyro_age_ms']}ms | TX {debug['rc_tx_count']} ACK {debug['rc_ack_count']} ERR {debug['rc_tx_errors']}",
        ]
        if 'safety_limited' in debug:
            lines.append(f"Limit {debug['safety_limited']} latch {debug['loss_latched']} | FC snapshot {debug['snapshot_active']} #{debug['snapshot_count']}")
        if debug.get('mtf_open') is not None and 'position_hold' in debug:
            ph = debug['position_hold']
            hz = debug.get('hold_z', [0.0, 0.0, 0.0])
            lines.append(f"MTF {debug.get('mtf_distance_m', 0.0):.2f}m q{debug.get('mtf_quality', 0)} | "
                         f"Hold z {hz[1]:.2f}/{hz[0]:.2f}m vz {hz[2]:+.2f} xy {ph[2]:+.2f},{ph[3]:+.2f} ({debug.get('hold_reason', 'none')})")
        spacing = 9 if width <= 320 else 16
        panel_height = len(lines)*spacing+8
        top = max(70, height-panel_height)
        panel = ImageDraw.Draw(image, 'RGBA')
        panel.rectangle((0, top, width, height), fill=(0, 0, 0, 190))
        for i, text in enumerate(lines):
            panel.text((4, top+4+i*spacing), text, font=font, fill=(*colour, 255) if i == 0 else (240, 244, 248, 255))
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
                if len(line) > 4096:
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
        # Display only. Never send camera, UART or policy commands from this UI.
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
            with self.state.condition:
                debug = (self.state.meta or {}).get('debug', {})
            body = json.dumps({"frames": self.state.sequence,
                               "running": self.state.running,
                               "error": self.state.error,
                               "display_rotation_deg": self.state.display_rotation_deg,
                               "debug": debug,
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
                    b"let stale=s.age>1||!s.running;"
                    b"document.getElementById('video').style.opacity=stale?'0.45':'1';"
                    b"document.getElementById('status').style.color=stale?'#ff7777':'#ddd';"
                    b"document.getElementById('status').textContent=(stale?'STALE | ':'')+(s.error||"
                    b"('Frames: '+s.frames+' | Last frame: '+s.age+'s ago | View rotation: '+s.display_rotation_deg+'deg | '+(s.debug.mode||'shadow')+' | '+(s.debug.control_state||'')));"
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


def remote_running(client, timeout=4.0):
    chan = None
    try:
        _, stdout, _ = client.exec_command(
            "test -f /run/drone-policy-supervisor.pid && kill -0 $(cat /run/drone-policy-supervisor.pid) 2>/dev/null",
            timeout=timeout,
        )
        chan = stdout.channel
        chan.settimeout(timeout)
        deadline = time.monotonic() + timeout
        while not chan.exit_status_ready():
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.02)
        return chan.recv_exit_status() == 0
    except (OSError, paramiko.SSHException, TimeoutError):
        return False
    finally:
        if chan is not None:
            try:
                chan.close()
            except Exception:
                pass


def shadow_pause_allowed(text):
    """Allow camera handoff from an idle or proven non-output runtime only."""
    status, starts = {}, {}
    for line in text.splitlines():
        if line.startswith('{'):
            try:
                event = json.loads(line)
                if event.get('event') == 'start':
                    starts[str(event.get('pid'))] = event
            except (ValueError, AttributeError):
                continue
        elif '=' in line:
            key, value = line.split('=', 1)
            status[key] = value
    if 'runtime_owners' not in status:
        return False
    owners = status['runtime_owners'].split()
    if not owners:
        return True
    if len(owners) != 1:
        return False
    pid = owners[0]
    if status.get('pid') == pid:
        return (status.get('mode') == 'policy' and status.get('armed') == '0'
                and status.get('override_active') == '0')
    # Old runtimes exit before writing status when FC readback is missing.
    # Only the current process's own start record proves RC output was disabled;
    # another process's old log must never authorize stopping an active runtime.
    # Recoverable runtimes can enable output after start: their old start event
    # cannot prove the current state; require the live disarmed/manual status.
    start = starts.get(pid, {})
    return (start.get('mode') == 'policy' and start.get('output_enabled') == 0
            and not start.get('output_initialization_version', 0))


def first_frame_failure(client, channel, mode, reader_error):
    details = ["No first camera frame.", reader_error]
    # EOF can arrive before SSH exit-status. Drain available stderr without
    # waiting for that race or blocking on an unbounded stderr.read().
    remote_error = bytearray()
    deadline = time.monotonic() + 0.5
    try:
        while len(remote_error) < 8192:
            if channel.recv_stderr_ready():
                remote_error.extend(channel.recv_stderr(8192-len(remote_error)))
            elif channel.exit_status_ready() or time.monotonic() >= deadline:
                break
            else:
                time.sleep(0.02)
    except (OSError, paramiko.SSHException):
        pass
    if remote_error:
        details.append(remote_error.decode(errors="replace").strip())
    if mode == 'viewer':
        diagnostic = None
        try:
            # Read-only: a failed Viewer must never restart the camera/control.
            _, diagnostic, _ = client.exec_command(
                'tail -n 4 /tmp/drone-policy.log 2>/dev/null', timeout=3)
            log = diagnostic.read(8192).decode(errors="replace").strip()
            if log:
                details.append("Board policy log:\n" + log)
                if 'required_snapshot_or_rc_readback_missing' in log:
                    details.append("The installed policy exits without FC startup readback; "
                                   "the camera-preview startup fix is not active on the board.")
                    details.append("For detection-only camera preview, use --mode shadow "
                                   "(pauses policy; never sends RC control).")
        except (OSError, paramiko.SSHException):
            pass
        finally:
            if diagnostic is not None:
                diagnostic.channel.close()
    return "\n".join(detail for detail in details if detail)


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
    parser.add_argument("--every", type=int, default=8,
                        help="send every Nth camera frame (default: 8; about 8.75 viewer fps at 70 camera fps)")
    parser.add_argument("--mode", choices=('viewer', 'shadow'), default='viewer',
                        help='viewer attaches without stopping policy; shadow pauses policy for isolated camera work')
    parser.add_argument('--full-resolution', action='store_true',
                        help='transfer full 800x424 in viewer mode (higher board/SSH load); shadow is always full size')
    parser.add_argument('--rotation', type=int, choices=(0, 180), default=0,
                        help='initial display rotation only (default: 0; webpage button toggles 180 degrees)')
    args = parser.parse_args()
    if args.every < 1 or args.every > 1000:
        parser.error("--every must be between 1 and 1000")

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
    ssh_connected = False
    def stop_signal(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop_signal)
    try:
        client.connect(args.host, username=args.user, password=args.password,
                       timeout=8, banner_timeout=8, auth_timeout=8,
                       allow_agent=False, look_for_keys=False)
        ssh_connected = True
        if args.mode == 'viewer':
            # This helper only reads RAM. Closing it cannot stop the policy.
            command = f"echo $$ > {remote_pid}; exec /oem/drone/viewer_stream /tmp/drone-viewer.shm {args.every}" + (' full' if args.full_resolution else '')
        else:
            policy_was_running = remote_running(client)
            if policy_was_running:
                _, current, _ = client.exec_command(
                    'printf "runtime_owners="; pidof drone_shadow || printf "\\n"; '
                    'cat /tmp/drone-policy.status 2>/dev/null; '
                    'tail -n 8 /tmp/drone-policy.log 2>/dev/null', timeout=5)
                if not shadow_pause_allowed(current.read(16384).decode(errors='replace')):
                    policy_was_running = False
                    raise RuntimeError('Shadow preview requires disarmed and takeover off, '
                                       'or a runtime with confirmed disabled output; '
                                       'use the default viewer to observe flight')
                if client.exec_command("/oem/drone/stop_policy.sh")[1].channel.recv_exit_status():
                    raise RuntimeError('Policy did not stop')
            command = f"/oem/drone/run_preview.sh {args.every} {remote_pid}"
        _, stdout, stderr = client.exec_command(command)
        stdout.channel.settimeout(12)
        reader = threading.Thread(target=run_reader, args=(stdout.channel, state), daemon=True)
        reader.start()
        with state.condition:
            state.condition.wait_for(lambda: state.jpeg is not None or not state.running, timeout=15)
        if state.jpeg is None:
            raise RuntimeError(first_frame_failure(client, stdout.channel, args.mode, state.error))
        for label, url in addresses:
            print(f"Preview ({label}): {url}", flush=True)
        print("First frame received. " + ("Viewer only: policy continues when this window closes."
              if args.mode == 'viewer' else "Shadow preview: Ctrl-C restores previous policy state."), flush=True)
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
            transport = client.get_transport() if ssh_connected else None
            if transport is None or not transport.is_active():
                if policy_was_running:
                    print("Remote cleanup skipped: SSH is disconnected; verify policy state on the board.",
                          file=sys.stderr)
            else:
                command = f"if [ -f {remote_pid} ]; then kill -TERM $(cat {remote_pid}) 2>/dev/null || true; fi; "
                if args.mode == 'viewer':
                    command += f"rm -f {remote_pid}"
                else:
                    command += (f"i=0; while [ -f {remote_pid} ] && [ $i -lt 50 ]; do "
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
