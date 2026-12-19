"""GPU-accelerated SC3336 wide-FOV camera renderer for the RMUC 2027 3D arena.

Renders the actual RMUC2027 STEP-derived arena mesh with:
  - Full 41-material PBR shading + directional/hemisphere arena lighting
  - Realistic glowing red-white LED core + optical bloom halo on the Base armor
    light bars (and optional vertical 135x125 mm target board on the Base)
  - Exact SC3336 camera mount (+14 deg upward pitch, offset [25, 0, 20] mm FLU)
  - Exact 5-parameter Brown-Conrady lens distortion from cfg/hardware-current.json
    applied in a GPU post-process shader (matching onboard/camera_model.c)
  - Fast BT.601 full-range RGB -> NV12 conversion feeding directly into the
    compiled onboard C detector (`vision_detect_nv12` + `camera_measure_target`).
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
from typing import Any

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
HW_CFG_PATH = ROOT / "cfg" / "hardware-v2.json"
DEFAULT_MESH_NPZ = ROOT / "work" / "rmuc2027_sim" / "rmuc2027_sim_mesh.npz"
DEFAULT_META_JSON = ROOT / "work" / "rmuc2027_sim" / "rmuc2027_metadata.json"

SCENE_VS = """
#version 330 core
in vec3 in_pos;
in vec3 in_nrm;
in vec3 in_col;
in float in_em;

uniform mat4 u_mvp;
uniform mat4 u_model;
uniform float u_emissive_boost;

out vec3 v_nrm;
out vec3 v_col;
out float v_em;
out vec3 v_pos;

void main() {
    vec4 wp = u_model * vec4(in_pos, 1.0);
    gl_Position = u_mvp * wp;
    v_nrm = normalize(mat3(u_model) * in_nrm);
    v_col = in_col;
    v_em = in_em * u_emissive_boost;
    v_pos = wp.xyz;
}
"""

SCENE_FS = """
#version 330 core
in vec3 v_nrm;
in vec3 v_col;
in float v_em;
in vec3 v_pos;
uniform float u_red_sign_x;
uniform float u_enemy_blue;

layout(location = 0) out vec4 frag_color;
layout(location = 1) out vec4 frag_glow;

void main() {
    vec3 n = normalize(v_nrm);
    if (!gl_FrontFacing) n = -n;

    // Indoor arena overhead + gentle side fill lighting
    vec3 light1 = normalize(vec3(0.28, 0.22, 0.93));
    vec3 light2 = normalize(vec3(-0.35, -0.25, 0.90));
    float d1 = max(dot(n, light1), 0.0);
    float d2 = max(dot(n, light2), 0.0);
    float hemi = 0.5 + 0.5 * n.z;
    float shade = 0.34 + 0.36 * d1 + 0.18 * d2 + 0.14 * hemi;

    // Subtle procedural floor checkerboard micro-texture for realistic optical flow feel
    vec3 base = v_col;
    bool friendly_side = (v_pos.x * u_red_sign_x < -2.0);
    if (friendly_side && base.r > 0.65 && base.b < 0.25) {
        base = vec3(base.b, max(base.g, 0.28), base.r);
    }
    if (v_pos.z < 0.02 && abs(n.z) > 0.95) {
        float gx = abs(fract(v_pos.x * 1.0) - 0.5);
        float gy = abs(fract(v_pos.y * 1.0) - 0.5);
        float line = (gx < 0.015 || gy < 0.015) ? 0.86 : 1.0;
        base *= line;
    }

    vec3 col = base * shade;
    vec3 glow = vec3(0.0);

    if (v_em > 1.5) {
        // Base green guide beacon: bright mint-white core + saturated green bloom halo
        col = vec3(0.84, 1.0, 0.86);
        glow = vec3(0.0, 1.0, 0.0);
    } else if (v_em > 0.5) {
        bool use_blue = (!friendly_side && u_enemy_blue > 0.5) || (friendly_side && u_enemy_blue <= 0.5);
        if (!use_blue) {
            // Enemy Red Base LED lamp core: bright pink-white core + deep red halo emitter
            col = vec3(1.0, 0.86, 0.86);
            glow = vec3(1.0, 0.0, 0.0);
        } else {
            // Blue Base LED lamp core: cyan-white core + deep blue halo
            col = vec3(0.84, 0.90, 1.0);
            glow = vec3(0.0, 0.0, 1.0);
        }
    }

    frag_color = vec4(clamp(col, 0.0, 1.0), 1.0);
    frag_glow = vec4(glow, 1.0);
}
"""

BLUR_VS = """
#version 330 core
in vec2 in_xy;
out vec2 v_uv;
void main() {
    v_uv = in_xy * 0.5 + 0.5;
    gl_Position = vec4(in_xy, 0.0, 1.0);
}
"""

BLUR_FS = """
#version 330 core
in vec2 v_uv;
uniform sampler2D u_tex;
uniform vec2 u_step;
out vec4 frag_out;

void main() {
    // 9-tap Gaussian red LED optical halo
    float w[5] = float[](0.227027, 0.1945946, 0.1216216, 0.054054, 0.016216);
    vec3 acc = texture(u_tex, v_uv).rgb * w[0];
    for (int i = 1; i < 5; ++i) {
        vec2 off = u_step * float(i);
        acc += texture(u_tex, v_uv + off).rgb * w[i];
        acc += texture(u_tex, v_uv - off).rgb * w[i];
    }
    frag_out = vec4(acc, 1.0);
}
"""

DISTORT_FS = """
#version 330 core
in vec2 v_uv;
uniform sampler2D u_scene;
uniform sampler2D u_glow;
uniform sampler2D u_remap;
uniform float u_bloom_gain;
uniform float u_exposure;
out vec4 frag_out;

void main() {
    vec2 src_uv = texture(u_remap, v_uv).rg;
    if (src_uv.x < 0.0 || src_uv.x > 1.0 || src_uv.y < 0.0 || src_uv.y > 1.0) {
        frag_out = vec4(0.05, 0.05, 0.06, 1.0);
        return;
    }
    vec3 base = texture(u_scene, src_uv).rgb * u_exposure;
    vec3 glow_rgb = texture(u_glow, src_uv).rgb;
    float halo_r = glow_rgb.r;
    float halo_g = glow_rgb.g;
    float halo_b = glow_rgb.b;
    // Realistic optical PSF: tight core boost for far LEDs + deep saturated red/green/blue halo
    vec3 halo = vec3(clamp(halo_r * u_bloom_gain + (halo_b + halo_g) * 0.05, 0.0, 0.96),
                     clamp(halo_g * u_bloom_gain + (halo_r + halo_b) * 0.05, 0.0, 0.96),
                     clamp(halo_b * u_bloom_gain + (halo_r + halo_g) * 0.05, 0.0, 0.96));
    vec3 out_col = clamp(base + halo, 0.0, 1.0);
    frag_out = vec4(out_col, 1.0);
}
"""


def _unproject_opencv_pixel(px: float, py: float, fx: float, fy: float, cx: float, cy: float, dist: list[float]) -> tuple[float, float]:
    """Invert OpenCV Brown-Conrady distortion (identical to onboard/camera_model.c)."""
    k1, k2, p1, p2, k3 = dist
    xd = (px - cx) / fx
    yd = (py - cy) / fy
    x, y = xd, yd
    for _ in range(10):
        r2 = x * x + y * y
        rad = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))
        dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
        dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
        x = (xd - dx) / rad
        y = (yd - dy) / rad
    return x, y


def _build_vertical_board_mesh(center: list[float], normal: list[float], board_w: float = 0.135, board_h: float = 0.125, lamp_len: float = 0.056) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Create a 135x125mm dark armor board + two 56mm glowing red lamp bars."""
    c = np.array(center, dtype=np.float32)
    n = np.array(normal, dtype=np.float32)
    n /= max(1e-6, float(np.linalg.norm(n)))
    up = np.array([0.0, 0.0, 1.0], dtype=np.float32)
    lat = np.cross(up, n)
    lat /= max(1e-6, float(np.linalg.norm(lat)))
    up = np.cross(n, lat)

    # Mount cleanly in front of the sloped Base upper armor nose (no z-fighting / clipping)
    c_board = c + 0.055 * n

    def make_quad(ctr: np.ndarray, half_w: float, half_h: float, col: tuple[float, float, float], em: float):
        p0 = ctr - half_w * lat - half_h * up
        p1 = ctr + half_w * lat - half_h * up
        p2 = ctr + half_w * lat + half_h * up
        p3 = ctr - half_w * lat + half_h * up
        pos = np.array([p0, p1, p2, p0, p2, p3], dtype=np.float32)
        nrm = np.broadcast_to(n, (6, 3)).copy()
        rgb = np.broadcast_to(np.array(col, dtype=np.float32), (6, 3)).copy()
        emf = np.full(6, em, dtype=np.float32)
        return pos, nrm, rgb, emf

    # Dark black backing board (slightly wider than lamp centers so black surrounds both sides)
    parts = [make_quad(c_board, board_w * 0.5 + 0.018, board_h * 0.5 + 0.010, (0.02, 0.02, 0.02), 0.0)]
    # Two vertical glowing red LED bars at +-board_w/2, height lamp_len, width 10 mm (real RMUC LED diffuser)
    c_lamp = c_board + 0.004 * n
    for side in (-1.0, 1.0):
        parts.append(make_quad(c_lamp + side * (board_w * 0.5) * lat, 0.0050, lamp_len * 0.5, (1.0, 0.05, 0.05), 1.0))

    pos = np.vstack([p[0] for p in parts])
    nrm = np.vstack([p[1] for p in parts])
    rgb = np.vstack([p[2] for p in parts])
    emf = np.concatenate([p[3] for p in parts])
    return pos, nrm, rgb, emf


def _build_green_beacon_box(
    center: np.ndarray,
    half_size: tuple[float, float, float] = (0.055, 0.055, 0.055),
    rgb: tuple[float, float, float] = (0.10, 1.0, 0.15),
) -> np.ndarray:
    """Create a glowing 3D green Base guide beacon box (emissive=2.0, visible from all angles)."""
    cx, cy, cz = float(center[0]), float(center[1]), float(center[2])
    hx, hy, hz = half_size
    cr, cg, cb = rgb
    faces = [
        ((1, 0, 0), [(cx+hx, cy-hy, cz-hz), (cx+hx, cy+hy, cz-hz), (cx+hx, cy+hy, cz+hz), (cx+hx, cy-hy, cz+hz)]),
        ((-1, 0, 0), [(cx-hx, cy+hy, cz-hz), (cx-hx, cy-hy, cz-hz), (cx-hx, cy-hy, cz+hz), (cx-hx, cy+hy, cz+hz)]),
        ((0, 1, 0), [(cx+hx, cy+hy, cz-hz), (cx-hx, cy+hy, cz-hz), (cx-hx, cy+hy, cz+hz), (cx+hx, cy+hy, cz+hz)]),
        ((0, -1, 0), [(cx-hx, cy-hy, cz-hz), (cx+hx, cy-hy, cz-hz), (cx+hx, cy-hy, cz+hz), (cx-hx, cy-hy, cz+hz)]),
        ((0, 0, 1), [(cx-hx, cy-hy, cz+hz), (cx+hx, cy-hy, cz+hz), (cx+hx, cy+hy, cz+hz), (cx-hx, cy+hy, cz+hz)]),
        ((0, 0, -1), [(cx-hx, cy+hy, cz-hz), (cx+hx, cy+hy, cz-hz), (cx+hx, cy-hy, cz-hz), (cx-hx, cy-hy, cz-hz)]),
    ]
    rows = []
    for n, q in faces:
        for p in (q[0], q[1], q[2], q[0], q[2], q[3]):
            rows.append([p[0], p[1], p[2], float(n[0]), float(n[1]), float(n[2]), cr, cg, cb, 2.0])
    return np.array(rows, dtype=np.float32)


def rgb_to_nv12_bt601(rgb: np.ndarray) -> np.ndarray:
    """Convert HxWx3 uint8 RGB to exact BT.601 full-range NV12 (matching vision.c)."""
    h, w, _ = rgb.shape
    r = rgb[:, :, 0].astype(np.int32)
    g = rgb[:, :, 1].astype(np.int32)
    b = rgb[:, :, 2].astype(np.int32)
    # Full-range BT.601 (matches raw10.c & vision.c red_strength inverse)
    y = np.clip((77 * r + 150 * g + 29 * b + 128) >> 8, 0, 255).astype(np.uint8)
    r2 = rgb[0::2, 0::2, 0].astype(np.int32) + rgb[0::2, 1::2, 0].astype(np.int32) + rgb[1::2, 0::2, 0].astype(np.int32) + rgb[1::2, 1::2, 0].astype(np.int32)
    g2 = rgb[0::2, 0::2, 1].astype(np.int32) + rgb[0::2, 1::2, 1].astype(np.int32) + rgb[1::2, 0::2, 1].astype(np.int32) + rgb[1::2, 1::2, 1].astype(np.int32)
    b2 = rgb[0::2, 0::2, 2].astype(np.int32) + rgb[0::2, 1::2, 2].astype(np.int32) + rgb[1::2, 0::2, 2].astype(np.int32) + rgb[1::2, 1::2, 2].astype(np.int32)
    r2 >>= 2
    g2 >>= 2
    b2 >>= 2
    u = np.clip(((-43 * r2 - 85 * g2 + 128 * b2 + 128) >> 8) + 128, 0, 255).astype(np.uint8)
    v = np.clip(((128 * r2 - 107 * g2 - 21 * b2 + 128) >> 8) + 128, 0, 255).astype(np.uint8)
    nv12 = np.empty(h * w * 3 // 2, dtype=np.uint8)
    nv12[: h * w] = y.ravel()
    uv = nv12[h * w :].reshape(h // 2, w // 2, 2)
    uv[:, :, 0] = u
    uv[:, :, 1] = v
    return nv12


class RMUC2027CameraRenderer:
    """Offscreen GPU OpenGL 4.6 SC3336 camera renderer."""

    def __init__(
        self,
        mesh_npz: Path = DEFAULT_MESH_NPZ,
        meta_json: Path = DEFAULT_META_JSON,
        hw_cfg_path: Path = HW_CFG_PATH,
        mesh_data: dict[str, np.ndarray] | None = None,
        add_vertical_boards: bool = True,
        bloom_gain: float = 2.6,
        exposure: float = 1.0,
        camera_cfg: dict[str, Any] | None = None,
    ) -> None:
        # Ensure WSLg NVIDIA D3D12 acceleration is selected when available
        os.environ.setdefault("DISPLAY", ":0")
        os.environ.setdefault("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA")

        import moderngl

        self.hw = json.loads(hw_cfg_path.read_text())
        self.meta = json.loads(meta_json.read_text())
        c = self.hw["cam"]
        sc = camera_cfg or {}
        self.width = int(sc.get("width", c["width"]))
        self.height = int(sc.get("height", c["height"]))
        self.fx = float(sc.get("fx", c["fx"]))
        self.fy = float(sc.get("fy", c["fy"]))
        self.cx = float(sc.get("cx", c["cx"]))
        self.cy = float(sc.get("cy", c["cy"]))
        self.dist = [float(x) for x in sc.get("distortion", c["distortion"])]
        self.cam_off = np.array([float(c["offset_x"]), 0.0, float(c["offset_z"])], dtype=np.float64)
        tilt = math.radians(float(c["tilt_deg"]))
        ct, st = math.cos(tilt), math.sin(tilt)
        # Camera -> Body rotation (camera: x right, y down, z optical forward; body: FLU)
        self.R_bc = np.array([
            [0.0, st, ct],
            [-1.0, 0.0, 0.0],
            [0.0, -ct, st],
        ], dtype=np.float64)

        self.bloom_gain = bloom_gain
        self.exposure = exposure
        self.red_sign_x = 1.0
        self.enemy_blue = 0.0

        # Supersampled wider internal pinhole buffer (preserves thin LED cores at 2..6 m + sharp anti-aliasing)
        # Dynamically fit all unprojected corner/edge rays so wide-FOV & anisotropic modes (e.g. 800x424) never clip.
        self.pin_w = 1600
        self.pin_h = 1080
        border_pts = [
            (0.5, 0.5), (self.width - 0.5, 0.5), (0.5, self.height - 0.5), (self.width - 0.5, self.height - 0.5),
            (self.width * 0.5, 0.5), (self.width * 0.5, self.height - 0.5),
            (0.5, self.height * 0.5), (self.width - 0.5, self.height * 0.5),
        ]
        max_xn = max(abs(_unproject_opencv_pixel(px, py, self.fx, self.fy, self.cx, self.cy, self.dist)[0]) for px, py in border_pts)
        max_yn = max(abs(_unproject_opencv_pixel(px, py, self.fx, self.fy, self.cx, self.cy, self.dist)[1]) for px, py in border_pts)
        pin_f = min(
            max(self.fx, self.fy) * 1.38,
            (self.pin_w * 0.48) / max(0.1, max_xn),
            (self.pin_h * 0.48) / max(0.1, max_yn),
        )
        self.pin_fx = pin_f
        self.pin_fy = pin_f
        self.pin_cx = self.pin_w * 0.5
        self.pin_cy = self.pin_h * 0.5

        self.ctx = moderngl.create_standalone_context()
        self.ctx.enable(moderngl.DEPTH_TEST)
        self.gl_renderer = self.ctx.info.get("GL_RENDERER", "unknown")

        # Load arena triangles
        data = mesh_data if mesh_data is not None else np.load(mesh_npz)
        verts = data["verts"].astype(np.float32)
        norms = data["norms"].astype(np.float32)
        colors = data["colors"].astype(np.float32)
        emissive = data["emissive"].astype(np.float32)

        self._arena_vcount = len(verts)
        arena_interleaved = np.hstack([verts, norms, colors, emissive[:, None]]).astype(np.float32)
        self.vbo_arena = self.ctx.buffer(arena_interleaved.tobytes())

        # Rotating Outpost middle 3-armor rotors (stored in local axis-centered frame)
        self.outpost_rotors: dict[str, dict[str, Any]] = {}
        self.outpost_angles_rad: dict[str, float] = {"plus_x": 0.0, "minus_x": 0.0}
        self._eye4_bytes = np.eye(4, dtype=np.float32).tobytes()
        for okey in ("plus_x", "minus_x"):
            vk = f"outpost_{okey}_verts"
            if vk in data:
                ov = data[vk].astype(np.float32)
                on = data[f"outpost_{okey}_norms"].astype(np.float32)
                oc = data[f"outpost_{okey}_colors"].astype(np.float32)
                oe = data[f"outpost_{okey}_emissive"].astype(np.float32)
                oax = data[f"outpost_{okey}_axis"].astype(np.float64)
                o_inter = np.hstack([ov, on, oc, oe[:, None]]).astype(np.float32)
                self.outpost_rotors[okey] = {
                    "vbo": self.ctx.buffer(o_inter.tobytes()),
                    "axis": oax,
                }

        # Optional vertical 135x125 mm target boards mounted directly on the front of both Bases
        board_w = float(sc.get("target_width_m", c["target_width"]))
        board_h = float(sc.get("target_height_m", c["target_height"]))
        lamp_len = float(sc.get("lamp_length_m", c["lamp_length"]))
        b_parts = []
        for bkey in ("plus_x", "minus_x"):
            arm = self.meta["bases"][bkey]["front_upper_armor"]
            bp, bn, bc, be = _build_vertical_board_mesh(
                arm["center"], arm["normal"],
                board_w=board_w,
                board_h=board_h,
                lamp_len=lamp_len,
            )
            b_parts.append(np.hstack([bp, bn, bc, be[:, None]]))
        board_arr = np.vstack(b_parts).astype(np.float32)
        self._board_vcount = len(board_arr)
        self.vbo_boards = self.ctx.buffer(board_arr.tobytes())
        self.add_vertical_boards = add_vertical_boards

        # Ground robot distractor armor plates (Z = 0.30..0.42 m) + off-axis green reflection/glint distractors
        d_parts = []
        for d_ctr, d_nrm in (
            ([6.2, -1.7, 0.36], [-1.0, 0.2, 0.0]),
            ([8.1, 1.55, 0.38], [-1.0, -0.25, 0.0]),
            ([4.6, -0.85, 0.32], [-1.0, 0.1, 0.0]),
            ([-6.2, 1.7, 0.36], [1.0, -0.2, 0.0]),
        ):
            dp, dn, dc, de = _build_vertical_board_mesh(
                d_ctr, d_nrm,
                board_w=board_w,
                board_h=board_h,
                lamp_len=lamp_len,
            )
            d_parts.append(np.hstack([dp, dn, dc, de[:, None]]))
        # Off-axis secondary green lights near arena perimeter (tests Bug #006/#009 continuity gating)
        for g_dist_ctr in (
            np.array([9.4, 5.1, 1.15], dtype=np.float32),
            np.array([9.4, -5.1, 1.15], dtype=np.float32),
            np.array([-9.4, 5.1, 1.15], dtype=np.float32),
            np.array([-9.4, -5.1, 1.15], dtype=np.float32),
        ):
            d_parts.append(_build_green_beacon_box(g_dist_ctr, half_size=(0.028, 0.028, 0.028), rgb=(0.08, 0.85, 0.14)))
        dist_arr = np.vstack(d_parts).astype(np.float32)
        self.vbo_distractors = self.ctx.buffer(dist_arr.tobytes())
        self.enable_distractor_lights = True

        # Dynamic Base green guide beacons (~10-20 cm above target armor, within ~1 m)
        g_init_parts = []
        for bkey in ("plus_x", "minus_x"):
            arm = self.meta["bases"][bkey]["front_upper_armor"]
            g_ctr = np.array(arm["center"], dtype=np.float32) + np.array([0.0, 0.0, 0.16], dtype=np.float32)
            g_init_parts.append(_build_green_beacon_box(g_ctr))
        g_arr = np.vstack(g_init_parts).astype(np.float32)
        self.vbo_green_beacons = self.ctx.buffer(g_arr.tobytes(), dynamic=True)
        self.enable_green_beacon = True

        # Compile shaders
        self.prog_scene = self.ctx.program(vertex_shader=SCENE_VS, fragment_shader=SCENE_FS)
        self.prog_blur = self.ctx.program(vertex_shader=BLUR_VS, fragment_shader=BLUR_FS)
        self.prog_distort = self.ctx.program(vertex_shader=BLUR_VS, fragment_shader=DISTORT_FS)

        self.vao_arena = self.ctx.vertex_array(
            self.prog_scene, [(self.vbo_arena, "3f 3f 3f 1f", "in_pos", "in_nrm", "in_col", "in_em")]
        )
        self.vao_boards = self.ctx.vertex_array(
            self.prog_scene, [(self.vbo_boards, "3f 3f 3f 1f", "in_pos", "in_nrm", "in_col", "in_em")]
        )
        self.vao_distractors = self.ctx.vertex_array(
            self.prog_scene, [(self.vbo_distractors, "3f 3f 3f 1f", "in_pos", "in_nrm", "in_col", "in_em")]
        )
        self.vao_green_beacons = self.ctx.vertex_array(
            self.prog_scene, [(self.vbo_green_beacons, "3f 3f 3f 1f", "in_pos", "in_nrm", "in_col", "in_em")]
        )
        for rinfo in self.outpost_rotors.values():
            rinfo["vao"] = self.ctx.vertex_array(
                self.prog_scene, [(rinfo["vbo"], "3f 3f 3f 1f", "in_pos", "in_nrm", "in_col", "in_em")]
            )

        # Fullscreen quad for blur + distortion passes
        quad = np.array([-1, -1, 1, -1, -1, 1, -1, 1, 1, -1, 1, 1], dtype=np.float32)
        self.vbo_quad = self.ctx.buffer(quad.tobytes())
        self.vao_blur = self.ctx.vertex_array(self.prog_blur, [(self.vbo_quad, "2f", "in_xy")])
        self.vao_distort = self.ctx.vertex_array(self.prog_distort, [(self.vbo_quad, "2f", "in_xy")])

        # Framebuffers: scene + glow (pin_w x pin_h), ping-pong blur, final distorted output (width x height)
        self.tex_scene = self.ctx.texture((self.pin_w, self.pin_h), 4)
        self.tex_glow_a = self.ctx.texture((self.pin_w, self.pin_h), 4)
        self.tex_glow_b = self.ctx.texture((self.pin_w, self.pin_h), 4)
        for t in (self.tex_scene, self.tex_glow_a, self.tex_glow_b):
            t.filter = (moderngl.LINEAR, moderngl.LINEAR)
            t.repeat_x = False
            t.repeat_y = False
        self.depth_rb = self.ctx.depth_renderbuffer((self.pin_w, self.pin_h))
        self.fbo_scene = self.ctx.framebuffer(
            color_attachments=[self.tex_scene, self.tex_glow_a],
            depth_attachment=self.depth_rb,
        )
        self.fbo_blur_b = self.ctx.framebuffer(color_attachments=[self.tex_glow_b])
        self.fbo_blur_a = self.ctx.framebuffer(color_attachments=[self.tex_glow_a])

        self.tex_out = self.ctx.texture((self.width, self.height), 4)
        self.fbo_out = self.ctx.framebuffer(color_attachments=[self.tex_out])

        # Precompute exact OpenCV inverse-distortion remap texture (RG32F)
        remap = np.zeros((self.height, self.width, 2), dtype=np.float32)
        for py in range(self.height):
            for px in range(self.width):
                x_n, y_n = _unproject_opencv_pixel(px + 0.5, py + 0.5, self.fx, self.fy, self.cx, self.cy, self.dist)
                u_pin = self.pin_fx * x_n + self.pin_cx
                v_pin = self.pin_fy * y_n + self.pin_cy
                # OpenGL texture v=0 is bottom (image row height-1)
                remap[self.height - 1 - py, px, 0] = u_pin / self.pin_w
                remap[self.height - 1 - py, px, 1] = 1.0 - (v_pin / self.pin_h)
        self.tex_remap = self.ctx.texture((self.width, self.height), 2, data=remap.tobytes(), dtype="f4")
        self.tex_remap.filter = (moderngl.LINEAR, moderngl.LINEAR)

        # Precompute OpenGL projection matrix matching pinhole (pin_fx, pin_fy, pin_cx, pin_cy)
        z_near, z_far = 0.04, 45.0
        P = np.zeros((4, 4), dtype=np.float64)
        P[0, 0] = 2.0 * self.pin_fx / self.pin_w
        P[0, 2] = 1.0 - 2.0 * self.pin_cx / self.pin_w
        P[1, 1] = 2.0 * self.pin_fy / self.pin_h
        P[1, 2] = 2.0 * self.pin_cy / self.pin_h - 1.0
        P[2, 2] = -(z_far + z_near) / (z_far - z_near)
        P[2, 3] = -2.0 * z_far * z_near / (z_far - z_near)
        P[3, 2] = -1.0
        self.proj = P

    def set_camera_extrinsics(
        self,
        offset_m: np.ndarray,
        R_bc: np.ndarray,
        exposure_scale: float | None = None,
        bloom_gain: float | None = None,
        target_base: str | None = None,
        target_color: str | None = None,
    ) -> None:
        """Update physical camera mounting offset, rotation, exposure, and enemy base side/color."""
        self.cam_off = np.array(offset_m, dtype=np.float64).reshape(3)
        self.R_bc = np.array(R_bc, dtype=np.float64).reshape(3, 3)
        if exposure_scale is not None:
            self.exposure = float(exposure_scale)
        if bloom_gain is not None:
            self.bloom_gain = float(bloom_gain)
        if target_base is not None:
            self.red_sign_x = -1.0 if target_base == "minus_x" else 1.0
        if target_color is not None:
            self.enemy_blue = 1.0 if str(target_color).lower() == "blue" else 0.0

    def set_green_beacon_positions(
        self,
        plus_x_pos: np.ndarray,
        minus_x_pos: np.ndarray,
        plus_half_size: tuple[float, float, float] = (0.055, 0.055, 0.055),
        minus_half_size: tuple[float, float, float] = (0.055, 0.055, 0.055),
        rgb: tuple[float, float, float] = (0.10, 1.0, 0.15),
    ) -> None:
        """Update 3D positions, randomized size & brightness of Base green guide beacons."""
        g_arr = np.vstack([
            _build_green_beacon_box(np.asarray(plus_x_pos, dtype=np.float32), plus_half_size, rgb),
            _build_green_beacon_box(np.asarray(minus_x_pos, dtype=np.float32), minus_half_size, rgb),
        ]).astype(np.float32)
        self.vbo_green_beacons.write(g_arr.tobytes())

    def set_outpost_angles(self, plus_x_rad: float, minus_x_rad: float) -> None:
        """Update real-time Z-rotation angles (rad) of the two Outpost middle armor rotors."""
        self.outpost_angles_rad["plus_x"] = float(plus_x_rad)
        self.outpost_angles_rad["minus_x"] = float(minus_x_rad)

    def _compute_mvp(self, p_body: np.ndarray, R_bw: np.ndarray) -> np.ndarray:
        """Build MVP mapping Arena Z-up world coordinates -> OpenGL clip space."""
        cam_pos = p_body + R_bw @ self.cam_off
        # Camera axes in world frame: right (+X_cam), down (+Y_cam), forward (+Z_cam)
        R_wc = R_bw @ self.R_bc
        # OpenGL camera looks down -Z_gl, with +X_gl right and +Y_gl up
        R_gl_from_cv = np.diag([1.0, -1.0, -1.0])
        R_gl_w = R_gl_from_cv @ R_wc.T
        V = np.eye(4, dtype=np.float64)
        V[:3, :3] = R_gl_w
        V[:3, 3] = -(R_gl_w @ cam_pos)
        mvp = self.proj @ V
        return mvp.T.astype(np.float32)  # column-major for OpenGL

    def render_rgb_and_nv12(
        self,
        p_body: np.ndarray,
        R_bw: np.ndarray,
        add_noise_sigma: float = 0.0,
        motion_blur_px: float = 0.0,
        rng: np.random.Generator | None = None,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Render distorted SC3336 RGB image + exact NV12 buffer."""
        mvp = self._compute_mvp(p_body, R_bw)

        # Pass 1: Render 3D RMUC2027 scene + emissive LED mask
        self.fbo_scene.use()
        self.ctx.viewport = (0, 0, self.pin_w, self.pin_h)
        self.ctx.clear(0.11, 0.13, 0.17, 1.0)
        self.ctx.enable(self.ctx.DEPTH_TEST)
        self.prog_scene["u_mvp"].write(mvp.tobytes())
        self.prog_scene["u_model"].write(self._eye4_bytes)
        self.prog_scene["u_emissive_boost"].value = 1.0
        self.prog_scene["u_red_sign_x"].value = self.red_sign_x
        self.prog_scene["u_enemy_blue"].value = self.enemy_blue
        self.vao_arena.render()
        if self.add_vertical_boards:
            self.vao_boards.render()
        if self.enable_distractor_lights:
            self.vao_distractors.render()
        if self.enable_green_beacon:
            self.vao_green_beacons.render()
        for okey, rinfo in self.outpost_rotors.items():
            ang = self.outpost_angles_rad.get(okey, 0.0)
            c_a, s_a = math.cos(ang), math.sin(ang)
            ax, ay = float(rinfo["axis"][0]), float(rinfo["axis"][1])
            M = np.array([
                [c_a, -s_a, 0.0, ax],
                [s_a,  c_a, 0.0, ay],
                [0.0,  0.0, 1.0, 0.0],
                [0.0,  0.0, 0.0, 1.0],
            ], dtype=np.float32)
            self.prog_scene["u_model"].write(M.T.copy().tobytes())
            rinfo["vao"].render()

        # Pass 2: Crisp optical halo blur on LED glow attachment (tight radius preserves slender core)
        self.ctx.disable(self.ctx.DEPTH_TEST)
        self.prog_blur["u_tex"].value = 0
        for radius in (1.1, 2.0):
            self.fbo_blur_b.use()
            self.tex_glow_a.use(0)
            self.prog_blur["u_step"].value = (radius / self.pin_w, 0.0)
            self.vao_blur.render()

            self.fbo_blur_a.use()
            self.tex_glow_b.use(0)
            self.prog_blur["u_step"].value = (0.0, radius / self.pin_h)
            self.vao_blur.render()

        # Pass 3: Apply exact SC3336 OpenCV distortion + additive red LED halo
        self.fbo_out.use()
        self.ctx.viewport = (0, 0, self.width, self.height)
        self.tex_scene.use(0)
        self.tex_glow_a.use(1)
        self.tex_remap.use(2)
        self.prog_distort["u_scene"].value = 0
        self.prog_distort["u_glow"].value = 1
        self.prog_distort["u_remap"].value = 2
        self.prog_distort["u_bloom_gain"].value = self.bloom_gain
        exp_frame = self.exposure
        if rng is not None:
            exp_frame = float(np.clip(self.exposure * (1.0 + rng.normal(0.0, 0.025)), 0.72, 1.28))
        self.prog_distort["u_exposure"].value = exp_frame
        self.vao_distort.render()

        raw = self.fbo_out.read(components=3, alignment=1)
        rgb = np.frombuffer(raw, dtype=np.uint8).reshape(self.height, self.width, 3)[::-1].copy()

        if motion_blur_px >= 1.5:
            k = min(9, int(motion_blur_px) | 1)
            rgb = cv2.GaussianBlur(rgb, (k, k), 0)
        if add_noise_sigma > 0.0 and rng is not None:
            noise = rng.normal(0.0, add_noise_sigma, rgb.shape).astype(np.int16)
            rgb = np.clip(rgb.astype(np.int16) + noise, 0, 255).astype(np.uint8)

        nv12 = rgb_to_nv12_bt601(rgb)
        return rgb, nv12

    def close(self) -> None:
        self.ctx.release()
