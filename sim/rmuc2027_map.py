"""RMUC 2027 STEP map asset pipeline.

Converts `refer/RMUC2027_V1.0.0.step` into fast simulation and visualization
assets under `work/rmuc2027_sim/`:
  - `rmuc2027_arena.glb`        : Raw XCAF glTF export from OpenCASCADE
  - `rmuc2027_sim_mesh.npz`     : Merged Z-up Arena-frame triangles, normals,
                                  PBR base colors, LED emissive flags, and
                                  semantic collision categories (floor=0,
                                  pad1=1, pad2=2, base+X=3, base-X=4,
                                  base+X_armor=5, base-X_armor=6, tower=7,
                                  obstacle=8)
  - `rmuc2027_arena_web.glb`    : Material-merged glTF 2.0 binary (~41 draw
                                  calls, Arena Z-up -> glTF Y-up) for instant
                                  60 FPS Three.js rendering in the web UI
  - `rmuc2027_metadata.json`    : Exact extracted poses of `起飞降落点:1/2`,
                                  `基地 (+X/-X)`, upper red-lamp armor plates,
                                  and ready-to-run mission presets.
"""
from __future__ import annotations

import json
import math
import struct
import time
from collections import defaultdict
from pathlib import Path
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_STEP = ROOT / "refer" / "RMUC2027_V1.0.0.step"
DEFAULT_OUT_DIR = ROOT / "work" / "rmuc2027_sim"

# Arena coordinate shift: STEP Z-up meters -> Arena Z-up meters with floor top at Z=0 and center at (0,0)
ARENA_SHIFT_X = 0.0
ARENA_SHIFT_Y = -1.6245
ARENA_SHIFT_Z = 1.6403

CAT_FLOOR = 0
CAT_PAD_1 = 1
CAT_PAD_2 = 2
CAT_BASE_PLUS_X = 3
CAT_BASE_MINUS_X = 4
CAT_BASE_PLUS_X_ARMOR = 5
CAT_BASE_MINUS_X_ARMOR = 6
CAT_TOWER = 7
CAT_OBSTACLE = 8

CAT_NAMES = {
    CAT_FLOOR: "floor",
    CAT_PAD_1: "pad_1",
    CAT_PAD_2: "pad_2",
    CAT_BASE_PLUS_X: "base_plus_x",
    CAT_BASE_MINUS_X: "base_minus_x",
    CAT_BASE_PLUS_X_ARMOR: "base_plus_x_armor",
    CAT_BASE_MINUS_X_ARMOR: "base_minus_x_armor",
    CAT_TOWER: "tower",
    CAT_OBSTACLE: "obstacle",
}


def step_to_raw_glb(step_path: Path, raw_glb_path: Path, lin_deflection_mm: float = 20.0, ang_deflection_rad: float = 0.6) -> None:
    """Export STEP assembly to raw glTF binary using OpenCASCADE XCAF."""
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.collections import (
        IndexedDataMap_TCollection_AsciiString_TCollection_AsciiString,
        Sequence_TDF_Label,
    )
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.Message import Message_ProgressRange
    from OCP.RWGltf import RWGltf_CafWriter
    from OCP.RWMesh import RWMesh_CoordinateSystem_glTF, RWMesh_CoordinateSystem_Zup
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_AsciiString, TCollection_ExtendedString
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    t0 = time.time()
    print(f"[rmuc2027_map] Reading STEP {step_path} ...", flush=True)
    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    reader = STEPCAFControl_Reader()
    reader.SetColorMode(True)
    reader.SetNameMode(True)
    reader.SetLayerMode(True)
    status = reader.ReadFile(str(step_path))
    if status != IFSelect_RetDone:
        raise RuntimeError(f"STEPCAFControl_Reader failed with status {status}")
    if not reader.Transfer(doc):
        raise RuntimeError("STEPCAFControl_Reader.Transfer failed")

    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = Sequence_TDF_Label()
    shape_tool.GetFreeShapes(roots)
    print(f"[rmuc2027_map] Tessellating ({lin_deflection_mm}mm / {ang_deflection_rad}rad) ...", flush=True)
    for i in range(1, roots.Length() + 1):
        sh = shape_tool.GetShape_s(roots.Value(i))
        BRepMesh_IncrementalMesh(sh, lin_deflection_mm, False, ang_deflection_rad, True)

    raw_glb_path.parent.mkdir(parents=True, exist_ok=True)
    writer = RWGltf_CafWriter(TCollection_AsciiString(str(raw_glb_path)), True)
    conv = writer.ChangeCoordinateSystemConverter()
    conv.SetInputLengthUnit(0.001)
    conv.SetOutputLengthUnit(1.0)
    conv.SetInputCoordinateSystem(RWMesh_CoordinateSystem_Zup)
    conv.SetOutputCoordinateSystem(RWMesh_CoordinateSystem_glTF)
    ok = writer.Perform(
        doc,
        IndexedDataMap_TCollection_AsciiString_TCollection_AsciiString(),
        Message_ProgressRange(),
    )
    if not ok:
        raise RuntimeError("RWGltf_CafWriter.Perform failed")
    print(f"[rmuc2027_map] Exported {raw_glb_path} ({raw_glb_path.stat().st_size / 1e6:.1f} MB) in {time.time() - t0:.1f}s", flush=True)


def _node_mat(n: dict[str, Any]) -> np.ndarray:
    if "matrix" in n:
        return np.array(n["matrix"], dtype=np.float64).reshape(4, 4).T
    M = np.eye(4, dtype=np.float64)
    if "scale" in n:
        s = n["scale"]
        M = M @ np.diag([s[0], s[1], s[2], 1.0])
    if "rotation" in n:
        x, y, z, w = n["rotation"]
        R = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), 0.0],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), 0.0],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ], dtype=np.float64)
        M = R @ M
    if "translation" in n:
        T = np.eye(4, dtype=np.float64)
        T[:3, 3] = n["translation"]
        M = T @ M
    return M


def _gltf_to_arena(pts: np.ndarray) -> np.ndarray:
    out = np.empty_like(pts, dtype=np.float32)
    out[:, 0] = pts[:, 0] + ARENA_SHIFT_X
    out[:, 1] = -pts[:, 2] + ARENA_SHIFT_Y
    out[:, 2] = pts[:, 1] + ARENA_SHIFT_Z
    return out


def _gltf_normals_to_arena(nrms: np.ndarray) -> np.ndarray:
    out = np.empty_like(nrms, dtype=np.float32)
    out[:, 0] = nrms[:, 0]
    out[:, 1] = -nrms[:, 2]
    out[:, 2] = nrms[:, 1]
    l = np.linalg.norm(out, axis=1, keepdims=True)
    l = np.where(l < 1e-8, 1.0, l)
    return out / l


def _classify_path(path: str, is_red: bool) -> int:
    if "起飞降落点:1" in path:
        return CAT_PAD_1
    if "起飞降落点:2" in path:
        return CAT_PAD_2
    if "_26_082500:1" in path:
        return CAT_BASE_PLUS_X_ARMOR if is_red else CAT_BASE_PLUS_X
    if "_26_082500:2" in path:
        return CAT_BASE_MINUS_X_ARMOR if is_red else CAT_BASE_MINUS_X
    if "0_0002_ASM" in path:
        return CAT_TOWER
    if "/_0001:1" in path and path.endswith("_0001:1"):
        return CAT_FLOOR
    return CAT_OBSTACLE


def _write_merged_web_glb(out_glb: Path, groups: dict[tuple[float, float, float, int], list[tuple[np.ndarray, np.ndarray]]]) -> None:
    """Write a fast material-merged glTF 2.0 binary (Y-up meters, Arena-centered)."""
    # Arena Z-up (x, y, z) -> glTF Y-up (x, z, -y)
    buf_parts: list[bytes] = []
    buffer_views: list[dict[str, Any]] = []
    accessors: list[dict[str, Any]] = []
    materials: list[dict[str, Any]] = []
    primitives: list[dict[str, Any]] = []
    byte_offset = 0

    def pad4(b: bytes) -> bytes:
        rem = len(b) % 4
        return b if rem == 0 else b + b"\x00" * (4 - rem)

    for mat_idx, ((r, g_c, b_c, is_em), chunks) in enumerate(sorted(groups.items())):
        pos_arena = np.vstack([c[0] for c in chunks]).astype(np.float32)
        nrm_arena = np.vstack([c[1] for c in chunks]).astype(np.float32)
        # Convert Arena Z-up -> glTF Y-up
        pos_gltf = np.empty_like(pos_arena)
        pos_gltf[:, 0] = pos_arena[:, 0]
        pos_gltf[:, 1] = pos_arena[:, 2]
        pos_gltf[:, 2] = -pos_arena[:, 1]

        nrm_gltf = np.empty_like(nrm_arena)
        nrm_gltf[:, 0] = nrm_arena[:, 0]
        nrm_gltf[:, 1] = nrm_arena[:, 2]
        nrm_gltf[:, 2] = -nrm_arena[:, 1]

        pos_bytes = pad4(pos_gltf.tobytes())
        nrm_bytes = pad4(nrm_gltf.tobytes())

        bv_pos = len(buffer_views)
        buffer_views.append({"buffer": 0, "byteOffset": byte_offset, "byteLength": len(pos_bytes), "target": 34962})
        buf_parts.append(pos_bytes)
        byte_offset += len(pos_bytes)

        bv_nrm = len(buffer_views)
        buffer_views.append({"buffer": 0, "byteOffset": byte_offset, "byteLength": len(nrm_bytes), "target": 34962})
        buf_parts.append(nrm_bytes)
        byte_offset += len(nrm_bytes)

        acc_pos = len(accessors)
        accessors.append({
            "bufferView": bv_pos,
            "componentType": 5126,
            "count": int(len(pos_gltf)),
            "type": "VEC3",
            "min": [float(x) for x in pos_gltf.min(axis=0)],
            "max": [float(x) for x in pos_gltf.max(axis=0)],
        })
        acc_nrm = len(accessors)
        accessors.append({
            "bufferView": bv_nrm,
            "componentType": 5126,
            "count": int(len(nrm_gltf)),
            "type": "VEC3",
        })

        mat_def: dict[str, Any] = {
            "name": f"mat_{mat_idx}",
            "pbrMetallicRoughness": {
                "baseColorFactor": [float(r), float(g_c), float(b_c), 1.0],
                "metallicFactor": 0.08,
                "roughnessFactor": 0.72,
            },
            "doubleSided": True,
        }
        if is_em:
            mat_def["emissiveFactor"] = [1.0, 0.12, 0.08]
        materials.append(mat_def)
        primitives.append({
            "attributes": {"POSITION": acc_pos, "NORMAL": acc_nrm},
            "material": mat_idx,
            "mode": 4,
        })

    bin_blob = b"".join(buf_parts)
    gltf = {
        "asset": {"version": "2.0", "generator": "rmuc2027_map.py"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"name": "RMUC2027_Arena", "mesh": 0}],
        "meshes": [{"name": "RMUC2027_Arena_Mesh", "primitives": primitives}],
        "materials": materials,
        "accessors": accessors,
        "bufferViews": buffer_views,
        "buffers": [{"byteLength": len(bin_blob)}],
    }
    json_bytes = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
    while len(json_bytes) % 4 != 0:
        json_bytes += b" "

    total_len = 12 + 8 + len(json_bytes) + 8 + len(bin_blob)
    with open(out_glb, "wb") as f:
        f.write(struct.pack("<4sII", b"glTF", 2, total_len))
        f.write(struct.pack("<II", len(json_bytes), 0x4E4F534A))
        f.write(json_bytes)
        f.write(struct.pack("<II", len(bin_blob), 0x004E4942))
        f.write(bin_blob)


def build_sim_assets(
    step_path: Path = DEFAULT_STEP,
    out_dir: Path = DEFAULT_OUT_DIR,
    force_step: bool = False,
) -> dict[str, Any]:
    """Build merged simulation mesh NPZ, fast web GLB, and metadata JSON."""
    out_dir.mkdir(parents=True, exist_ok=True)
    raw_glb = out_dir / "rmuc2027_arena.glb"
    sim_npz = out_dir / "rmuc2027_sim_mesh.npz"
    web_glb = out_dir / "rmuc2027_arena_web.glb"
    meta_json = out_dir / "rmuc2027_metadata.json"

    if force_step or not raw_glb.exists():
        step_to_raw_glb(step_path, raw_glb)

    t0 = time.time()
    print(f"[rmuc2027_map] Extracting & merging geometry from {raw_glb} ...", flush=True)
    with open(raw_glb, "rb") as f:
        magic, ver, length = struct.unpack("<4sII", f.read(12))
        assert magic == b"glTF", "Not a GLB file"
        clen, _ = struct.unpack("<II", f.read(8))
        g = json.loads(f.read(clen))
        blen, _ = struct.unpack("<II", f.read(8))
        blob = f.read(blen)

    def read_acc(idx: int) -> np.ndarray:
        acc = g["accessors"][idx]
        bv = g["bufferViews"][acc["bufferView"]]
        off = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
        ctype = {5126: np.float32, 5125: np.uint32, 5123: np.uint16, 5121: np.uint8}[acc["componentType"]]
        ncomp = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}[acc["type"]]
        arr = np.frombuffer(blob, dtype=ctype, count=acc["count"] * ncomp, offset=off)
        return arr.reshape(acc["count"], ncomp) if ncomp > 1 else arr

    nodes = g["nodes"]
    meshes = g["meshes"]
    mats = g["materials"]

    # Accumulate flat triangles for GPU VBO, C99 BVH, and web GLB (merged by quantized material)
    all_tri_pos: list[np.ndarray] = []     # (K*3, 3) float32
    all_tri_nrm: list[np.ndarray] = []     # (K*3, 3) float32
    all_tri_col: list[np.ndarray] = []     # (K*3, 3) float32
    all_tri_em: list[np.ndarray] = []      # (K*3,) float32
    all_tri_cat: list[np.ndarray] = []     # (K,) uint8
    web_groups: dict[tuple[float, float, float, int], list[tuple[np.ndarray, np.ndarray]]] = defaultdict(list)

    # Track exact bounds of key semantic groups
    cat_min: dict[int, np.ndarray] = {}
    cat_max: dict[int, np.ndarray] = {}
    base_red_pts: dict[str, list[np.ndarray]] = {"plus_x": [], "minus_x": []}

    def update_bounds(cat: int, pts: np.ndarray) -> None:
        mn = pts.min(axis=0)
        mx = pts.max(axis=0)
        if cat not in cat_min:
            cat_min[cat] = mn.copy()
            cat_max[cat] = mx.copy()
        else:
            cat_min[cat] = np.minimum(cat_min[cat], mn)
            cat_max[cat] = np.maximum(cat_max[cat], mx)

    def walk(idx: int, M_parent: np.ndarray, pref: str = "") -> None:
        n = nodes[idx]
        name = n.get("name", "")
        p = f"{pref}/{name}" if pref else name
        M = M_parent @ _node_mat(n)
        if "mesh" in n:
            R_mat = M[:3, :3]
            # Inverse-transpose for normals
            try:
                N_mat = np.linalg.inv(R_mat).T
            except np.linalg.LinAlgError:
                N_mat = R_mat
            ms = meshes[n["mesh"]]
            for pr in ms["primitives"]:
                if "POSITION" not in pr["attributes"]:
                    continue
                pos_l = read_acc(pr["attributes"]["POSITION"]).astype(np.float64)
                pw = (pos_l @ R_mat.T) + M[:3, 3]
                pa = _gltf_to_arena(pw)

                if "NORMAL" in pr["attributes"]:
                    nrm_l = read_acc(pr["attributes"]["NORMAL"]).astype(np.float64)
                    nw = nrm_l @ N_mat.T
                    na = _gltf_normals_to_arena(nw)
                else:
                    na = np.zeros_like(pa)
                    na[:, 2] = 1.0

                if "indices" in pr:
                    ind = read_acc(pr["indices"]).astype(np.int64)
                    n_tri = len(ind) // 3
                    if n_tri == 0:
                        continue
                    ind = ind[: n_tri * 3]
                    tp = pa[ind]
                    tn = na[ind]
                else:
                    n_tri = len(pa) // 3
                    if n_tri == 0:
                        continue
                    tp = pa[: n_tri * 3]
                    tn = na[: n_tri * 3]

                # Filter degenerate triangles (zero area)
                tri3 = tp.reshape(n_tri, 3, 3)
                e1 = tri3[:, 1] - tri3[:, 0]
                e2 = tri3[:, 2] - tri3[:, 0]
                cross = np.cross(e1, e2)
                area2 = np.sum(cross * cross, axis=1)
                valid = area2 > 1e-12
                if not np.any(valid):
                    continue
                if not np.all(valid):
                    tri3 = tri3[valid]
                    tn = tn.reshape(n_tri, 3, 3)[valid].reshape(-1, 3)
                    tp = tri3.reshape(-1, 3)
                    n_tri = len(tri3)

                col = (0.55, 0.55, 0.55)
                if "material" in pr:
                    c = mats[pr["material"]].get("pbrMetallicRoughness", {}).get("baseColorFactor")
                    if c:
                        col = (float(c[0]), float(c[1]), float(c[2]))

                is_red = col[0] > 0.72 and col[1] < 0.22 and col[2] < 0.22
                is_base = ("_26_082500:1" in p) or ("_26_082500:2" in p)
                cat = _classify_path(p, is_red)
                # Emissive glow on Base red lamp bars!
                is_lamp = 1 if (is_base and is_red) else 0
                if is_lamp:
                    key = "plus_x" if "_26_082500:1" in p else "minus_x"
                    base_red_pts[key].append(tp)

                update_bounds(cat, tp)
                all_tri_pos.append(tp)
                all_tri_nrm.append(tn)
                all_tri_col.append(np.broadcast_to(np.array(col, dtype=np.float32), (n_tri * 3, 3)).copy())
                all_tri_em.append(np.full(n_tri * 3, float(is_lamp), dtype=np.float32))
                all_tri_cat.append(np.full(n_tri, cat, dtype=np.uint8))

                # Quantize color for web GLB merging (~41 draw calls total)
                qkey = (round(col[0], 2), round(col[1], 2), round(col[2], 2), is_lamp)
                # For web GLB, keep full detail on pads, bases, and tower; skip ultra-tiny sub-2mm clutter triangles elsewhere
                if cat in (CAT_PAD_1, CAT_PAD_2, CAT_BASE_PLUS_X, CAT_BASE_MINUS_X, CAT_BASE_PLUS_X_ARMOR, CAT_BASE_MINUS_X_ARMOR, CAT_FLOOR):
                    web_groups[qkey].append((tp, tn))
                else:
                    # Keep triangles >= 4 mm^2 (cuts tiny screw threads in half for snappy browser FPS)
                    big = area2[valid] >= 1.6e-5
                    if np.any(big):
                        web_groups[qkey].append((
                            tri3[big].reshape(-1, 3),
                            tn.reshape(n_tri, 3, 3)[big].reshape(-1, 3),
                        ))

        for ch in n.get("children", []):
            walk(ch, M, p)

    for r in g["scenes"][0]["nodes"]:
        walk(r, np.eye(4, dtype=np.float64))

    verts = np.vstack(all_tri_pos).astype(np.float32)
    norms = np.vstack(all_tri_nrm).astype(np.float32)
    colors = np.vstack(all_tri_col).astype(np.float32)
    emissive = np.concatenate(all_tri_em).astype(np.float32)
    tri_cat = np.concatenate(all_tri_cat).astype(np.uint8)
    n_total_tris = len(tri_cat)
    print(f"[rmuc2027_map] Merged {n_total_tris:,} valid triangles in {time.time() - t0:.1f}s", flush=True)

    np.savez(
        sim_npz,
        verts=verts,
        norms=norms,
        colors=colors,
        emissive=emissive,
        tri_cat=tri_cat,
    )
    print(f"[rmuc2027_map] Wrote {sim_npz} ({sim_npz.stat().st_size / 1e6:.1f} MB)", flush=True)

    t_web = time.time()
    _write_merged_web_glb(web_glb, web_groups)
    print(f"[rmuc2027_map] Wrote {web_glb} ({web_glb.stat().st_size / 1e6:.1f} MB, {len(web_groups)} materials) in {time.time() - t_web:.1f}s", flush=True)

    # Extract exact metadata for pads, bases, and base armor plates
    def bbox_info(cat: int) -> dict[str, Any]:
        mn = cat_min[cat].tolist()
        mx = cat_max[cat].tolist()
        ctr = [0.5 * (mn[i] + mx[i]) for i in range(3)]
        sz = [mx[i] - mn[i] for i in range(3)]
        return {
            "min": [round(x, 4) for x in mn],
            "max": [round(x, 4) for x in mx],
            "center": [round(x, 4) for x in ctr],
            "size": [round(x, 4) for x in sz],
        }

    def extract_front_armor(key: str, facing_sign_x: float) -> dict[str, Any]:
        pts = np.vstack(base_red_pts[key])
        top = pts[pts[:, 2] > 0.95]
        cx, cy = float(top[:, 0].mean()), float(top[:, 1].mean())
        # Select the front-facing armor plate (closest to arena center X=0)
        if facing_sign_x < 0:
            # Base +X, facing -X -> smallest X
            front = top[top[:, 0] < cx - 0.10]
            normal = [-1.0, 0.0, 0.0]
        else:
            # Base -X, facing +X -> largest X
            front = top[top[:, 0] > cx + 0.10]
            normal = [1.0, 0.0, 0.0]
        mn = front.min(axis=0)
        mx = front.max(axis=0)
        fc = 0.5 * (mn + mx)
        return {
            "center": [round(float(fc[0]), 4), round(float(fc[1]), 4), round(float(fc[2]), 4)],
            "normal": normal,
            "min": [round(float(x), 4) for x in mn],
            "max": [round(float(x), 4) for x in mx],
            "size": [round(float(x), 4) for x in (mx - mn)],
        }

    pad1 = bbox_info(CAT_PAD_1)
    pad2 = bbox_info(CAT_PAD_2)
    base_px = bbox_info(CAT_BASE_PLUS_X)
    base_mx = bbox_info(CAT_BASE_MINUS_X)
    armor_px = extract_front_armor("plus_x", -1.0)
    armor_mx = extract_front_armor("minus_x", +1.0)

    # Compute exact yaw (CW deg from +X, matching Betaflight / mission_sim.py convention: yaw_cw = -atan2(dy, dx))
    def yaw_cw_deg(src_xy: list[float], dst_xy: list[float]) -> float:
        ang = -math.degrees(math.atan2(dst_xy[1] - src_xy[1], dst_xy[0] - src_xy[0]))
        return round(ang % 360.0, 2)

    p1_top = [pad1["center"][0], pad1["center"][1], round(pad1["max"][2] + 0.033, 4)]
    p2_top = [pad2["center"][0], pad2["center"][1], round(pad2["max"][2] + 0.033, 4)]

    def ground_spawn_z(x_q: float, y_q: float, radius: float = 0.08) -> float:
        t3 = verts.reshape(-1, 3, 3)
        x_mn = t3[:, :, 0].min(axis=1)
        x_mx = t3[:, :, 0].max(axis=1)
        y_mn = t3[:, :, 1].min(axis=1)
        y_mx = t3[:, :, 1].max(axis=1)
        z_mx = t3[:, :, 2].max(axis=1)
        mask = (
            (x_mn <= x_q + radius)
            & (x_mx >= x_q - radius)
            & (y_mn <= y_q + radius)
            & (y_mx >= y_q - radius)
            & (z_mx < 1.20)
        )
        z_surf = float(z_mx[mask].max()) if np.any(mask) else 0.0
        return round(max(0.0, z_surf) + 0.033, 4)

    x_3m = round(armor_px["center"][0] - 2.8, 4)
    x_5m = round(armor_px["center"][0] - 4.5, 4)
    p20_spawn = [-8.8, -1.2, ground_spawn_z(-8.8, -1.2)]

    presets = {
        "cross_arena_20m_to_base_plus_x": {
            "label": "全场20m纯自主跨场进攻：己方后场(-8.8,-1.2) → +X基地 (20.3m)",
            "spawn_pos": p20_spawn,
            "spawn_yaw_deg": 0.0,
            "target_base": "plus_x",
            "target_armor": armor_px,
            "distance_m": round(math.hypot(armor_px["center"][0] - p20_spawn[0], armor_px["center"][1] - p20_spawn[1]), 2),
            "description": "从己方后场起飞区 (-8.8, -1.2) 纯自主起飞、沿南侧走廊绕越中心塔飞越 20.3 m 抵达 +X 敌方基地并完成连续复撞。",
        },
        "cross_arena_pad2_to_base_plus_x": {
            "label": "跨场绕塔进攻：起飞降落点:2 → +X基地 (12.75m，默认)",
            "spawn_pos": p2_top,
            "spawn_yaw_deg": yaw_cw_deg(p2_top[:2], armor_px["center"][:2]),
            "target_base": "plus_x",
            "target_armor": armor_px,
            "distance_m": round(math.hypot(armor_px["center"][0] - p2_top[0], armor_px["center"][1] - p2_top[1]), 2),
            "description": "从 -X 侧中心塔起飞降落点:2 (Z=1.64m) 起飞，跨越中心塔遮挡进攻 +X 敌方基地上层装甲板。",
        },
        "same_side_pad1_to_base_plus_x": {
            "label": "同侧直视进攻：起飞降落点:1 → +X基地 (10.5m)",
            "spawn_pos": p1_top,
            "spawn_yaw_deg": yaw_cw_deg(p1_top[:2], armor_px["center"][:2]),
            "target_base": "plus_x",
            "target_armor": armor_px,
            "distance_m": round(math.hypot(armor_px["center"][0] - p1_top[0], armor_px["center"][1] - p1_top[1]), 2),
            "description": "从 +X 侧中心塔起飞降落点:1 (Z=1.64m) 起飞，直视进攻 +X 基地。",
        },
        "same_side_pad2_to_base_minus_x": {
            "label": "同侧直视进攻：起飞降落点:2 → -X基地 (10.5m)",
            "spawn_pos": p2_top,
            "spawn_yaw_deg": yaw_cw_deg(p2_top[:2], armor_mx["center"][:2]),
            "target_base": "minus_x",
            "target_armor": armor_mx,
            "distance_m": round(math.hypot(armor_mx["center"][0] - p2_top[0], armor_mx["center"][1] - p2_top[1]), 2),
            "description": "从 -X 侧中心塔起飞降落点:2 (Z=1.64m) 起飞，直视进攻 -X 基地。",
        },
        "midrange_base_plus_x_3m": {
            "label": "基地前近距闭环验证：+X基地前方 2.8m 起飞",
            "spawn_pos": [x_3m, 0.0, ground_spawn_z(x_3m, 0.0)],
            "spawn_yaw_deg": 0.0,
            "target_base": "plus_x",
            "target_armor": armor_px,
            "distance_m": 2.8,
            "description": "在 +X 基地正前方 2.8m 地面起飞，快速验证视觉识别、逼近、撞击、恢复后退复击、反乌龟与低电降落全流程。",
        },
        "midrange_base_plus_x_5m_search": {
            "label": "基地前背向搜索验证：+X基地前方 4.5m（背向150°）",
            "spawn_pos": [x_5m, 0.25, ground_spawn_z(x_5m, 0.25)],
            "spawn_yaw_deg": 150.0,
            "target_base": "plus_x",
            "target_armor": armor_px,
            "distance_m": 4.5,
            "description": "在 +X 基地前方 4.5m 背向起飞，验证 360° 航向搜索锁目标与视觉闭环攻击。",
        },
    }

    metadata = {
        "step_source": str(step_path),
        "arena_shift_m": [ARENA_SHIFT_X, ARENA_SHIFT_Y, ARENA_SHIFT_Z],
        "arena_bounds_m": {
            "x": [-14.0, 14.0],
            "y": [-8.0, 8.0],
            "z": [0.0, 3.8],
        },
        "triangle_count": int(n_total_tris),
        "takeoff_pads": {
            "pad_1": pad1,
            "pad_2": pad2,
        },
        "bases": {
            "plus_x": {**base_px, "front_upper_armor": armor_px},
            "minus_x": {**base_mx, "front_upper_armor": armor_mx},
        },
        "default_preset": "cross_arena_pad2_to_base_plus_x",
        "presets": presets,
    }
    meta_json.write_text(json.dumps(metadata, ensure_ascii=False, indent=2))
    print(f"[rmuc2027_map] Wrote {meta_json}", flush=True)
    return metadata


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description="Build RMUC 2027 simulation assets from STEP")
    ap.add_argument("--step", type=Path, default=DEFAULT_STEP)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT_DIR)
    ap.add_argument("--force-step", action="store_true")
    args = ap.parse_args()
    meta = build_sim_assets(args.step, args.out, force_step=args.force_step)
    print(json.dumps(meta["presets"], ensure_ascii=False, indent=2))
