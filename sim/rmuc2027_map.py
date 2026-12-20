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
CAT_OUTPOST_PLUS_X = 9
CAT_OUTPOST_MINUS_X = 10
CAT_OUTPOST_PLUS_X_ARMOR = 11
CAT_OUTPOST_MINUS_X_ARMOR = 12

# RMUC official rule: Outpost middle armor rotates at 0.8*pi rad/s (0.4 rev/s, 2.5 s/rev)
OUTPOST_ROTATION_RAD_S = 0.8 * math.pi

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
    CAT_OUTPOST_PLUS_X: "outpost_plus_x",
    CAT_OUTPOST_MINUS_X: "outpost_minus_x",
    CAT_OUTPOST_PLUS_X_ARMOR: "outpost_plus_x_armor",
    CAT_OUTPOST_MINUS_X_ARMOR: "outpost_minus_x_armor",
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
    if "/0005:2/" in path or path.endswith("/0005:2"):
        return CAT_OUTPOST_PLUS_X
    if "/0005:1/" in path or path.endswith("/0005:1"):
        return CAT_OUTPOST_MINUS_X
    if "0_0002_ASM" in path:
        return CAT_TOWER
    if "/_0001:1" in path and path.endswith("_0001:1"):
        return CAT_FLOOR
    return CAT_OBSTACLE


def _write_merged_web_glb(
    out_glb: Path,
    groups: dict[tuple[float, float, float, int], list[tuple[np.ndarray, np.ndarray]]],
    extra_nodes: list[dict[str, Any]] | None = None,
) -> None:
    """Write a fast material-merged glTF 2.0 binary (Y-up meters, Arena-centered) with rotating nodes."""
    # Arena Z-up (x, y, z) -> glTF Y-up (x, z, -y)
    buf_parts: list[bytes] = []
    buffer_views: list[dict[str, Any]] = []
    accessors: list[dict[str, Any]] = []
    materials: list[dict[str, Any]] = []
    mat_cache: dict[tuple[float, float, float, int], int] = {}
    byte_offset = 0

    def pad4(b: bytes) -> bytes:
        rem = len(b) % 4
        return b if rem == 0 else b + b"\x00" * (4 - rem)

    def get_mat(key: tuple[float, float, float, int]) -> int:
        if key in mat_cache:
            return mat_cache[key]
        r, g_c, b_c, is_em = key
        idx = len(materials)
        mat_def: dict[str, Any] = {
            "name": f"mat_{idx}",
            "pbrMetallicRoughness": {
                "baseColorFactor": [float(r), float(g_c), float(b_c), 1.0],
                "metallicFactor": 0.08,
                "roughnessFactor": 0.72,
            },
            "doubleSided": True,
        }
        if is_em == 1:
            mat_def["emissiveFactor"] = [1.0, 0.12, 0.08]
        elif is_em == 2:
            mat_def["emissiveFactor"] = [0.08, 1.0, 0.14]
        materials.append(mat_def)
        mat_cache[key] = idx
        return idx

    def build_primitives(
        grp_map: dict[tuple[float, float, float, int], list[tuple[np.ndarray, np.ndarray]]]
    ) -> list[dict[str, Any]]:
        nonlocal byte_offset
        prims: list[dict[str, Any]] = []
        for qkey, chunks in sorted(grp_map.items()):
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
            prims.append({
                "attributes": {"POSITION": acc_pos, "NORMAL": acc_nrm},
                "material": get_mat(qkey),
                "mode": 4,
            })
        return prims

    nodes: list[dict[str, Any]] = [{"name": "RMUC2027_Arena", "mesh": 0}]
    meshes: list[dict[str, Any]] = [{"name": "RMUC2027_Arena_Mesh", "primitives": build_primitives(groups)}]
    for en in (extra_nodes or []):
        m_idx = len(meshes)
        meshes.append({"name": en["name"] + "_Mesh", "primitives": build_primitives(en["groups"])})
        nd: dict[str, Any] = {"name": en["name"], "mesh": m_idx}
        if "translation" in en:
            nd["translation"] = [float(x) for x in en["translation"]]
        nodes.append(nd)

    bin_blob = b"".join(buf_parts)
    gltf = {
        "asset": {"version": "2.0", "generator": "rmuc2027_map.py"},
        "scene": 0,
        "scenes": [{"nodes": list(range(len(nodes)))}],
        "nodes": nodes,
        "meshes": meshes,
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
    # Buffer Outpost primitives so we can compute exact rotation axis and split rotating rotor vs static pillar
    outpost_raw_prims: dict[str, list[tuple[np.ndarray, np.ndarray, tuple[float, float, float], str, np.ndarray]]] = {
        "plus_x": [],
        "minus_x": [],
    }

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
                outpost_key = None
                if "/0005:2/" in p or p.endswith("/0005:2"):
                    outpost_key = "plus_x"
                elif "/0005:1/" in p or p.endswith("/0005:1"):
                    outpost_key = "minus_x"

                if outpost_key is not None:
                    outpost_raw_prims[outpost_key].append((tp, tn, col, p, area2[valid]))
                    continue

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

    # Process both Outposts: extract exact rotation axis & 3 armor poses, split rotating middle rotor
    # (Z in [1.25, 1.65], r_max > 0.205) from static pillar/top, and mark armor LED bars emissive.
    outpost_meta: dict[str, dict[str, Any]] = {}
    outpost_rotor_arrays: dict[str, dict[str, np.ndarray]] = {}
    web_rotor_nodes: list[dict[str, Any]] = []
    for okey in ("plus_x", "minus_x"):
        prims = outpost_raw_prims[okey]
        if not prims:
            continue
        cat_static = CAT_OUTPOST_PLUS_X if okey == "plus_x" else CAT_OUTPOST_MINUS_X
        cat_armor = CAT_OUTPOST_PLUS_X_ARMOR if okey == "plus_x" else CAT_OUTPOST_MINUS_X_ARMOR

        # 1. Estimate rough XY center, then find exact circumcenter of the 3 outer armor red LED clusters
        all_op_pts = np.vstack([tp for tp, _, _, _, _ in prims])
        cx0 = float(0.5 * (all_op_pts[:, 0].min() + all_op_pts[:, 0].max()))
        cy0 = float(0.5 * (all_op_pts[:, 1].min() + all_op_pts[:, 1].max()))
        red_outer_list: list[np.ndarray] = []
        green_pts_list: list[np.ndarray] = []
        board_pts_list: list[np.ndarray] = []
        for tp, _, col, pstr, _ in prims:
            is_red = col[0] > 0.72 and col[1] < 0.22 and col[2] < 0.22
            is_grn = col[1] > 0.75 and col[0] < 0.20 and col[2] < 0.20
            if is_red and float(tp[:, 2].mean()) > 1.28:
                rad = np.hypot(tp[:, 0] - cx0, tp[:, 1] - cy0)
                if float(rad.min()) > 0.18:
                    red_outer_list.append(tp)
            if is_grn:
                green_pts_list.append(tp)
            if "0:1:1:16" in pstr and float(tp[:, 2].max()) < 1.65:
                board_pts_list.append(tp)

        red_outer = np.vstack(red_outer_list)
        # 3 stepped-height Z bands of the RMUC 2027 outpost armors
        z_bands = [("low", 1.30, 1.41), ("mid", 1.41, 1.51), ("high", 1.51, 1.62)]
        armor_led_ctrs: list[np.ndarray] = []
        for _, z_lo, z_hi in z_bands:
            sub = red_outer[(red_outer[:, 2] >= z_lo) & (red_outer[:, 2] < z_hi)]
            armor_led_ctrs.append(sub.mean(axis=0))
        p1, p2, p3 = [c[:2].astype(np.float64) for c in armor_led_ctrs]
        A_circ = np.array([2.0 * (p2 - p1), 2.0 * (p3 - p1)], dtype=np.float64)
        b_circ = np.array([float(np.dot(p2, p2) - np.dot(p1, p1)), float(np.dot(p3, p3) - np.dot(p1, p1))], dtype=np.float64)
        axis_xy = np.linalg.solve(A_circ, b_circ)
        ax, ay = float(axis_xy[0]), float(axis_xy[1])

        # Compute exact armor plate metadata (center, outward normal, radius, angle0, width, height, tilt)
        board_pts_all = np.vstack(board_pts_list) if board_pts_list else red_outer
        armors_info: list[dict[str, Any]] = []
        for aname, z_lo, z_hi in z_bands:
            led_sub = red_outer[(red_outer[:, 2] >= z_lo) & (red_outer[:, 2] < z_hi)]
            c_led = led_sub.mean(axis=0).astype(np.float64)
            # Match corresponding armor backing board by closest Z/angle
            ang_led = math.atan2(c_led[1] - ay, c_led[0] - ax)
            b_angs = np.arctan2(board_pts_all[:, 1] - ay, board_pts_all[:, 0] - ax)
            d_ang = np.abs(np.arctan2(np.sin(b_angs - ang_led), np.cos(b_angs - ang_led)))
            b_sub = board_pts_all[d_ang < math.radians(35.0)]
            pts_fit = b_sub if len(b_sub) >= 12 else led_sub
            c_arm = pts_fit.mean(axis=0).astype(np.float64)
            _, _, vt = np.linalg.svd(pts_fit - c_arm, full_matrices=False)
            nrm = vt[2].astype(np.float64)
            if nrm[0] * (c_arm[0] - ax) + nrm[1] * (c_arm[1] - ay) < 0.0:
                nrm = -nrm
            nrm /= max(1e-9, float(np.linalg.norm(nrm)))
            u_tan = np.cross(np.array([0.0, 0.0, 1.0]), nrm)
            u_tan /= max(1e-9, float(np.linalg.norm(u_tan)))
            u_up = np.cross(nrm, u_tan)
            u_up /= max(1e-9, float(np.linalg.norm(u_up)))
            pw = (pts_fit - c_arm) @ u_tan
            ph = (pts_fit - c_arm) @ u_up
            # Use LED face center (exact front surface of armor where red bars sit)
            r_xy = float(math.hypot(c_led[0] - ax, c_led[1] - ay))
            ang0 = float(math.atan2(c_led[1] - ay, c_led[0] - ax))
            armors_info.append({
                "name": aname,
                "center": [round(float(c_led[0]), 4), round(float(c_led[1]), 4), round(float(c_led[2]), 4)],
                "normal": [round(float(nrm[0]), 5), round(float(nrm[1]), 5), round(float(nrm[2]), 5)],
                "radius_m": round(r_xy, 5),
                "angle0_rad": round(ang0, 6),
                "z_m": round(float(c_led[2]), 4),
                "width_m": round(float(pw.max() - pw.min()), 4),
                "height_m": round(float(ph.max() - ph.min()), 4),
                "tilt_deg": round(math.degrees(math.asin(float(np.clip(nrm[2], -1.0, 1.0)))), 2),
            })

        # 2. Split primitives into static outpost vs rotating middle rotor
        rot_pos: list[np.ndarray] = []
        rot_nrm: list[np.ndarray] = []
        rot_col: list[np.ndarray] = []
        rot_em: list[np.ndarray] = []
        rot_cat: list[np.ndarray] = []
        rotor_web_groups: dict[tuple[float, float, float, int], list[tuple[np.ndarray, np.ndarray]]] = defaultdict(list)

        for tp, tn, col, pstr, area2_v in prims:
            n_tri = len(tp) // 3
            tri3 = tp.reshape(n_tri, 3, 3)
            z_mn = float(tp[:, 2].min())
            z_mx = float(tp[:, 2].max())
            rad = np.hypot(tp[:, 0] - ax, tp[:, 1] - ay)
            r_mn = float(rad.min())
            r_mx = float(rad.max())

            is_red = col[0] > 0.72 and col[1] < 0.22 and col[2] < 0.22
            is_grn = col[1] > 0.75 and col[0] < 0.20 and col[2] < 0.20
            is_rotor = (z_mn >= 1.25) and (z_mx <= 1.65) and (r_mx > 0.205)
            is_armor_led = is_rotor and is_red and (z_mn > 1.28) and (r_mn > 0.20)
            is_armor_board = is_rotor and ("0:1:1:16" in pstr)
            is_lamp = 1 if is_armor_led else 0
            web_em = 1 if is_armor_led else (2 if is_grn else 0)
            cat = cat_armor if (is_armor_led or is_armor_board) else cat_static

            update_bounds(cat, tp)
            qkey = (round(col[0], 2), round(col[1], 2), round(col[2], 2), web_em)

            if is_rotor:
                # Store rotor vertices in local axis-centered frame: (x - ax, y - ay, z)
                tp_loc = tp.copy()
                tp_loc[:, 0] -= ax
                tp_loc[:, 1] -= ay
                rot_pos.append(tp_loc)
                rot_nrm.append(tn)
                rot_col.append(np.broadcast_to(np.array(col, dtype=np.float32), (n_tri * 3, 3)).copy())
                rot_em.append(np.full(n_tri * 3, float(is_lamp), dtype=np.float32))
                rot_cat.append(np.full(n_tri, cat, dtype=np.uint8))
                rotor_web_groups[qkey].append((tp_loc, tn))
            else:
                if is_grn:
                    web_groups[qkey].append((tp, tn))
                else:
                    big = area2_v >= 1.6e-5
                    if np.any(big):
                        web_groups[qkey].append((
                            tri3[big].reshape(-1, 3),
                            tn.reshape(n_tri, 3, 3)[big].reshape(-1, 3),
                        ))
                all_tri_pos.append(tp)
                all_tri_nrm.append(tn)
                all_tri_col.append(np.broadcast_to(np.array(col, dtype=np.float32), (n_tri * 3, 3)).copy())
                all_tri_em.append(np.full(n_tri * 3, 0.0, dtype=np.float32))
                all_tri_cat.append(np.full(n_tri, cat, dtype=np.uint8))

        web_rotor_nodes.append({
            "name": f"outpost_rotor_{okey}",
            "translation": [ax, 0.0, -ay],
            "groups": rotor_web_groups,
        })

        outpost_rotor_arrays[okey] = {
            "verts": np.vstack(rot_pos).astype(np.float32),
            "norms": np.vstack(rot_nrm).astype(np.float32),
            "colors": np.vstack(rot_col).astype(np.float32),
            "emissive": np.concatenate(rot_em).astype(np.float32),
            "tri_cat": np.concatenate(rot_cat).astype(np.uint8),
            "axis": np.array([ax, ay, 0.0], dtype=np.float32),
        }
        print(
            f"[rmuc2027_map] Outpost {okey}: axis=({ax:+.4f},{ay:+.4f}), "
            f"rotor_tris={len(outpost_rotor_arrays[okey]['tri_cat']):,}, "
            f"armors_z={[a['z_m'] for a in armors_info]}",
            flush=True,
        )
        grn_ctr = np.vstack(green_pts_list).mean(axis=0).tolist() if green_pts_list else [ax, ay, 1.6865]
        mn_op = all_op_pts.min(axis=0).tolist()
        mx_op = all_op_pts.max(axis=0).tolist()
        outpost_meta[okey] = {
            "min": [round(float(x), 4) for x in mn_op],
            "max": [round(float(x), 4) for x in mx_op],
            "center": [round(ax, 4), round(ay, 4), round(0.5 * (mn_op[2] + mx_op[2]), 4)],
            "axis_xy": [round(ax, 5), round(ay, 5)],
            "rotation_rad_s": round(OUTPOST_ROTATION_RAD_S, 6),
            "green_light": [round(float(x), 4) for x in grn_ctr],
            "armors": armors_info,
        }

    verts = np.vstack(all_tri_pos).astype(np.float32)
    norms = np.vstack(all_tri_nrm).astype(np.float32)
    colors = np.vstack(all_tri_col).astype(np.float32)
    emissive = np.concatenate(all_tri_em).astype(np.float32)
    tri_cat = np.concatenate(all_tri_cat).astype(np.uint8)
    n_total_tris = len(tri_cat)
    print(f"[rmuc2027_map] Merged {n_total_tris:,} static arena triangles in {time.time() - t0:.1f}s", flush=True)

    npz_payload: dict[str, np.ndarray] = {
        "verts": verts,
        "norms": norms,
        "colors": colors,
        "emissive": emissive,
        "tri_cat": tri_cat,
    }
    for okey, rdict in outpost_rotor_arrays.items():
        for field, arr in rdict.items():
            npz_payload[f"outpost_{okey}_{field}"] = arr

    np.savez(sim_npz, **npz_payload)
    print(f"[rmuc2027_map] Wrote {sim_npz} ({sim_npz.stat().st_size / 1e6:.1f} MB)", flush=True)

    t_web = time.time()
    _write_merged_web_glb(web_glb, web_groups, extra_nodes=web_rotor_nodes)
    print(f"[rmuc2027_map] Wrote {web_glb} ({web_glb.stat().st_size / 1e6:.1f} MB, {len(web_groups)} materials, {len(web_rotor_nodes)} rotating outpost nodes) in {time.time() - t_web:.1f}s", flush=True)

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

    # Outpost nominal target descriptors (axis center at middle armor height Z~1.46m)
    op_px = outpost_meta["plus_x"]
    op_mx = outpost_meta["minus_x"]
    op_px_z = round(float(np.mean([a["z_m"] for a in op_px["armors"]])), 4)
    op_mx_z = round(float(np.mean([a["z_m"] for a in op_mx["armors"]])), 4)
    op_px_target = {
        "center": [round(op_px["axis_xy"][0], 4), round(op_px["axis_xy"][1], 4), op_px_z],
        "normal": [-1.0, 0.0, 0.0],
        "radius_m": op_px["armors"][0]["radius_m"],
        "armors": op_px["armors"],
    }
    op_mx_target = {
        "center": [round(op_mx["axis_xy"][0], 4), round(op_mx["axis_xy"][1], 4), op_mx_z],
        "normal": [1.0, 0.0, 0.0],
        "radius_m": op_mx["armors"][0]["radius_m"],
        "armors": op_mx["armors"],
    }
    op_px_3m_x = round(op_px["axis_xy"][0] - 2.8, 4)
    op_px_3m_y = round(op_px["axis_xy"][1], 4)
    op_mx_3m_x = round(op_mx["axis_xy"][0] + 2.8, 4)
    op_mx_3m_y = round(op_mx["axis_xy"][1], 4)

    presets = {
        "cross_arena_20m_to_base_plus_x": {
            "label": "全场20m纯自主跨场进攻：己方后场(-8.8,-1.2) → +X基地 (20.3m)",
            "spawn_pos": p20_spawn,
            "spawn_yaw_deg": 0.0,
            "target_type": "base",
            "target_base": "plus_x",
            "target_armor": armor_px,
            "distance_m": round(math.hypot(armor_px["center"][0] - p20_spawn[0], armor_px["center"][1] - p20_spawn[1]), 2),
            "description": "从己方后场起飞区 (-8.8, -1.2) 纯自主起飞、沿南侧走廊绕越中心塔飞越 20.3 m 抵达 +X 敌方基地并完成连续复撞。",
        },
        "cross_arena_pad2_to_base_plus_x": {
            "label": "跨场绕塔进攻：起飞降落点:2 → +X基地 (12.75m，默认)",
            "spawn_pos": p2_top,
            "spawn_yaw_deg": yaw_cw_deg(p2_top[:2], armor_px["center"][:2]),
            "target_type": "base",
            "target_base": "plus_x",
            "target_armor": armor_px,
            "distance_m": round(math.hypot(armor_px["center"][0] - p2_top[0], armor_px["center"][1] - p2_top[1]), 2),
            "description": "从 -X 侧中心塔起飞降落点:2 (Z=1.64m) 起飞，跨越中心塔遮挡进攻 +X 敌方基地上层装甲板。",
        },
        "same_side_pad1_to_base_plus_x": {
            "label": "同侧直视进攻：起飞降落点:1 → +X基地 (10.5m)",
            "spawn_pos": p1_top,
            "spawn_yaw_deg": yaw_cw_deg(p1_top[:2], armor_px["center"][:2]),
            "target_type": "base",
            "target_base": "plus_x",
            "target_armor": armor_px,
            "distance_m": round(math.hypot(armor_px["center"][0] - p1_top[0], armor_px["center"][1] - p1_top[1]), 2),
            "description": "从 +X 侧中心塔起飞降落点:1 (Z=1.64m) 起飞，直视进攻 +X 基地。",
        },
        "same_side_pad2_to_base_minus_x": {
            "label": "同侧直视进攻：起飞降落点:2 → -X基地 (10.5m)",
            "spawn_pos": p2_top,
            "spawn_yaw_deg": yaw_cw_deg(p2_top[:2], armor_mx["center"][:2]),
            "target_type": "base",
            "target_base": "minus_x",
            "target_armor": armor_mx,
            "distance_m": round(math.hypot(armor_mx["center"][0] - p2_top[0], armor_mx["center"][1] - p2_top[1]), 2),
            "description": "从 -X 侧中心塔起飞降落点:2 (Z=1.64m) 起飞，直视进攻 -X 基地。",
        },
        "midrange_base_plus_x_3m": {
            "label": "基地前近距闭环验证：+X基地前方 2.8m 起飞",
            "spawn_pos": [x_3m, 0.0, ground_spawn_z(x_3m, 0.0)],
            "spawn_yaw_deg": 0.0,
            "target_type": "base",
            "target_base": "plus_x",
            "target_armor": armor_px,
            "distance_m": 2.8,
            "description": "在 +X 基地正前方 2.8m 地面起飞，快速验证视觉识别、逼近、撞击、恢复后退复击、反乌龟与低电降落全流程。",
        },
        "midrange_base_plus_x_5m_search": {
            "label": "基地前背向搜索验证：+X基地前方 4.5m（背向150°）",
            "spawn_pos": [x_5m, 0.25, ground_spawn_z(x_5m, 0.25)],
            "spawn_yaw_deg": 150.0,
            "target_type": "base",
            "target_base": "plus_x",
            "target_armor": armor_px,
            "distance_m": 4.5,
            "description": "在 +X 基地前方 4.5m 背向起飞，验证 360° 航向搜索锁目标与视觉闭环攻击。",
        },
        "midrange_outpost_plus_x_3m": {
            "label": "前哨站近距旋转装甲进攻：+X前哨站前方 2.8m (0.8π rad/s)",
            "spawn_pos": [op_px_3m_x, op_px_3m_y, ground_spawn_z(op_px_3m_x, op_px_3m_y)],
            "spawn_yaw_deg": 0.0,
            "target_type": "outpost",
            "target_base": "plus_x",
            "target_outpost": "plus_x",
            "target_armor": op_px_target,
            "distance_m": 2.8,
            "description": "在 +X/+Y 前哨站正前方 2.8m 起飞，攻击按比赛规则 0.8π rad/s (0.4 rev/s) 匀速旋转的 3 块前哨站中部装甲板。",
        },
        "same_side_pad1_to_outpost_plus_x": {
            "label": "前哨站同侧起飞进攻：起飞降落点:1 → +X前哨站 (3.53m)",
            "spawn_pos": p1_top,
            "spawn_yaw_deg": yaw_cw_deg(p1_top[:2], op_px["axis_xy"]),
            "target_type": "outpost",
            "target_base": "plus_x",
            "target_outpost": "plus_x",
            "target_armor": op_px_target,
            "distance_m": round(math.hypot(op_px["axis_xy"][0] - p1_top[0], op_px["axis_xy"][1] - p1_top[1]), 2),
            "description": "从中心塔起飞降落点:1 (Z=1.64m) 起飞，直视进攻 +X/+Y 旋转前哨站 (0.8π rad/s)。",
        },
        "midrange_outpost_minus_x_3m": {
            "label": "前哨站近距旋转装甲进攻：-X前哨站前方 2.8m (0.8π rad/s)",
            "spawn_pos": [op_mx_3m_x, op_mx_3m_y, ground_spawn_z(op_mx_3m_x, op_mx_3m_y)],
            "spawn_yaw_deg": 180.0,
            "target_type": "outpost",
            "target_base": "minus_x",
            "target_outpost": "minus_x",
            "target_armor": op_mx_target,
            "distance_m": 2.8,
            "description": "在 -X/-Y 前哨站正前方 2.8m 起飞，攻击按比赛规则 0.8π rad/s 匀速旋转的 3 块前哨站中部装甲板。",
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
        "outposts": outpost_meta,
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
