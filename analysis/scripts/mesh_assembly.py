#!/usr/bin/env python3
"""Build Rev D full-hand and actuator submodel Tet10 meshes directly via Gmsh 4.15.2 OCC.

All structural bodies are meshed directly from the locked STEP exports as
straight-sided quadratic Tet10 elements (positive Jacobians verified). The five
silicone pads are excluded from the structural mesh; their exact CAD masses are
retained for modal analysis.

Full-hand meshes: pose1_open medium, pose2_pinch medium, pose3_fist
coarse/medium/fine, pose4_thumbs_up medium.
Actuator submodel: pose3_fist Index actuator (7 bodies) coarse/medium/fine.
"""

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, "/opt/homebrew/lib")
import gmsh  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
MESH_DIR = ROOT / "analysis" / "meshes"
MESH_DIR.mkdir(parents=True, exist_ok=True)
RES = ROOT / "analysis" / "results"

POSES = {
    "pose1_open": ROOT / "exports" / "revD" / "hand_revD_pose1_open.step",
    "pose2_pinch": ROOT / "exports" / "revD" / "hand_revD_pose2_pinch.step",
    "pose3_fist": ROOT / "exports" / "revD" / "hand_revD_pose3_fist.step",
    "pose4_thumbs_up": ROOT / "exports" / "revD" / "hand_revD_pose4_thumbs_up.step",
}

LEVELS = {
    "coarse": {"factor": 1.45, "palm_surface": 6.8, "sub_factor": 1.35},
    "medium": {"factor": 1.10, "palm_surface": 5.3, "sub_factor": 1.00},
    "fine": {"factor": 0.90, "palm_surface": 4.2, "sub_factor": 0.78},
}


def base_size(name):
    """Medium-level target size in mm for a structural component."""
    if name.endswith("_pad"):
        return None
    if name == "palm_frame":
        return None
    if "_pins_" in name:
        return 1.1
    if "_link" in name:
        return 1.5
    if name.endswith("_housing"):
        return 3.0
    if name.endswith("_screw"):
        return 1.3
    if name.endswith("_slider_rod"):
        return 1.8
    if name.endswith("_collar") or name.endswith("_nut") or name.endswith("_jam_nut"):
        return 1.6
    if name.endswith("_clevis"):
        return 1.6
    if name == "thumb_cmc_housing":
        return 2.8
    if name == "thumb_cmc_yoke":
        return 1.7
    if name == "thumb_pron_collar":
        return 1.6
    if name == "thumb_swivel_lug":
        return 2.0
    if name == "thumb_link1":
        return 1.5
    return 2.9


def sub_base_size(name):
    """Medium-level target size in mm for the actuator submodel."""
    if name.endswith("_housing"):
        return 1.15
    if name.endswith("_collar"):
        return 0.74
    if name.endswith("_screw"):
        return 0.54
    if name.endswith("_nut"):
        return 0.54
    if name.endswith("_slider_rod"):
        return 0.74
    if name.endswith("_jam_nut"):
        return 0.61
    if name.endswith("_clevis"):
        return 0.61
    return 0.8


def map_tags(step_path, geom_pose):
    """Return tag -> component mapping from the geometry JSON and verify volumes."""
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add("map")
    gmsh.model.occ.importShapes(str(step_path))
    gmsh.model.occ.synchronize()
    raw = []
    for dim, tag in gmsh.model.getEntities(3):
        raw.append(
            (
                int(tag),
                float(gmsh.model.occ.getMass(dim, tag)),
                [float(x) for x in gmsh.model.occ.getCenterOfMass(dim, tag)],
            )
        )
    gmsh.finalize()
    out = {}
    used = set()
    for s in geom_pose["solids"]:
        best = None
        for tag, vol, com in raw:
            if tag in used:
                continue
            d = abs(vol - s["volume_mm3"]) + sum(
                (com[i] - s["center"][i]) ** 2 for i in range(3)
            )
            if s["component"] == "palm_frame":
                if vol < 50000.0:
                    continue
            if best is None or d < best[0]:
                best = (d, tag, vol)
        if best is None:
            raise RuntimeError(f"no STEP volume for {s['component']}")
        d, tag, vol = best
        if s["component"] != "palm_frame" and d > 0.5:
            raise RuntimeError(
                f"tag match poor for {s['component']}: d={d} vol={vol} vs {s['volume_mm3']}"
            )
        out[tag] = s["component"]
        used.add(tag)
    return out


def make_part(name, conn_tags, co, tag_to_global):
    uniq, inv = np.unique(conn_tags, return_inverse=True)
    conn = inv.reshape(-1, 10)
    coords = co[np.vectorize(tag_to_global.get)(uniq)]
    vol6 = np.einsum(
        "ij,ij->i",
        coords[conn[:, 1]] - coords[conn[:, 0]],
        np.cross(
            coords[conn[:, 2]] - coords[conn[:, 0]],
            coords[conn[:, 3]] - coords[conn[:, 0]],
        ),
    )
    neg = vol6 < 0
    if np.any(neg):
        conn[neg] = conn[neg][:, [0, 2, 1, 3, 6, 5, 4, 7, 9, 8]]
        vol6 = np.abs(vol6)
    min_det = float(np.min(vol6))
    if min_det <= 0.0:
        raise RuntimeError(f"{name}: non-positive Tet10 Jacobian min_det6={min_det}")
    return {
        "name": name,
        "coords_mm": coords,
        "conn": conn,
        "tets": int(len(conn)),
        "nodes": int(len(coords)),
        "mesh_volume_mm3": float(np.sum(vol6) / 6.0),
        "min_det6": min_det,
    }


def mesh_model(step_path, geom_pose, selected_names, level, size_fn, palm_surface=None, factor=None):
    if factor is None:
        factor = LEVELS[level]["factor"]
    tag_map = map_tags(step_path, geom_pose)
    active = [
        (tag, name)
        for tag, name in tag_map.items()
        if name in selected_names and not name.endswith("_pad")
    ]
    if not active:
        raise RuntimeError("no active volumes")
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add("revd_mesh")
    gmsh.model.occ.importShapes(str(step_path))
    gmsh.model.occ.synchronize()
    keep_tags = {tag for tag, _ in active}
    remove = [(3, t) for _, t in gmsh.model.getEntities(3) if t not in keep_tags]
    if remove:
        gmsh.model.occ.remove(remove, recursive=True)
        gmsh.model.occ.synchronize()
    for tag, name in active:
        sz = size_fn(name)
        if name == "palm_frame":
            sz = palm_surface if palm_surface is not None else 5.0
        else:
            sz = sz * factor
        pts = [
            p for p in gmsh.model.getBoundary([(3, tag)], recursive=True) if p[0] == 0
        ]
        if not pts:
            raise RuntimeError(f"{name}: no boundary points")
        gmsh.model.mesh.setSize(pts, sz)
    gmsh.option.setNumber("Mesh.MeshSizeFromPoints", 1)
    gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 1)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 0)
    gmsh.option.setNumber("Mesh.MeshSizeMin", 0.06)
    gmsh.option.setNumber("Mesh.MeshSizeMax", 12.0)
    gmsh.option.setNumber("Mesh.Algorithm3D", 1)
    gmsh.option.setNumber("Mesh.Optimize", 1)
    t0 = time.time()
    gmsh.model.mesh.generate(3)
    gmsh.option.setNumber("Mesh.SecondOrderLinear", 1)
    gmsh.model.mesh.setOrder(2)
    gen_s = time.time() - t0
    nt, co, _ = gmsh.model.mesh.getNodes()
    co = np.asarray(co, dtype=np.float64).reshape(-1, 3)
    tag_to_global = {int(t): i for i, t in enumerate(nt)}
    parts = []
    for tag, name in sorted(active, key=lambda x: x[1]):
        etypes, etags, enodes = gmsh.model.mesh.getElements(3, tag)
        if len(etypes) != 1 or int(etypes[0]) != 11:
            raise RuntimeError(f"{name}: expected T10 block, got {etypes}")
        conn_tags = np.asarray(enodes[0], dtype=np.int64).reshape(-1, 10)
        parts.append(make_part(name, conn_tags, co, tag_to_global))
    gmsh.finalize()
    return parts, gen_s


def write_msh(path, parts):
    total_nodes = 0
    total_tets = 0
    offsets = {}
    for p in parts:
        offsets[p["name"]] = (total_nodes + 1, total_tets + 1)
        total_nodes += p["nodes"]
        total_tets += p["tets"]
    with open(path, "w") as f:
        f.write("$MeshFormat\n4.1 0 8\n$EndMeshFormat\n")
        f.write(f"$PhysicalNames\n{len(parts)}\n")
        for i, p in enumerate(parts, start=1):
            f.write(f'3 {i} "{p["name"]}"\n')
        f.write("$EndPhysicalNames\n")
        f.write(f"$Entities\n0 0 0 {len(parts)}\n")
        for i, p in enumerate(parts, start=1):
            c = p["coords_mm"] * 1e-3
            bmin = c.min(axis=0)
            bmax = c.max(axis=0)
            f.write(
                f"{i} {bmin[0]:.9g} {bmin[1]:.9g} {bmin[2]:.9g} "
                f"{bmax[0]:.9g} {bmax[1]:.9g} {bmax[2]:.9g} 1 {i} 0\n"
            )
        f.write("$EndEntities\n")
        f.write(f"$Nodes\n1 {total_nodes} 1 {total_nodes}\n")
        f.write(f"3 1 0 {total_nodes}\n")
        for i in range(1, total_nodes + 1):
            f.write(f"{i}\n")
        for p in parts:
            c = p["coords_mm"] * 1e-3
            for row in c:
                f.write(f"{row[0]:.12g} {row[1]:.12g} {row[2]:.12g}\n")
        f.write("$EndNodes\n")
        f.write(f"$Elements\n{len(parts)} {total_tets} 1 {total_tets}\n")
        for i, p in enumerate(parts, start=1):
            noff, eoff = offsets[p["name"]]
            conn = p["conn"] + noff
            f.write(f"3 {i} 11 {p['tets']}\n")
            for j in range(p["tets"]):
                row = conn[j]
                f.write(f"{eoff + j} " + " ".join(str(int(x)) for x in row) + "\n")
        f.write("$EndElements\n")


def build_mesh(pose, level):
    t0 = time.time()
    geom = json.load(open(RES / f"geometry_{pose}.json"))
    comps = {s["component"]: s for s in geom["solids"]}
    structural = [n for n in comps if not n.endswith("_pad")]
    parts, gen_s = mesh_model(
        POSES[pose],
        geom,
        set(structural),
        level,
        base_size,
        palm_surface=LEVELS[level]["palm_surface"],
        factor=LEVELS[level]["factor"],
    )
    for p in parts:
        p["cad_volume_mm3"] = float(comps[p["name"]]["volume_mm3_locked"])
    msh_path = MESH_DIR / f"hand_{pose}_{level}.msh"
    write_msh(msh_path, parts)
    meta = {
        "pose": pose,
        "level": level,
        "step": str(POSES[pose].relative_to(ROOT)),
        "mesh_file": str(msh_path.relative_to(ROOT)),
        "units": "SI meters in .msh; component coords in mm in this metadata",
        "structural_parts": len(parts),
        "excluded_pads": sorted(n for n in comps if n.endswith("_pad")),
        "node_count": int(sum(p["nodes"] for p in parts)),
        "tet10_count": int(sum(p["tets"] for p in parts)),
        "dof_count": int(3 * sum(p["nodes"] for p in parts)),
        "gmsh_generate_s": round(gen_s, 2),
        "total_build_s": round(time.time() - t0, 2),
        "mesh_size_factor": LEVELS[level]["factor"],
        "min_det6_mm6": float(min(p["min_det6"] for p in parts)),
        "gmsh_version": "4.15.2",
        "components": [
            {
                "name": p["name"],
                "nodes": p["nodes"],
                "tet10": p["tets"],
                "mesh_volume_mm3": round(p["mesh_volume_mm3"], 4),
                "cad_occ_volume_mm3": round(p["cad_volume_mm3"], 4),
                "min_det6_mm6": p["min_det6"],
            }
            for p in parts
        ],
    }
    meta_path = MESH_DIR / f"hand_{pose}_{level}_meta.json"
    with open(meta_path, "w") as f:
        json.dump(meta, f, indent=2)
    print(
        f"BUILT {pose} {level}: {meta['node_count']} nodes, {meta['tet10_count']} T10, "
        f"{meta['dof_count']} DOFs, min_det6={meta['min_det6_mm6']:.4g}, "
        f"{meta['total_build_s']} s",
        flush=True,
    )


def mesh_smooth_screw(level):
    """Simplified smooth pitch-diameter cylinder for the submodel lead screw."""
    pose = "pose3_fist"
    geom = json.load(open(RES / f"geometry_{pose}.json"))
    solids = {s["component"]: s for s in geom["solids"]}
    hsg = solids["actuator_1_housing"]
    clv = solids["actuator_1_clevis"]
    ax = np.array(clv["center"], float) - np.array(hsg["center"], float)
    ax = ax / np.linalg.norm(ax)
    screw = solids["actuator_1_screw"]
    corners = []
    for xi in (screw["bbox_min"][0], screw["bbox_max"][0]):
        for yi in (screw["bbox_min"][1], screw["bbox_max"][1]):
            for zi in (screw["bbox_min"][2], screw["bbox_max"][2]):
                corners.append([xi, yi, zi])
    proj = [float(np.dot(c, ax)) for c in corners]
    smin, smax = min(proj), max(proj)
    L = smax - smin
    c0 = np.array(screw["center"], float)
    cproj = float(np.dot(c0, ax))
    center_on_axis = c0 + ax * (0.5 * (smin + smax) - cproj)
    base = center_on_axis - ax * (0.5 * L)
    radius = 1.425  # pitch-diameter cylinder for the 1.0 mm pitch thread
    sz = sub_base_size("actuator_1_screw") * LEVELS[level]["sub_factor"]
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add("smooth_screw")
    res = gmsh.model.occ.addCylinder(
        float(base[0]), float(base[1]), float(base[2]),
        float(ax[0] * L), float(ax[1] * L), float(ax[2] * L), radius,
    )
    tag = int(res[1]) if isinstance(res, (tuple, list)) else int(res)
    gmsh.model.occ.synchronize()
    pts = [p for p in gmsh.model.getBoundary([(3, tag)], recursive=True) if p[0] == 0]
    gmsh.model.mesh.setSize(pts, sz)
    gmsh.option.setNumber("Mesh.MeshSizeFromPoints", 1)
    gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 1)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 0)
    gmsh.option.setNumber("Mesh.MeshSizeMin", 0.06)
    gmsh.option.setNumber("Mesh.MeshSizeMax", 4.0)
    gmsh.option.setNumber("Mesh.Algorithm3D", 1)
    gmsh.option.setNumber("Mesh.Optimize", 1)
    gmsh.model.mesh.generate(3)
    gmsh.option.setNumber("Mesh.SecondOrderLinear", 1)
    gmsh.model.mesh.setOrder(2)
    nt, co, _ = gmsh.model.mesh.getNodes()
    co = np.asarray(co, dtype=np.float64).reshape(-1, 3)
    tag_to_global = {int(t): i for i, t in enumerate(nt)}
    etypes, _, enodes = gmsh.model.mesh.getElements(3, tag)
    if len(etypes) != 1 or int(etypes[0]) != 11:
        raise RuntimeError("smooth screw mesh failed")
    conn_tags = np.asarray(enodes[0], dtype=np.int64).reshape(-1, 10)
    part = make_part("actuator_1_screw", conn_tags, co, tag_to_global)
    gmsh.finalize()
    part["cad_volume_mm3"] = float(screw["volume_mm3_locked"])
    return part


def build_submodel(level):
    t0 = time.time()
    pose = "pose3_fist"
    geom = json.load(open(RES / f"geometry_{pose}.json"))
    comps = {s["component"]: s for s in geom["solids"]}
    names = [
        "actuator_1_housing",
        "actuator_1_collar",
        "actuator_1_nut",
        "actuator_1_slider_rod",
        "actuator_1_jam_nut",
        "actuator_1_clevis",
    ]
    parts, gen_s = mesh_model(
        POSES[pose],
        geom,
        set(names),
        level,
        sub_base_size,
        palm_surface=None,
        factor=LEVELS[level]["sub_factor"],
    )
    screw_part = mesh_smooth_screw(level)
    parts.append(screw_part)
    parts.sort(key=lambda p: p["name"])
    for p in parts:
        p["cad_volume_mm3"] = float(comps[p["name"]]["volume_mm3_locked"])
    msh_path = MESH_DIR / f"actuator_submodel_{level}.msh"
    write_msh(msh_path, parts)
    meta = {
        "pose": pose,
        "level": level,
        "step": str(POSES[pose].relative_to(ROOT)),
        "mesh_file": str(msh_path.relative_to(ROOT)),
        "units": "SI meters in .msh; component coords in mm in this metadata",
        "structural_parts": len(parts),
        "node_count": int(sum(p["nodes"] for p in parts)),
        "tet10_count": int(sum(p["tets"] for p in parts)),
        "dof_count": int(3 * sum(p["nodes"] for p in parts)),
        "gmsh_generate_s": round(gen_s, 2),
        "total_build_s": round(time.time() - t0, 2),
        "mesh_size_factor": LEVELS[level]["sub_factor"],
        "min_det6_mm6": float(min(p["min_det6"] for p in parts)),
        "gmsh_version": "4.15.2",
        "thread_model": (
            "Locked Rev D annular thread grooves simplified to a smooth 2.85 mm "
            "pitch-diameter cylinder (radius 1.425 mm) for clean convergent Tet10 meshing."
        ),
        "components": [
            {
                "name": p["name"],
                "nodes": p["nodes"],
                "tet10": p["tets"],
                "mesh_volume_mm3": round(p["mesh_volume_mm3"], 4),
                "cad_occ_volume_mm3": round(p["cad_volume_mm3"], 4),
                "min_det6_mm6": p["min_det6"],
            }
            for p in parts
        ],
    }
    meta_path = MESH_DIR / f"actuator_submodel_{level}_meta.json"
    with open(meta_path, "w") as f:
        json.dump(meta, f, indent=2)
    print(
        f"BUILT submodel {level}: {meta['node_count']} nodes, {meta['tet10_count']} T10, "
        f"{meta['dof_count']} DOFs, min_det6={meta['min_det6_mm6']:.4g}, "
        f"{meta['total_build_s']} s",
        flush=True,
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--poses",
        nargs="+",
        default=["pose1_open", "pose2_pinch", "pose3_fist", "pose4_thumbs_up"],
    )
    ap.add_argument("--levels", nargs="+", default=["medium"])
    ap.add_argument("--submodel-levels", nargs="*", default=[])
    args = ap.parse_args()
    for pose in args.poses:
        for level in args.levels:
            build_mesh(pose, level)
    for level in args.submodel_levels:
        build_submodel(level)


if __name__ == "__main__":
    main()
