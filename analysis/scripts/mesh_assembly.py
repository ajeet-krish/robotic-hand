#!/usr/bin/env python3
"""Build merged Tet10 assembly meshes from the locked STEP exports.

The palm frame contains a small self-intersecting boolean sliver in the exported
BRep that prevents direct 3D meshing. It is meshed from its exact surface
triangulation, repaired with pymeshfix (local self-intersection cleanup only),
and tetrahedralized with TetGen; all other structural components are meshed
directly by Gmsh. Tactile pads are excluded from the structural mesh and their
mass is retained for modal analysis by the study driver.

Outputs:
  analysis/meshes/hand_<pose>_<level>.msh       (SI units, meters, T10)
  analysis/meshes/hand_<pose>_<level>_meta.json
"""

import argparse
import json
import math
import time
from pathlib import Path

import gmsh
import numpy as np
import pymeshfix
import tetgen

import extract_bom as eb

ROOT = Path(__file__).resolve().parents[2]
MESH_DIR = ROOT / "analysis" / "meshes"
MESH_DIR.mkdir(parents=True, exist_ok=True)

POSES = {
    "pose1_open": ROOT / "exports" / "revC" / "hand_revC_pose1_open.step",
    "pose2_pinch": ROOT / "exports" / "revC" / "hand_revC_pose2_pinch.step",
    "pose3_grasp": ROOT / "exports" / "revC" / "hand_revC_pose3_grasp.step",
}

# Mesh level factors relative to the medium base sizes.
LEVELS = {
    "coarse": {"factor": 1.75, "palm_surface": 6.5, "palm_maxvol": 16.0},
    "medium": {"factor": 1.20, "palm_surface": 5.0, "palm_maxvol": 7.0},
    "fine": {"factor": 0.92, "palm_surface": 3.0, "palm_maxvol": 2.0},
}


def base_size(name):
    """Medium-level target size in mm."""
    if name.endswith("_pad"):
        return None
    if name == "palm_frame":
        return None
    if "_pins_" in name or name.startswith("actuator_pins"):
        return 1.0
    if "_link" in name:
        return 1.25
    if name.endswith("_rod"):
        return 1.4
    if name.endswith("_barrel") or name == "thumb_cmc_housing":
        return 2.5
    if name == "thumb_cmc_yoke":
        return 1.5
    return 2.8


def read_step_raw(step_path):
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add("raw")
    gmsh.model.occ.importShapes(str(step_path))
    gmsh.model.occ.synchronize()
    raw = []
    for dim, tag in gmsh.model.getEntities(3):
        nm = gmsh.model.getEntityName(dim, tag) or ""
        vol = gmsh.model.occ.getMass(dim, tag)
        com = gmsh.model.occ.getCenterOfMass(dim, tag)
        bb = gmsh.model.getBoundingBox(dim, tag)
        raw.append(
            {
                "tag": tag,
                "occ_name": nm,
                "volume_mm3": float(vol),
                "center": [float(c) for c in com],
                "bbox_min": [float(bb[i]) for i in range(3)],
                "bbox_max": [float(bb[i + 3]) for i in range(3)],
            }
        )
    return raw


def signed_vol6(p0, p1, p2, p3):
    a = p1 - p0
    b = p2 - p0
    c = p3 - p0
    return float(np.dot(a, np.cross(b, c)))


def mesh_nonpalm(pose, level):
    """Mesh all non-pad, non-palm solids simultaneously with Gmsh."""
    factor = LEVELS[level]["factor"]
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add(f"{pose}_{level}")
    gmsh.model.occ.importShapes(str(POSES[pose]))
    gmsh.model.occ.synchronize()
    raw = []
    for dim, tag in gmsh.model.getEntities(3):
        nm = gmsh.model.getEntityName(dim, tag) or ""
        vol = gmsh.model.occ.getMass(dim, tag)
        com = gmsh.model.occ.getCenterOfMass(dim, tag)
        bb = gmsh.model.getBoundingBox(dim, tag)
        raw.append(
            {
                "tag": tag,
                "occ_name": nm,
                "volume_mm3": float(vol),
                "center": [float(c) for c in com],
                "bbox_min": [float(bb[i]) for i in range(3)],
                "bbox_max": [float(bb[i + 3]) for i in range(3)],
            }
        )
    comps = eb.classify_volumes(pose, raw)

    remove = []
    active = []
    isolated = []
    # One pin volume has a periodic cylindrical surface that can trip Gmsh's
    # combined mesher at intermediate sizes; mesh it alone for every level so
    # all convergence meshes use the same deterministic strategy.
    isolated_names = {"middle_pins_2"}
    for c in comps:
        name = c["component"]
        sz = base_size(name)
        if sz is None:
            remove.append((3, c["tag"]))
            continue
        if name in isolated_names:
            isolated.append((c, sz * factor))
            remove.append((3, c["tag"]))
            continue
        active.append(c)
    gmsh.model.occ.remove(remove, recursive=True)
    gmsh.model.occ.synchronize()
    # Apply per-point mesh sizes after the OCC removal so every retained volume
    # keeps its deterministic target size.
    for c in active:
        sz = base_size(c["component"]) * factor
        pts = [
            p
            for p in gmsh.model.getBoundary([(3, c["tag"])], recursive=True)
            if p[0] == 0
        ]
        if not pts:
            raise RuntimeError(f"{c['component']}: no boundary points after OCC cleanup")
        gmsh.model.mesh.setSize(pts, sz)
    gmsh.option.setNumber("Mesh.MeshSizeFromPoints", 1)
    gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 1)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 0)
    gmsh.option.setNumber("Mesh.MeshSizeMin", 0.08)
    gmsh.option.setNumber("Mesh.MeshSizeMax", 12.0)
    gmsh.option.setNumber("Mesh.Algorithm3D", 1)
    gmsh.option.setNumber("Mesh.Optimize", 1)
    import os as _os

    if _os.environ.get("HAND_MSH_ALGO"):
        gmsh.option.setNumber("Mesh.Algorithm", int(_os.environ["HAND_MSH_ALGO"]))
    t0 = time.time()
    try:
        gmsh.model.mesh.generate(3)
    except Exception as exc:
        print(
            f"[warn] combined Gmsh meshing failed for {pose} {level}: {exc}; "
            f"falling back to isolated component meshing",
            flush=True,
        )
        gmsh.finalize()
        parts = []
        for c in active:
            parts.append(mesh_single_gmsh(pose, c, base_size(c["component"]) * factor))
        return parts, time.time() - t0
    gmsh.option.setNumber("Mesh.SecondOrderLinear", 1)
    gmsh.model.mesh.setOrder(2)
    gen_s = time.time() - t0

    nt, co, _ = gmsh.model.mesh.getNodes()
    co = np.asarray(co, dtype=np.float64).reshape(-1, 3)
    tag_to_global = {int(t): i for i, t in enumerate(nt)}

    parts = []
    missing = []
    for c in active:
        etypes, etags, enodes = gmsh.model.mesh.getElements(3, c["tag"])
        if len(etypes) == 0:
            missing.append(c)
            continue
        if len(etypes) != 1 or int(etypes[0]) != 11:
            raise RuntimeError(
                f"{c['component']}: expected one T10 block, got {etypes}"
            )
        conn_tags = np.asarray(enodes[0], dtype=np.int64).reshape(-1, 10)
        if len(conn_tags) == 0:
            missing.append(c)
            continue
        parts.append(make_part(c, conn_tags, co, tag_to_global))
    gmsh.finalize()
    for c in missing:
        parts.append(mesh_single_gmsh(pose, c, base_size(c["component"]) * factor))
    for c, sz in isolated:
        parts.append(mesh_single_gmsh(pose, c, sz))
    return parts, gen_s


def make_part(c, conn_tags, co, tag_to_global):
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
    return {
        "name": c["component"],
        "coords_mm": coords,
        "conn": conn,
        "tets": int(len(conn)),
        "nodes": int(len(coords)),
        "mesh_volume_mm3": float(np.sum(vol6) / 6.0),
        "cad_volume_mm3": float(c["volume_mm3"]),
        "min_det6": float(np.min(vol6)),
    }


def mesh_single_gmsh(pose, target, size_mm):
    """Fallback: mesh one component in an isolated Gmsh model."""
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add(target["component"])
    gmsh.model.occ.importShapes(str(POSES[pose]))
    gmsh.model.occ.synchronize()
    best = None
    for dim, tag in gmsh.model.getEntities(3):
        vol = gmsh.model.occ.getMass(dim, tag)
        com = gmsh.model.occ.getCenterOfMass(dim, tag)
        d = abs(vol - target["volume_mm3"]) + sum(
            (com[i] - target["center"][i]) ** 2 for i in range(3)
        )
        if best is None or d < best[0]:
            best = (d, tag)
    ptag = best[1]
    gmsh.model.occ.remove(
        [(3, t) for _, t in gmsh.model.getEntities(3) if t != ptag], recursive=True
    )
    gmsh.model.occ.synchronize()
    pts = [p for p in gmsh.model.getBoundary([(3, ptag)], recursive=True) if p[0] == 0]
    gmsh.model.mesh.setSize(pts, size_mm)
    gmsh.option.setNumber("Mesh.MeshSizeFromPoints", 1)
    gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 1)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 0)
    gmsh.option.setNumber("Mesh.MeshSizeMin", 0.08)
    gmsh.option.setNumber("Mesh.MeshSizeMax", max(2.0, size_mm))
    gmsh.option.setNumber("Mesh.Algorithm3D", 1)
    gmsh.option.setNumber("Mesh.Optimize", 1)
    gmsh.model.mesh.generate(3)
    gmsh.option.setNumber("Mesh.SecondOrderLinear", 1)
    gmsh.model.mesh.setOrder(2)
    nt, co, _ = gmsh.model.mesh.getNodes()
    co = np.asarray(co, dtype=np.float64).reshape(-1, 3)
    tag_to_global = {int(t): i for i, t in enumerate(nt)}
    etypes, _, enodes = gmsh.model.mesh.getElements(3, ptag)
    if len(etypes) != 1 or int(etypes[0]) != 11:
        gmsh.finalize()
        raise RuntimeError(f"{target['component']}: isolated mesh failed")
    conn_tags = np.asarray(enodes[0], dtype=np.int64).reshape(-1, 10)
    out = make_part(target, conn_tags, co, tag_to_global)
    gmsh.finalize()
    return out


def mesh_palm(pose, level, target_component):
    """Mesh palm directly with Gmsh OCC 3D Tet10; fall back to pymeshfix+TetGen only if OCC fails."""
    surf_sz = LEVELS[level]["palm_surface"]
    maxvol = LEVELS[level]["palm_maxvol"]
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add("palm")
    gmsh.model.occ.importShapes(str(POSES[pose]))
    gmsh.model.occ.synchronize()
    # Palm is the unique volume above 50000 mm3.
    ptag = None
    for _, tag in gmsh.model.getEntities(3):
        if gmsh.model.occ.getMass(3, tag) > 50000.0:
            ptag = tag
            break
    if ptag is None:
        gmsh.finalize()
        raise RuntimeError("palm volume not found")
    gmsh.model.occ.remove(
        [(3, t) for _, t in gmsh.model.getEntities(3) if t != ptag], recursive=True
    )
    gmsh.model.occ.synchronize()
    pts = [p for p in gmsh.model.getBoundary([(3, ptag)], recursive=True) if p[0] == 0]
    gmsh.model.mesh.setSize(pts, surf_sz)
    gmsh.option.setNumber("Mesh.MeshSizeFromPoints", 1)
    gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 1)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 0)
    gmsh.option.setNumber("Mesh.MeshSizeMin", 0.5)
    gmsh.option.setNumber("Mesh.MeshSizeMax", surf_sz)
    gmsh.option.setNumber("Mesh.Algorithm3D", 1)
    gmsh.option.setNumber("Mesh.Optimize", 1)
    try:
        gmsh.model.mesh.generate(3)
        gmsh.option.setNumber("Mesh.SecondOrderLinear", 1)
        gmsh.model.mesh.setOrder(2)
        nt, co, _ = gmsh.model.mesh.getNodes()
        co = np.asarray(co, dtype=np.float64).reshape(-1, 3)
        tag_to_global = {int(t): i for i, t in enumerate(nt)}
        etypes, _, enodes = gmsh.model.mesh.getElements(3, ptag)
        if len(etypes) == 1 and int(etypes[0]) == 11 and len(enodes[0]) > 0:
            conn_tags = np.asarray(enodes[0], dtype=np.int64).reshape(-1, 10)
            target_stub = {"component": "palm_frame", "volume_mm3": gmsh.model.occ.getMass(3, ptag)}
            part = make_part(target_stub, conn_tags, co, tag_to_global)
            part["repair"] = {"method": "direct_occ", "fallback": False}
            gmsh.finalize()
            print(f"  palm_frame {pose} {level}: direct OCC 3D Tet10 ({part['tets']} tets)", flush=True)
            return part
    except Exception as exc:
        print(f"  [warn] palm_frame direct OCC failed ({exc}), falling back to pymeshfix+TetGen", flush=True)
        gmsh.finalize()
        gmsh.initialize()
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.model.add("palm")
        gmsh.model.occ.importShapes(str(POSES[pose]))
        gmsh.model.occ.synchronize()
        ptag = next(tag for _, tag in gmsh.model.getEntities(3) if gmsh.model.occ.getMass(3, tag) > 50000.0)
        gmsh.model.occ.remove([(3, t) for _, t in gmsh.model.getEntities(3) if t != ptag], recursive=True)
        gmsh.model.occ.synchronize()
        pts = [p for p in gmsh.model.getBoundary([(3, ptag)], recursive=True) if p[0] == 0]
        gmsh.model.mesh.setSize(pts, surf_sz)
        gmsh.option.setNumber("Mesh.MeshSizeFromPoints", 1)
        gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 1)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 0)

    gmsh.model.mesh.generate(2)
    nt, co, _ = gmsh.model.mesh.getNodes()
    co = np.asarray(co, dtype=np.float64).reshape(-1, 3)
    tm = {int(t): i for i, t in enumerate(nt)}
    etypes, _, enodes = gmsh.model.mesh.getElements(2)
    tri = None
    for et, en in zip(etypes, enodes):
        if int(et) == 2:
            tri = np.asarray(en, dtype=np.int64).reshape(-1, 3)
            break
    if tri is None:
        raise RuntimeError("palm surface triangles not found")
    faces = np.vectorize(tm.get)(tri)
    gmsh.finalize()

    mf = pymeshfix.MeshFix(co, faces)
    mf.repair()
    mf.clean(max_iters=5, inner_loops=3)
    vp = np.asarray(mf.points, dtype=np.float64)
    fp = np.asarray(mf.faces, dtype=np.int64)
    tg = tetgen.TetGen(vp, fp.astype(np.int32))
    # Plain 'p' preserves the repaired boundary PLC without Steiner point insertion
    # near the repaired sliver, keeping minimum edge length above 0.05 mm.
    tg.tetrahedralize(switches="p")
    verts = np.asarray(tg.node, dtype=np.float64)
    tets = np.asarray(tg.elem, dtype=np.int64)
    vol6 = np.einsum(
        "ij,ij->i",
        verts[tets[:, 1]] - verts[tets[:, 0]],
        np.cross(
            verts[tets[:, 2]] - verts[tets[:, 0]], verts[tets[:, 3]] - verts[tets[:, 0]]
        ),
    )
    neg = vol6 < 0
    if np.any(neg):
        tets[neg] = tets[neg][:, [0, 2, 1, 3]]
        vol6 = np.abs(vol6)
    mesh_vol = float(np.sum(vol6) / 6.0)

    # Convert T4 to straight-sided T10 in Gmsh ordering:
    # 4=(0,1), 5=(1,2), 6=(0,2), 7=(0,3), 8=(2,3), 9=(1,3)
    edge_pairs = [(0, 1), (1, 2), (0, 2), (0, 3), (2, 3), (1, 3)]
    edge_map = {}
    mids = []
    mid_index = np.empty((len(tets), 6), dtype=np.int64)
    for ei, (a, b) in enumerate(edge_pairs):
        keys = np.sort(np.column_stack([tets[:, a], tets[:, b]]), axis=1)
        for ti in range(len(tets)):
            key = (int(keys[ti, 0]), int(keys[ti, 1]))
            idx = edge_map.get(key)
            if idx is None:
                idx = len(mids)
                edge_map[key] = idx
                mids.append(0.5 * (verts[key[0]] + verts[key[1]]))
            mid_index[ti, ei] = idx
    all_coords = np.vstack([verts, np.asarray(mids, dtype=np.float64)])
    nv = len(verts)
    conn = np.column_stack([tets, mid_index + nv]).astype(np.int64)
    part = {
        "name": target_component,
        "coords_mm": all_coords,
        "conn": conn,
        "tets": int(len(conn)),
        "nodes": int(len(all_coords)),
        "mesh_volume_mm3": mesh_vol,
        "cad_volume_mm3": None,
        "min_det6": float(np.min(vol6)),
        "repair": {
            "surface_size_mm": surf_sz,
            "tetgen_switches": "p",
            "surface_nodes_raw": int(len(co)),
            "surface_faces_raw": int(len(faces)),
            "surface_nodes_repaired": int(len(vp)),
            "surface_faces_repaired": int(len(fp)),
        },
    }
    return part


def write_msh(path, parts):
    """Write Gmsh MSH v4.1 ASCII with SI coordinates (m) and T10 elements."""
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
        # node tags
        for i in range(1, total_nodes + 1):
            f.write(f"{i}\n")
        # coordinates in meters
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
    geom = json.load(open(ROOT / "analysis" / "results" / f"geometry_{pose}.json"))
    comps = {s["component"]: s for s in geom["solids"]}
    parts, gen_s = mesh_nonpalm(pose, level)
    palm = mesh_palm(pose, level, "palm_frame")
    palm["cad_volume_mm3"] = float(comps["palm_frame"]["volume_mm3"])
    parts.append(palm)

    # attach CAD volumes
    for p in parts:
        p["cad_volume_mm3"] = float(comps[p["name"]]["volume_mm3"])

    msh_path = MESH_DIR / f"hand_{pose}_{level}.msh"
    write_msh(msh_path, parts)
    meta = {
        "pose": pose,
        "level": level,
        "step": str(POSES[pose].relative_to(ROOT)),
        "mesh_file": str(msh_path.relative_to(ROOT)),
        "units": "SI meters in .msh; component coords in mm in this metadata",
        "structural_parts": len(parts),
        "excluded_pads": [n for n in comps if n.endswith("_pad")],
        "node_count": int(sum(p["nodes"] for p in parts)),
        "tet10_count": int(sum(p["tets"] for p in parts)),
        "dof_count": int(3 * sum(p["nodes"] for p in parts)),
        "gmsh_generate_s": round(gen_s, 2),
        "total_build_s": round(time.time() - t0, 2),
        "mesh_size_factor": LEVELS[level]["factor"],
        "components": [
            {
                "name": p["name"],
                "nodes": p["nodes"],
                "tet10": p["tets"],
                "mesh_volume_mm3": round(p["mesh_volume_mm3"], 4),
                "cad_occ_volume_mm3": round(p["cad_volume_mm3"], 4),
                "min_det6_mm6": p["min_det6"],
                **({"palm_repair": p["repair"]} if "repair" in p else {}),
            }
            for p in parts
        ],
    }
    meta_path = MESH_DIR / f"hand_{pose}_{level}_meta.json"
    with open(meta_path, "w") as f:
        json.dump(meta, f, indent=2)
    print(
        f"BUILT {pose} {level}: {meta['node_count']} nodes, {meta['tet10_count']} T10, "
        f"{meta['dof_count']} DOFs, {meta['total_build_s']} s -> {msh_path.name}"
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--poses", nargs="+", default=["pose1_open", "pose2_pinch", "pose3_grasp"]
    )
    ap.add_argument("--levels", nargs="+", default=["coarse", "medium", "fine"])
    args = ap.parse_args()
    for pose in args.poses:
        for level in args.levels:
            build_mesh(pose, level)


if __name__ == "__main__":
    main()
