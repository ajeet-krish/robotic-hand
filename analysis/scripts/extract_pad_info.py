#!/usr/bin/env python3
"""Extract tactile pad seat geometry (outer/inner face centers, normals, footprints)
from the locked STEP exports. Tactile pads are excluded from the structural mesh;
their geometries define load footprints mapped to the aluminum pocket floor.
"""

import json
from pathlib import Path

import gmsh
import numpy as np

import extract_bom as eb

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "analysis" / "results"
OUT.mkdir(parents=True, exist_ok=True)

POSES = {
    "pose1_open": ROOT / "exports" / "hand_pose1_open" / "hand_pose1_open.step",
    "pose2_pinch": ROOT / "exports" / "hand_pose2_pinch" / "hand_pose2_pinch.step",
    "pose3_grasp": ROOT / "exports" / "hand_pose3_grasp" / "hand_pose3_grasp.step",
}


def load_targets(pose):
    geom = json.load(open(OUT / f"geometry_{pose}.json"))
    return {s["component"]: s for s in geom["solids"]}


def extract_pose_pads(pose):
    targets = load_targets(pose)
    pad_names = [n for n in targets if n.endswith("_pad")]
    results = {}
    for pname in sorted(pad_names):
        target = targets[pname]
        distal_name = pname.replace("_pad", "_distal")
        distal = targets[distal_name]
        gmsh.initialize()
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.model.add(pname)
        gmsh.model.occ.importShapes(str(POSES[pose]))
        gmsh.model.occ.synchronize()
        # Locate pad volume tag and its boundary surfaces.
        best = None
        for _, tag in gmsh.model.getEntities(3):
            vol = gmsh.model.occ.getMass(3, tag)
            com = gmsh.model.occ.getCenterOfMass(3, tag)
            d = abs(vol - target["volume_mm3"]) + sum(
                (com[i] - target["center"][i]) ** 2 for i in range(3)
            )
            if best is None or d < best[0]:
                best = (d, tag)
        ptag = best[1]
        pcom = np.array(gmsh.model.occ.getCenterOfMass(3, ptag))
        # Largest planar faces are the inner and outer pad faces.
        surfaces = gmsh.model.getBoundary([(3, ptag)], combined=True, oriented=False)
        faces = []
        for dim, stag in surfaces:
            if dim != 2:
                continue
            stype = gmsh.model.getType(dim, stag)
            try:
                area = gmsh.model.occ.getMass(dim, stag)
                com = np.array(gmsh.model.occ.getCenterOfMass(dim, stag))
            except Exception:
                continue
            if stype == "Plane":
                faces.append((area, stag, com))
        faces.sort(key=lambda x: -x[0])
        if len(faces) < 2:
            # fallback: use all faces by area
            faces = sorted(faces, key=lambda x: -x[0])
        fa, sa, ca = faces[0]
        fb, sb, cb = faces[1]
        normal = ca - cb
        normal /= np.linalg.norm(normal)
        distal_com = np.array(distal["center"])
        # outward direction points from the distal body center toward the pad;
        # orient the normal from inner face to outer face along this direction
        outward = pcom - distal_com
        if np.dot(normal, outward) < 0.0:
            normal = -normal
            ca, cb = cb, ca
            sa, sb = sb, sa
            fa, fb = fb, fa
        if np.dot(ca - distal_com, normal) < np.dot(cb - distal_com, normal):
            ca, cb = cb, ca
            sa, sb = sb, sa
            fa, fb = fb, fa
        # For pose2 pinch ensure index/thumb pads face each other; we will validate below.
        # Generate a fine surface mesh of the pad to get footprint extents.
        gmsh.model.occ.remove(
            [(3, t) for _, t in gmsh.model.getEntities(3) if t != ptag], recursive=True
        )
        gmsh.model.occ.synchronize()
        bpts = [
            p for p in gmsh.model.getBoundary([(3, ptag)], recursive=True) if p[0] == 0
        ]
        gmsh.model.mesh.setSize(bpts, 1.2)
        gmsh.option.setNumber("Mesh.MeshSizeFromPoints", 1)
        gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 0)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 0)
        gmsh.model.mesh.generate(2)
        nt, co, _ = gmsh.model.mesh.getNodes()
        P = np.asarray(co, dtype=np.float64).reshape(-1, 3)
        # outer face vertices: maximum projection along normal
        proj = (P - ca) @ normal
        outer_mask = proj > -0.20
        Q = P[outer_mask]
        # in-plane principal axes of the outer face (edges of rectangular pad)
        ref = np.array([0.0, 0.0, 1.0])
        if abs(np.dot(ref, normal)) > 0.9:
            ref = np.array([0.0, 1.0, 0.0])
        u0 = np.cross(normal, ref)
        u0 /= np.linalg.norm(u0)
        v0 = np.cross(normal, u0)
        uv = np.column_stack([(Q - ca) @ u0, (Q - ca) @ v0])
        uv_c = uv - uv.mean(axis=0)
        cov = uv_c.T @ uv_c
        evals, evecs = np.linalg.eigh(cov)
        # choose eigenvector with largest spread as u axis
        k = int(np.argmax(evals))
        du = evecs[:, k]
        dv = np.array([-du[1], du[0]])
        u = du[0] * u0 + du[1] * v0
        u /= np.linalg.norm(u)
        v = dv[0] * u0 + dv[1] * v0
        v /= np.linalg.norm(v)
        uu = (Q - ca) @ u
        vv = (Q - ca) @ v
        extents = [float(uu.max() - uu.min()), float(vv.max() - vv.min())]
        # recenter outer face center at extents midpoint (in-plane)
        umid = 0.5 * (uu.max() + uu.min())
        vmid = 0.5 * (vv.max() + vv.min())
        ca = ca + umid * u + vmid * v
        # exact outer/inner face area from OCC
        face_area = float(fa)
        # choose inner face center as actual inner face; thickness = distance
        thickness = float(np.linalg.norm(ca - cb))
        gmsh.finalize()
        results[pname] = {
            "pad": pname,
            "distal": distal_name,
            "distal_center_mm": distal["center"],
            "pad_center_mm": [float(x) for x in pcom],
            "normal": [float(x) for x in normal],
            "outer_center_mm": [float(x) for x in ca],
            "inner_center_mm": [float(x) for x in cb],
            "outer_face_area_mm2": face_area,
            "inner_face_area_mm2": float(fb),
            "thickness_mm": thickness,
            "u_axis": [float(x) for x in u],
            "v_axis": [float(x) for x in v],
            "outer_extents_mm": extents,
            "pad_volume_mm3": float(target["volume_mm3"]),
            "pad_mass_kg": float(target["volume_mm3"] * 1.15e-9),
        }
    return results


def main():
    allp = {}
    for pose in POSES:
        pads = extract_pose_pads(pose)
        allp[pose] = pads
        print(
            pose,
            {
                k: (np.round(v["normal"], 3).tolist(), round(v["thickness_mm"], 2))
                for k, v in pads.items()
            },
        )
    # Validate pinch pad normals oppose
    n_idx = np.array(allp["pose2_pinch"]["index_pad"]["normal"])
    n_th = np.array(allp["pose2_pinch"]["thumb_pad"]["normal"])
    print("pose2 index-thumb normal dot", float(np.dot(n_idx, n_th)))
    with open(OUT / "pad_info.json", "w") as f:
        json.dump(allp, f, indent=2)


if __name__ == "__main__":
    main()
