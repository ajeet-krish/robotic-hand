#!/usr/bin/env python3
"""Extract Rev D tactile pad seat geometry for the four locked poses.

Pads are excluded from the structural stiffness mesh; their exact CAD masses
are retained as lumped point masses for modal analysis and their inner seat
faces define the aluminum pocket load footprints for static loads.
"""

import json
import sys
from pathlib import Path

sys.path.insert(0, "/opt/homebrew/lib")
import gmsh  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "analysis" / "results"
OUT.mkdir(parents=True, exist_ok=True)

POSES = {
    "pose1_open": ROOT / "exports" / "revD" / "hand_revD_pose1_open.step",
    "pose2_pinch": ROOT / "exports" / "revD" / "hand_revD_pose2_pinch.step",
    "pose3_fist": ROOT / "exports" / "revD" / "hand_revD_pose3_fist.step",
    "pose4_thumbs_up": ROOT / "exports" / "revD" / "hand_revD_pose4_thumbs_up.step",
}


def load_targets(pose):
    geom = json.load(open(OUT / f"geometry_{pose}.json"))
    return {s["component"]: s for s in geom["solids"]}


def extract_pose_pads(pose):
    targets = load_targets(pose)
    pad_names = sorted(n for n in targets if n.endswith("_pad"))
    results = {}
    for pname in pad_names:
        target = targets[pname]
        distal_name = pname.replace("_pad", "_distal")
        distal = targets[distal_name]
        gmsh.initialize()
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.model.add(pname)
        gmsh.model.occ.importShapes(str(POSES[pose]))
        gmsh.model.occ.synchronize()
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
        surfaces = gmsh.model.getBoundary([(3, ptag)], combined=True, oriented=False)
        distal_com = np.array(distal["center"])
        outward_dir = pcom - distal_com
        outward_dir = outward_dir / np.linalg.norm(outward_dir)
        planar = []
        for dim, stag in surfaces:
            if dim != 2:
                continue
            if gmsh.model.getType(dim, stag) != "Plane":
                continue
            area = gmsh.model.occ.getMass(dim, stag)
            com = np.array(gmsh.model.occ.getCenterOfMass(dim, stag))
            uv_min, uv_max = gmsh.model.getParametrizationBounds(dim, stag)
            nvec = np.array(
                gmsh.model.getNormal(
                    stag,
                    [
                        0.5 * (uv_min[0] + uv_max[0]),
                        0.5 * (uv_min[1] + uv_max[1]),
                    ],
                )
            )
            nvec = nvec / max(np.linalg.norm(nvec), 1e-12)
            planar.append((float(area), stag, com, nvec))
        # Outer contact face: planar face whose outward normal aligns with the
        # distal-to-pad outward direction and lies farthest along it.
        outer_cands = [
            f for f in planar if float(np.dot(f[3], outward_dir)) > 0.7 and f[0] > 10.0
        ]
        if not outer_cands:
            raise RuntimeError(f"{pose} {pname}: no outer planar pad face")
        fa, sa, ca, normal = max(
            outer_cands, key=lambda f: float(np.dot(f[2] - distal_com, outward_dir))
        )
        # Inner face: opposing planar face behind the outer face.
        inner_cands = [
            f for f in planar if float(np.dot(f[3], normal)) < -0.7 and f[0] > 10.0
        ]
        if not inner_cands:
            raise RuntimeError(f"{pose} {pname}: no inner planar pad face")
        fb, sb, cb, n_inner = max(inner_cands, key=lambda f: f[0])
        # Surface mesh of the pad for in-plane extents.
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
        proj = (P - ca) @ normal
        Q = P[proj > -0.20]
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
        umid = 0.5 * (uu.max() + uu.min())
        vmid = 0.5 * (vv.max() + vv.min())
        ca = ca + umid * u + vmid * v
        thickness = float(np.linalg.norm(ca - cb))
        gmsh.finalize()
        rho = 1.15e-9
        results[pname] = {
            "pad": pname,
            "distal": distal_name,
            "distal_center_mm": distal["center"],
            "pad_center_mm": [float(x) for x in pcom],
            "normal": [float(x) for x in normal],
            "outer_center_mm": [float(x) for x in ca],
            "inner_center_mm": [float(x) for x in cb],
            "outer_face_area_mm2": float(fa),
            "inner_face_area_mm2": float(fb),
            "thickness_mm": thickness,
            "u_axis": [float(x) for x in u],
            "v_axis": [float(x) for x in v],
            "outer_extents_mm": extents,
            "pad_volume_mm3": float(target["volume_mm3_locked"]),
            "pad_mass_kg": float(target["volume_mm3_locked"] * rho),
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
                k: (
                    np.round(v["normal"], 3).tolist(),
                    round(v["thickness_mm"], 2),
                    round(v["outer_face_area_mm2"], 1),
                )
                for k, v in pads.items()
            },
        )
    # Validate pose 2 parallel opposing pinch normals.
    n_idx = np.array(allp["pose2_pinch"]["index_pad"]["normal"])
    n_th = np.array(allp["pose2_pinch"]["thumb_pad"]["normal"])
    dot = float(np.dot(n_idx, n_th))
    print("pose2 index-thumb normal dot", dot)
    if dot > -0.999:
        raise RuntimeError(f"pose2 pinch pads not parallel opposing: dot={dot}")
    with open(OUT / "pad_info.json", "w") as f:
        json.dump(allp, f, indent=2)
    print("Wrote pad_info.json")


if __name__ == "__main__":
    main()
