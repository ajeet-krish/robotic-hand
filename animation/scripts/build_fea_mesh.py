#!/usr/bin/env python3
"""Extract the real CrucibleFEA exterior surface mesh and von Mises stress (MPa)
from Case A (Pose 2 Precision Pinch, 40 N) for holographic visualization in Blender.

Outputs:
  animation/assets/geo/fea_pinch40_surface.npz
    verts:  (V, 3) float32 in meters
    tris:   (F, 3) int32
    vm_mpa: (V,)   float32 von Mises stress in MPa
"""

import argparse
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "analysis" / "scripts"))
import mesh_tools as mt

MSH_PATH = ROOT / "analysis" / "meshes" / "hand_pose2_pinch_medium.msh"
BIN_PATH = ROOT / "analysis" / "results" / "caseA_pinch40_medium_results.bin"
OUT_PATH = ROOT / "animation" / "assets" / "geo" / "fea_pinch40_surface.npz"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(OUT_PATH))
    args = ap.parse_args()
    out_path = Path(args.out)

    coords, tets = mt.parse_msh(MSH_PATH)
    with open(BIN_PATH, "rb") as f:
        nm = np.fromfile(f, dtype=np.int32, count=2)
        n_nodes, n_tets = int(nm[0]), int(nm[1])
        disp = np.fromfile(f, dtype=np.float64, count=3 * n_nodes).reshape(n_nodes, 3)
        vm = np.fromfile(f, dtype=np.float64, count=n_nodes) / 1e6  # MPa

    if n_nodes != len(coords):
        raise RuntimeError(f"Node count mismatch: bin={n_nodes} vs msh={len(coords)}")

    all_tris = []
    for comp_name, comp_tets in tets.items():
        # extract_surface_faces returns (subdivided_tris, t6_faces, tri_to_t6)
        # Use t6[:, :3] for clean exterior triangle topology
        _, t6, _ = mt.extract_surface_faces(coords, comp_tets)
        if len(t6) > 0:
            all_tris.append(t6[:, :3])

    tris_global = np.vstack(all_tris)
    used_nodes, inv = np.unique(tris_global.reshape(-1), return_inverse=True)
    tris_compact = inv.reshape(-1, 3).astype(np.int32)

    # Convert mm -> meters (matching Blender scene scale)
    verts_m = (coords[used_nodes] * 0.001).astype(np.float32)
    vm_mpa = vm[used_nodes].astype(np.float32)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out_path, verts=verts_m, tris=tris_compact, vm_mpa=vm_mpa)

    print(f"Wrote {out_path} ({out_path.stat().st_size / 1e6:.2f} MB)")
    print(f"  Vertices : {len(verts_m):,}")
    print(f"  Triangles: {len(tris_compact):,}")
    print(f"  VM MPa   : min={vm_mpa.min():.2f}, p95={np.percentile(vm_mpa, 95):.2f}, max={vm_mpa.max():.2f}")


if __name__ == "__main__":
    main()
