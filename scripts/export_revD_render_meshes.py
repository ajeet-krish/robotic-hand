#!/usr/bin/env python3
"""Export high-density Rev D render meshes without modifying the CAD master.

Runs SolidCraft headlessly and writes one GLB per pose state under
renders/robotic_hand_revD_stealth_red/geometry/. Every GLB uses hierarchy=false, so each
body is a mesh node with its exact SolidCraft body name, in CAD millimetres and
CAD Z-up coordinates. The Blender pipeline scales vertices by 0.001 to metres.

The cutaway state applies a real SolidCraft BRep split on the YZ centreline
plane (X = -27.8 mm) to the seven Index actuator bodies and exports the +X
halves under their original body names.

Usage:
  python3 scripts/export_revD_render_meshes.py [--chord 0.025] [--force]
"""

import argparse
import hashlib
import json
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MASTER = ROOT / "dexterous_hand_revD.sc"
OUT_DIR = ROOT / "renders" / "robotic_hand_revD_stealth_red"
GEO_DIR = OUT_DIR / "geometry"
CHORD_MM = 0.025
CUT_PLANE_X_MM = -27.8

THUMB_POSE1 = {
    "thumb_q_opp_deg": "-30 deg",
    "thumb_q_swing_deg": "5 deg",
    "thumb_q_pron_deg": "-60 deg",
    "thumb_q_ip_deg": "5 deg",
}

STATES = {
    "pose1": {
        "label": "Pose 1 Open",
        "params": {
            "index_curl_deg": "5 deg",
            "middle_curl_deg": "5 deg",
            "ring_curl_deg": "5 deg",
            "pinky_curl_deg": "5 deg",
            **THUMB_POSE1,
        },
    },
    "pose2": {
        "label": "Sideways M4 Nut Pinch (parallel 7.00 mm pad planes, cascade 15/28/42)",
        "params": {
            "index_curl_deg": "61.5400 deg",
            "middle_curl_deg": "15 deg",
            "ring_curl_deg": "28 deg",
            "pinky_curl_deg": "42 deg",
            "thumb_q_opp_deg": "13.46199 deg",
            "thumb_q_swing_deg": "-9.28 deg",
            "thumb_q_pron_deg": "17.2718 deg",
            "thumb_q_ip_deg": "10.45 deg",
        },
    },
    "pose3": {
        "label": "Pose 3 85 deg Humanoid Closed Fist",
        "params": {
            "index_curl_deg": "85 deg",
            "middle_curl_deg": "85 deg",
            "ring_curl_deg": "85 deg",
            "pinky_curl_deg": "85 deg",
            "thumb_q_opp_deg": "38 deg",
            "thumb_q_swing_deg": "26 deg",
            "thumb_q_pron_deg": "-165 deg",
            "thumb_q_ip_deg": "20 deg",
        },
    },
    "pose4": {
        "label": "Pose 4 Thumbs-Up",
        "params": {
            "index_curl_deg": "85 deg",
            "middle_curl_deg": "85 deg",
            "ring_curl_deg": "85 deg",
            "pinky_curl_deg": "85 deg",
            "thumb_q_opp_deg": "-30 deg",
            "thumb_q_swing_deg": "0 deg",
            "thumb_q_pron_deg": "-90 deg",
            "thumb_q_ip_deg": "3 deg",
        },
    },
    "midwave": {
        "label": "Mid-wave [5, 35, 65, 85] with abducted thumb",
        "params": {
            "index_curl_deg": "5 deg",
            "middle_curl_deg": "35 deg",
            "ring_curl_deg": "65 deg",
            "pinky_curl_deg": "85 deg",
            **THUMB_POSE1,
        },
    },
    "index45": {
        "label": "Index 4-bar 45 deg curl",
        "params": {
            "index_curl_deg": "45 deg",
            "middle_curl_deg": "5 deg",
            "ring_curl_deg": "5 deg",
            "pinky_curl_deg": "5 deg",
            **THUMB_POSE1,
        },
    },
    "bar_grip": {
        "label": "Enclosed Ø28 mm bar power grip (MCP 63.94/66.78/64.42/51.28 deg, pronated thumb)",
        "params": {
            "index_curl_deg": "63.94 deg",
            "middle_curl_deg": "66.782 deg",
            "ring_curl_deg": "64.421 deg",
            "pinky_curl_deg": "51.281 deg",
            "thumb_q_opp_deg": "32.73565 deg",
            "thumb_q_swing_deg": "10.85468 deg",
            "thumb_q_pron_deg": "-144.99994 deg",
            "thumb_q_ip_deg": "-8.66095 deg",
        },
    },
}

ACTUATOR_1_PARTS = (
    "housing",
    "collar",
    "screw",
    "nut",
    "slider_rod",
    "jam_nut",
    "clevis",
)
CUTAWAY_BODIES = [f"actuator_1_{part}" for part in ACTUATOR_1_PARTS]


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def read_glb(path):
    """Return the JSON chunk and per-node mesh stats from a binary glTF."""
    data = Path(path).read_bytes()
    magic, version, length = struct.unpack("<4sII", data[:12])
    if magic != b"glTF" or version != 2:
        raise RuntimeError(f"not a binary glTF 2 file: {path}")
    off = 12
    gltf = None
    binary = None
    while off < length:
        clen, ctype = struct.unpack("<I4s", data[off : off + 8])
        chunk = data[off + 8 : off + 8 + clen]
        if ctype == b"JSON":
            gltf = json.loads(chunk)
        elif ctype == b"BIN\x00":
            binary = chunk
        off += 8 + clen + ((4 - clen % 4) % 4 if clen % 4 else 0)
    if gltf is None or binary is None:
        raise RuntimeError(f"missing JSON/BIN chunk in {path}")

    nodes = {}
    for node in gltf.get("nodes", []):
        if "mesh" not in node:
            continue
        prim = gltf["meshes"][node["mesh"]]["primitives"][0]
        pos = gltf["accessors"][prim["attributes"]["POSITION"]]
        idx = gltf["accessors"][prim["indices"]]
        nodes[node["name"]] = {
            "vertices": int(pos["count"]),
            "triangles": int(idx["count"]) // 3,
            "bbox_min_mm": [float(v) for v in pos.get("min", [0, 0, 0])],
            "bbox_max_mm": [float(v) for v in pos.get("max", [0, 0, 0])],
        }
    return gltf, nodes


def run_solidcraft(script_obj, params, work_dir, tag):
    script_path = work_dir / f"{tag}.json"
    script_path.write_text(json.dumps(script_obj, indent=1))
    cmd = [
        "solidcraft-cli",
        "run",
        "--in",
        str(MASTER),
        str(script_path),
        "--quiet",
    ]
    for name, expr in params.items():
        cmd += ["--param", f"{name}={expr}"]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0:
        raise RuntimeError(
            f"SolidCraft failed for {tag}:\n{proc.stderr[-3000:]}\n{proc.stdout[-1500:]}"
        )


def export_state(name, spec, work_dir, chord):
    out = GEO_DIR / f"revD_{name}.glb"
    script = {
        "commands": [
            {
                "command": "file.export",
                "params": {
                    "path": str(out),
                    "format": "glb",
                    "hierarchy": False,
                    "chord": float(chord),
                },
            }
        ]
    }
    run_solidcraft(script, spec["params"], work_dir, f"export_{name}")
    if not out.exists():
        raise RuntimeError(f"expected GLB missing: {out}")
    _, nodes = read_glb(out)
    return {
        "label": spec["label"],
        "file": str(out.relative_to(ROOT)),
        "bytes": out.stat().st_size,
        "body_count": len(nodes),
        "triangle_count": sum(v["triangles"] for v in nodes.values()),
        "vertex_count": sum(v["vertices"] for v in nodes.values()),
        "params": spec["params"],
        "nodes": nodes,
    }


def export_cutaway(work_dir, chord):
    out = GEO_DIR / "revD_cutaway_index_actuator.glb"
    commands = [
        {
            "command": "solid.split_body",
            "params": {
                "body": body,
                "plane": {
                    "normal": [1, 0, 0],
                    "origin": [CUT_PLANE_X_MM, 0, 0],
                },
                "name": f"Cutaway YZ centreline {body}",
            },
        }
        for body in CUTAWAY_BODIES
    ]
    commands.append(
        {
            "command": "file.export",
            "params": {
                "path": str(out),
                "format": "glb",
                "hierarchy": False,
                "chord": float(chord),
                "bodies": CUTAWAY_BODIES,
            },
        }
    )
    run_solidcraft(
        {"commands": commands}, STATES["pose1"]["params"], work_dir, "cutaway"
    )
    if not out.exists():
        raise RuntimeError(f"expected GLB missing: {out}")
    _, nodes = read_glb(out)
    return {
        "label": "Index slotted actuator, YZ centreline BRep half-cut (+X half kept)",
        "file": str(out.relative_to(ROOT)),
        "bytes": out.stat().st_size,
        "body_count": len(nodes),
        "triangle_count": sum(v["triangles"] for v in nodes.values()),
        "vertex_count": sum(v["vertices"] for v in nodes.values()),
        "cut_plane": {
            "name": "YZ",
            "normal": [1, 0, 0],
            "origin_mm": [CUT_PLANE_X_MM, 0, 0],
            "kept_side": "+X",
            "method": "solid.split_body BRep split in SolidCraft, original half exported",
        },
        "params": STATES["pose1"]["params"],
        "nodes": nodes,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--chord", type=float, default=CHORD_MM)
    ap.add_argument("--force", action="store_true")
    args = ap.parse_args()
    chord = float(args.chord)
    if not (0.02 <= chord <= 0.03):
        raise SystemExit("chord tolerance must be between 0.02 and 0.03 mm")
    if not MASTER.exists():
        raise SystemExit(f"missing CAD master: {MASTER}")
    GEO_DIR.mkdir(parents=True, exist_ok=True)
    sha_before = sha256_file(MASTER)

    states = {}
    with tempfile.TemporaryDirectory(prefix="revD_export_") as td:
        work = Path(td)
        for name, spec in STATES.items():
            print(f"[export] {name}: {spec['label']}")
            states[name] = export_state(name, spec, work, chord)
            print(
                f"  {states[name]['body_count']} bodies, "
                f"{states[name]['triangle_count']} tris, "
                f"{states[name]['bytes'] / 1e6:.2f} MB"
            )
        print("[export] cutaway: Index actuator YZ BRep half-cut")
        states["cutaway"] = export_cutaway(work, chord)
        print(
            f"  {states['cutaway']['body_count']} bodies, "
            f"{states['cutaway']['triangle_count']} tris, "
            f"{states['cutaway']['bytes'] / 1e6:.2f} MB"
        )

    reference = set(states["pose1"]["nodes"].keys())
    for name, rec in states.items():
        names = set(rec["nodes"].keys())
        if name == "cutaway":
            if names != set(CUTAWAY_BODIES):
                raise RuntimeError(f"cutaway body set mismatch: {sorted(names)}")
            for body in CUTAWAY_BODIES:
                node = rec["nodes"][body]
                if node["bbox_min_mm"][0] < CUT_PLANE_X_MM - 0.05:
                    raise RuntimeError(f"{body} still has geometry left of cut plane")
        elif names != reference:
            raise RuntimeError(
                f"{name} body set mismatch: missing {sorted(reference - names)}, "
                f"extra {sorted(names - reference)}"
            )

    sha_after = sha256_file(MASTER)
    if sha_before != sha_after:
        raise SystemExit("CAD master hash changed during mesh export")
    manifest = {
        "project": "Rev D Dexterous Robotic Hand render geometry",
        "cad_master": str(MASTER.relative_to(ROOT)),
        "cad_master_sha256": sha_after,
        "exporter": "scripts/export_revD_render_meshes.py",
        "tool": "SolidCraft headless (solidcraft-cli)",
        "format": "GLB, hierarchy=false, one named mesh node per body",
        "source_units": "mm, CAD Z-up, raw vertex coordinates",
        "blender_scale_to_m": 0.001,
        "chord_tolerance_mm": chord,
        "body_names_preserved": True,
        "cutaway": states["cutaway"]["cut_plane"],
        "states": states,
    }
    manifest["body_names"] = sorted(reference)
    (GEO_DIR / "manifest.json").write_text(json.dumps(manifest, indent=1) + "\n")
    print(f"[export] wrote {GEO_DIR / 'manifest.json'}")
    print(f"[export] CAD master unchanged sha256={sha_after[:16]}...")


if __name__ == "__main__":
    main()
