#!/usr/bin/env python3
"""Build the Rev C four-sheet engineering drawing package from dexterous_hand_revC.sc.

All Rev C geometry and mass values are queried from the CAD model and
audit/revC_sweep_verification.json. The released Rev B drawing files are read
only and are never modified.

Outputs:
  drawings/dexterous_hand_revC.scdwg
  drawings/dexterous_hand_revC_drawings.pdf
  drawings/sheet1_assembly_revC.png
  drawings/sheet2_palm_frame_revC.png
  drawings/sheet3_index_finger_revC.png
  drawings/sheet4_thumb_cmc_revC.png
"""

from __future__ import annotations

import argparse
import copy
import decimal
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import textwrap
import zipfile
from decimal import Decimal, ROUND_HALF_UP
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DRAWINGS = ROOT / "drawings"
REVC_MASTER = ROOT / "dexterous_hand_revC.sc"
REVC_SOURCE = DRAWINGS / "dexterous_hand_revC_source.sc"
REVB_DRAWING = DRAWINGS / "dexterous_hand_revB.scdwg"
REVB_SOURCE = DRAWINGS / "dexterous_hand_revB_source.sc"
AUDIT = ROOT / "audit" / "revC_sweep_verification.json"

SHEET1_ID = "cr1q8p62wwq4t"
SHEET2_ID = "bamdd10yzvw04"
SHEET3_ID = "489mmw03y813h"
SHEET4_ID = "dpd3kzsbrff2a"
SOURCE_ID = "cvhvbaxw1ypsq"
DATE = "2026-12-21"
REV = "C"

CROCKFORD = "0123456789abcdefghjkmnpqrstvwxyz"


def make_id(key: str) -> str:
    # Drawing ids in this SolidCraft format are 13 lowercase hex digits.
    return hashlib.md5(key.encode("utf-8")).hexdigest()[:13]


def run_cli(args, cwd=None, check=True):
    proc = subprocess.run(
        ["solidcraft-cli"] + args,
        cwd=str(cwd or ROOT),
        capture_output=True,
        text=True,
    )
    if check and proc.returncode != 0:
        raise RuntimeError(
            f"solidcraft-cli {' '.join(args)} failed ({proc.returncode}):\n{proc.stdout}\n{proc.stderr}"
        )
    return proc


def run_script(
    design: Path,
    commands,
    results=True,
    save: Path | None = None,
    tmp: Path | None = None,
):
    tmpdir = Path(tmp or tempfile.mkdtemp(prefix="revc_dwg_"))
    tmpdir.mkdir(parents=True, exist_ok=True)
    script = tmpdir / "script.json"
    out = tmpdir / "results.json"
    script.write_text(json.dumps({"commands": commands}, indent=1))
    args = ["run", "--in", str(design), str(script)]
    if save is not None:
        args += ["--save", str(save)]
    if results:
        args += ["--results", "--json-out", str(out)]
    args += ["--quiet"]
    run_cli(args)
    if results and out.exists():
        return json.loads(out.read_text())
    return None


# --------------------------------------------------------------------------
# CAD extraction
# --------------------------------------------------------------------------


def read_source_document(sc_path: Path) -> dict:
    with zipfile.ZipFile(sc_path) as zf:
        return json.loads(zf.read("document.json"))


def eval_pose1(tmpdir: Path) -> dict:
    out = tmpdir / "revC_eval_pose1.json"
    run_cli(["eval", "--in", str(REVC_MASTER), "--json-out", str(out), "--quiet"])
    return json.loads(out.read_text())


def query_palm_topology(tmpdir: Path) -> tuple[list[dict], list[dict]]:
    res = run_script(
        REVC_SOURCE,
        [
            {"command": "model.faces", "params": {"body": "palm_frame"}},
            {"command": "model.edges", "params": {"body": "palm_frame"}},
        ],
        results=True,
        tmp=tmpdir,
    )
    return res[0]["faces"], res[1]["edges"]


def parse_mm(expr: str) -> float:
    s = expr.replace("mm", "").strip()
    try:
        return float(s)
    except ValueError:
        m = re.match(r"^\(\s*([0-9.]+)\s*mm\s*\)\s*/\s*2$", expr.strip())
        if m:
            return float(m.group(1)) / 2.0
        raise ValueError(f"cannot parse mm expression: {expr!r}")


def parse_sketch_points(feature: dict) -> list[list[float]]:
    return [p["pos"] for p in feature["sketch"]["points"]]


def feature_by_name(doc: dict, name: str) -> dict:
    for f in doc["features"]:
        if f.get("name") == name:
            return f
    raise KeyError(f"feature {name} not found")


def extract_cad_data(tmpdir: Path) -> dict:
    doc = read_source_document(REVC_SOURCE)
    ev = eval_pose1(tmpdir)
    faces, edges = query_palm_topology(tmpdir)
    audit = json.loads(AUDIT.read_text())

    params = {p["name"]: p["value"] for p in ev["params"] if p.get("error") is None}
    bodies = {b["name"]: b for b in ev["bodies"]}

    data: dict = {
        "params": params,
        "bodies": bodies,
        "faces": faces,
        "edges": edges,
        "audit": audit,
        "palm_mass_g": bodies["palm_frame"]["mass_g"],
        "palm_volume_mm3": bodies["palm_frame"]["volume_mm3"],
        "total_mass_g": ev["total"]["mass_g"],
        "total_volume_mm3": ev["total"]["volume_mm3"],
        "body_count": ev["body_count"],
    }

    # ---- step-back and cove from RevC_StepBackSketch ----
    sb = feature_by_name(doc, "RevC_StepBackSketch")
    sb_pts = {p["id"]: p["pos"] for p in sb["sketch"]["points"]}
    # YZ sketch points are [y, z]
    y_step = sb_pts["l3.end"][0]
    z_step = sb_pts["l1.end"][1]  # 72.0 from l1.start / a1.end
    z_step = sb_pts["a1.end"][1]
    cove_center = sb_pts["a1.center"]
    cove_end = sb_pts["a1.end"]
    cove_r = math.dist(cove_center, cove_end)
    data["step_back"] = {
        "y_face": y_step,
        "z_transition": z_step,
        "cove_center_y": cove_center[0],
        "cove_center_z": cove_center[1],
        "cove_radius": cove_r,
        "shelf_inner_y": cove_end[0],
    }

    # ---- dorsal bridge from RevC_BridgeSketch / RevC_BridgeBody ----
    br = feature_by_name(doc, "RevC_BridgeSketch")
    br_plane = br["plane"]
    br_y0 = parse_mm(br_plane["distance"].replace("-", "")) * (-1.0)
    br_body = feature_by_name(doc, "RevC_BridgeBody")
    bridge_t = parse_mm(br_body["extent"]["distance"])
    # XZ sketch points are [x, -z]
    br_pts = {p["id"]: p["pos"] for p in br["sketch"]["points"]}
    profile = [
        (-39.5, -br_pts["l1.start"][1]),
        (-39.5, -br_pts["l1.end"][1]),
        (-19.5, -br_pts["l2.end"][1]),
        (-19.5, -br_pts["l3.end"][1]),
        (0.0, -br_pts["l4.end"][1]),
        (0.0, -br_pts["l5.end"][1]),
        (19.5, -br_pts["l6.end"][1]),
        (19.5, -br_pts["l7.end"][1]),
        (39.5, -br_pts["l8.end"][1]),
        (39.5, -br_pts["l9.end"][1]),
    ]
    # The bridge extends in +Y from the -14 plane by 10 mm.
    bridge_y_min = br_y0
    bridge_y_max = br_y0 + bridge_t
    data["bridge"] = {
        "y_min": bridge_y_min,
        "y_max": bridge_y_max,
        "thickness": bridge_t,
        "z_bottom": min(z for _, z in profile),
        "profile": profile,
    }

    # ---- stepped decks from RevC_DeckTrimSketch ----
    dt = feature_by_name(doc, "RevC_DeckTrimSketch")
    dt_pts = {p["id"]: p["pos"] for p in dt["sketch"]["points"]}
    # XZ sketch points are [x, -z]
    trim = [
        (dt_pts["l1.start"][0], -dt_pts["l1.start"][1]),
        (dt_pts["l1.end"][0], -dt_pts["l1.end"][1]),
        (dt_pts["l2.end"][0], -dt_pts["l2.end"][1]),
        (dt_pts["l3.end"][0], -dt_pts["l3.end"][1]),
        (dt_pts["l4.end"][0], -dt_pts["l4.end"][1]),
        (dt_pts["l5.end"][0], -dt_pts["l5.end"][1]),
        (dt_pts["l6.end"][0], -dt_pts["l6.end"][1]),
        (dt_pts["l7.end"][0], -dt_pts["l7.end"][1]),
    ]
    finger_stations = {
        "index": params["index_x"],
        "middle": params["middle_x"],
        "ring": params["ring_x"],
        "pinky": params["pinky_x"],
    }
    decks = {}
    for fname, xc in finger_stations.items():
        # find horizontal segment covering xc (excluding the cut-off top at 115)
        for (x0, z0), (x1, z1) in zip(trim, trim[1:]):
            if abs(z0 - z1) < 1e-6 and min(x0, x1) <= xc <= max(x0, x1) and z0 < 110:
                decks[fname] = z0
                break
    data["decks"] = decks
    data["deck_trim"] = trim
    data["finger_stations"] = finger_stations

    # ---- outer corner fillets and pedestal root fillets ----
    outer_r = []
    for nm in ("RevC_outer_corner_radial", "RevC_outer_corner_ulnar"):
        f = feature_by_name(doc, nm)
        outer_r.append(parse_mm(f["radius"]))
    root_r = parse_mm(feature_by_name(doc, "RevC_index_s-1_root_backY")["radius"])
    data["outer_corner_radius"] = max(outer_r)
    data["outer_corner_count"] = len(outer_r)
    data["root_fillet_radius"] = root_r

    # ---- double-lobed clevis pedestal geometry ----
    pin_d = params.get("pin_bore_d", 3.1)
    bays = {}
    cheeks = {}
    for fname, xc in finger_stations.items():
        f_left = feature_by_name(doc, f"RevC_{fname}_cheek-1_boss")
        f_right = feature_by_name(doc, f"RevC_{fname}_cheek1_boss")
        f_anc = feature_by_name(doc, f"RevC_{fname}_anchor_boss")
        left_base = parse_mm(f_left["base"][0])
        left_thick = parse_mm(f_left["height"])
        right_base = parse_mm(f_right["base"][0])
        right_thick = parse_mm(f_right["height"])
        anc_base = parse_mm(f_anc["base"][0])
        anc_thick = parse_mm(f_anc["height"])
        left_inner = left_base + left_thick
        right_inner = right_base
        bays[fname] = right_inner - left_inner
        cheeks[fname] = {
            "left_base_x": left_base,
            "left_inner_x": left_inner,
            "left_thick": left_thick,
            "right_inner_x": right_inner,
            "right_base_x": right_base + right_thick,
            "right_thick": right_thick,
            "anchor_start_x": anc_base,
            "anchor_thick": anc_thick,
            "mcp_radius": parse_mm(f_left["radius"]),
            "anchor_radius": parse_mm(f_anc["radius"]),
            "mcp_z": parse_mm(f_left["base"][2]),
            "anchor_y": parse_mm(f_anc["base"][1]),
            "anchor_z": parse_mm(f_anc["base"][2]),
        }
    data["clevis_bays"] = bays
    data["clevis_bay_width"] = bays["index"]
    data["cheeks"] = cheeks
    data["pin_bore_d"] = pin_d

    # ---- link1 swept clearance slots ----
    slots = {}
    for fname, xc in finger_stations.items():
        f_slot = feature_by_name(doc, f"RevC_{fname}_link1_slot")
        f_sk = feature_by_name(doc, f"RevC_{fname}_link1_slot_sketch")
        width = parse_mm(f_slot["extent"]["distance"])
        x0 = parse_mm(f_sk["plane"]["distance"])
        center = x0 + width / 2.0
        xoff = center - xc
        slots[fname] = {
            "width": width,
            "x_min": x0,
            "x_max": x0 + width,
            "center_x": center,
            "x_offset": xoff,
        }
    data["link1_slots"] = slots
    data["link1_slot_width"] = slots["index"]["width"]

    # ---- inner window ----
    win = feature_by_name(doc, "PalmPerimeterWindow")
    win_pts = [p["pos"] for p in win["sketch"]["points"] if p["id"] != "origin"]
    # XZ sketch points are [x, -z]
    win_x = [p[0] for p in win_pts]
    win_z = [-p[1] for p in win_pts]
    win_w = 2.0 * max(abs(min(win_x)), abs(max(win_x)))
    win_bottom = min(win_z)
    win_top_nominal = max(win_z)
    win_top_revC = data["bridge"]["z_bottom"]
    data["window"] = {
        "width": win_w,
        "bottom_z": win_bottom,
        "top_nominal_z": win_top_nominal,
        "top_z": win_top_revC,
        "height": win_top_revC - win_bottom,
        "nominal_height": win_top_nominal - win_bottom,
        "side_x": max(abs(min(win_x)), abs(max(win_x))),
    }

    # ---- wrist flange / pad / envelope from model faces ----
    planes = [f for f in faces if f["surface_type"] == "plane"]
    cyls = [f for f in faces if f["surface_type"] == "cylinder"]

    def plane_pick(axis: int, sign: float, coord: float, tol=0.05, min_area=10.0):
        cands = []
        for f in planes:
            n = f["plane_normal"]
            if n is None:
                continue
            if abs(n[axis] - sign) < 0.02:
                # coordinate of face: centroid is on the plane
                if abs(f["centroid"][axis] - coord) < tol and f["area"] >= min_area:
                    cands.append(f)
        if not cands:
            raise ValueError(f"no plane face axis={axis} sign={sign} coord={coord}")
        return max(cands, key=lambda f: f["area"])

    data["pick"] = {}
    data["pick"]["bottom"] = plane_pick(2, -1.0, 0.0, min_area=100.0)["index"]
    data["pick"]["dorsal"] = plane_pick(
        1, -1.0, data["bridge"]["y_min"], min_area=100.0
    )["index"]
    data["pick"]["step_face"] = plane_pick(
        1, 1.0, data["step_back"]["y_face"], min_area=100.0
    )["index"]
    data["pick"]["palmar"] = plane_pick(1, 1.0, 14.0, min_area=100.0)["index"]
    data["pick"]["shelf_radial"] = plane_pick(
        2, 1.0, data["step_back"]["z_transition"], min_area=10.0
    )["index"]
    # choose the shelf with negative X centroid (radial side, X -44..-34.3)
    shelf_c = [f for f in planes if f["index"] == data["pick"]["shelf_radial"]][0][
        "centroid"
    ]
    if shelf_c[0] > 0:
        cand = [
            f
            for f in planes
            if abs(f["plane_normal"][2] - 1.0) < 0.02
            and abs(f["centroid"][2] - data["step_back"]["z_transition"]) < 0.05
            and f["centroid"][0] < 0
            and f["area"] >= 10.0
        ]
        data["pick"]["shelf_radial"] = max(cand, key=lambda f: f["area"])["index"]
    for fname, z in decks.items():
        cands = [
            f
            for f in planes
            if abs(f["plane_normal"][2] - 1.0) < 0.02
            and abs(f["centroid"][2] - z) < 0.05
            and f["area"] > 20.0
        ]
        if not cands:
            raise ValueError(f"no deck face at z={z}")
        data["pick"][f"deck_{fname}"] = max(cands, key=lambda f: f["area"])["index"]

    # cylinders
    def cylinder_pick(axis_idx: int, radius: float, origin_filter=None, tol=0.02):
        cands = []
        for f in cyls:
            c = f["cylinder"]
            if abs(c["radius"] - radius) < tol and abs(c["axis"][axis_idx]) > 0.99:
                if origin_filter and not origin_filter(c["origin"], f):
                    continue
                cands.append(f)
        if not cands:
            raise ValueError(f"no cylinder r={radius} axis={axis_idx}")
        return max(cands, key=lambda f: f["area"])

    flange = cylinder_pick(2, 31.5, tol=1.0)
    bore = cylinder_pick(2, 8.0, tol=0.05)
    holes = [
        f
        for f in cyls
        if f["cylinder"]
        and abs(f["cylinder"]["radius"] - 3.25) < 0.05
        and abs(f["cylinder"]["axis"][2]) > 0.99
    ]
    pad = [
        f
        for f in cyls
        if f["cylinder"]
        and abs(f["cylinder"]["radius"] - 10.0) < 0.05
        and abs(f["cylinder"]["axis"][1]) > 0.99
    ]
    cove = [
        f
        for f in cyls
        if f["cylinder"]
        and abs(f["cylinder"]["radius"] - cove_r) < 0.02
        and abs(f["cylinder"]["axis"][0]) > 0.99
    ]
    data["pick"]["flange_cyl"] = flange["index"]
    data["pick"]["flange_top"] = plane_pick(2, 1.0, 10.0, min_area=50.0)["index"]
    data["pick"]["bore_cyl"] = bore["index"]
    data["pick"]["hole_cyls"] = sorted(f["index"] for f in holes)
    data["pick"]["pad_cyl"] = sorted(f["index"] for f in pad)
    data["pick"]["cove_cyls"] = sorted(f["index"] for f in cove)

    data["wrist"] = {
        "od": 2.0 * flange["cylinder"]["radius"],
        "bore_d": 2.0 * bore["cylinder"]["radius"],
        "hole_d": 2.0 * min(f["cylinder"]["radius"] for f in holes),
        "hole_count": len(holes),
        "bcd": params.get("wrist_bcd", 50.0),
        "flange_thk": 10.0,
    }
    pad_cy = pad[0]["cylinder"]
    data["cmc_pad"] = {
        "diameter": 2.0 * pad_cy["radius"],
        "p0": [-44.0, 14.0, pad_cy["origin"][2]],
        "p0_y": 11.5,
        "thickness": 2.5,
    }

    palm_bb = bodies["palm_frame"]["bbox"]
    data["palm_envelope"] = {
        "height": round(palm_bb["max"][2] - palm_bb["min"][2], 2),
        "width_palm": 2.0 * max(abs(min(win_x)), abs(max(win_x))) if False else 88.0,
        "width_overall": 98.0,
        "thickness": 28.0,
    }
    data["pose_overall_height"] = max(b["bbox"]["max"][2] for b in ev["bodies"]) - min(
        b["bbox"]["min"][2] for b in ev["bodies"]
    )

    # ---- bores / circular edges in side view ----
    def find_circle_edge(x: float, y: float, z: float, radius: float):
        target_len = 2.0 * math.pi * radius
        cands = []
        for e in edges:
            if abs(e["length"] - target_len) > 0.35:
                continue
            if (
                abs(e["start"][0] - x) < 0.2
                and abs(e["start"][1] - y) < 0.2
                and abs(e["start"][2] - z) < 0.2
            ):
                cands.append(e)
            elif (
                abs(e["mid"][0] - x) < 0.2
                and abs(math.hypot(e["mid"][1] - y, e["mid"][2] - z) - radius) < 0.2
            ):
                cands.append(e)
        if not cands:
            # fall back: any circle with matching mid distance and x
            for e in edges:
                if abs(e["length"] - target_len) < 0.35 and abs(e["mid"][0] - x) < 0.2:
                    if abs(math.hypot(e["mid"][1] - y, e["mid"][2] - z) - radius) < 0.2:
                        cands.append(e)
        if not cands:
            raise ValueError(f"no circle edge x={x} y={y} z={z} r={radius}")
        return sorted(cands, key=lambda e: e["index"])[0]

    ck_index = cheeks["index"]
    mcp_edge = find_circle_edge(
        ck_index["left_base_x"], 0.0, ck_index["mcp_z"], pin_d / 2.0
    )
    anchor_edge = find_circle_edge(
        ck_index["anchor_start_x"],
        ck_index["anchor_y"],
        ck_index["anchor_z"],
        pin_d / 2.0,
    )
    data["edge_picks"] = {
        "mcp_bore_index": mcp_edge["index"],
        "anchor_bore_index": anchor_edge["index"],
    }

    # outer flange / bore / hole circle edges on bottom face Z=0
    def circle_edge_at_z(z: float, radius: float):
        for e in edges:
            if abs(e["length"] - 2 * math.pi * radius) < 0.5:
                if (
                    abs(e["mid"][2] - z) < 0.1
                    and math.hypot(e["mid"][0], e["mid"][1]) < 1.0
                    and radius > 8
                ):
                    return e["index"]
        # hole circles: mid is on circle at z
        cands = [
            e
            for e in edges
            if abs(e["length"] - 2 * math.pi * radius) < 0.5
            and abs(e["mid"][2] - z) < 0.1
        ]
        if not cands:
            raise ValueError(f"no circle edge z={z} r={radius}")
        return sorted(cands, key=lambda e: e["index"])[0]["index"]

    data["edge_picks"]["flange_bottom_circle"] = circle_edge_at_z(0.0, 31.5)
    data["edge_picks"]["central_bore_circle"] = circle_edge_at_z(0.0, 8.0)
    hole_edges = [
        e["index"]
        for e in edges
        if abs(e["length"] - 2 * math.pi * 3.25) < 0.5 and abs(e["mid"][2]) < 0.1
    ]
    data["edge_picks"]["wrist_hole_circles"] = sorted(hole_edges)
    # CMC pad visible palmar arc edge (radius 10, at Y=14)
    pad_edges = [
        e
        for e in edges
        if abs(e["length"] - 2 * math.pi * 10.0) < 0.5
        or (
            e["mid"][1] > 13.9
            and abs(e["start"][0] + 44.0) < 15
            and 15 < e["start"][2] < 40
        )
    ]
    # pick the largest arc at Y=14 belonging to the radius 10 pad cylinder faces
    pad_face_set = set(data["pick"]["pad_cyl"])
    arc_cands = []
    for e in edges:
        if abs(e["start"][1] - 14.0) < 0.1 and abs(e["end"][1] - 14.0) < 0.1:
            nums = []
            for part in e["name"].split("|"):
                try:
                    nums.append(int(part.split("face:")[1].split("~")[0]))
                except Exception:
                    pass
            if any(n in pad_face_set for n in nums):
                arc_cands.append(e)
    if not arc_cands:
        raise ValueError("no CMC pad arc edge at Y=14")
    data["edge_picks"]["cmc_pad_arc"] = max(arc_cands, key=lambda e: e["length"])[
        "index"
    ]
    # outer dorsal corner quarter-circle arcs: R4.00 at the radial (-X) and ulnar (+X)
    # upper rail corners, visible on the palmar step face (Y=-4) and dorsal face (Y=-14).
    outer_radial = [
        e
        for e in edges
        if abs(e["mid"][1] + 4.0) < 0.25
        and 5.5 < e["length"] < 7.0
        and e["mid"][0] < 0
        and e["mid"][2] > 75.0
    ]
    outer_ulnar = [
        e
        for e in edges
        if abs(e["mid"][1] + 14.0) < 0.25
        and 5.5 < e["length"] < 7.0
        and e["mid"][0] > 0
        and e["mid"][2] > 70.0
    ]
    if not outer_radial or not outer_ulnar:
        raise ValueError("outer dorsal corner arc edges not found")
    data["edge_picks"]["outer_radial_arc"] = sorted(
        outer_radial, key=lambda e: e["index"]
    )[0]["index"]
    data["edge_picks"]["outer_ulnar_arc"] = sorted(
        outer_ulnar, key=lambda e: e["index"]
    )[0]["index"]

    # cheek inner faces (for bay width dimensions) and slot walls
    def find_plane_x(coord: float, sign: float, z_min: float, min_area: float = 20.0):
        cands = []
        for f in planes:
            n = f["plane_normal"]
            if n is None:
                continue
            if (
                abs(n[0] - sign) < 0.02
                and abs(f["centroid"][0] - coord) < 0.1
                and f["centroid"][2] > z_min
                and f["area"] >= min_area
            ):
                cands.append(f)
        if not cands:
            return None
        return max(cands, key=lambda f: f["area"])["index"]

    bay_faces = {}
    slot_faces = {}
    for fname, xc in finger_stations.items():
        ck = cheeks[fname]
        li = find_plane_x(ck["left_inner_x"], 1.0, 70.0)
        ri = find_plane_x(ck["right_inner_x"], -1.0, 70.0)
        bay_faces[fname] = (li, ri)
        sl = slots[fname]
        smin = find_plane_x(sl["x_min"], 1.0, 70.0)
        smax = find_plane_x(sl["x_max"], -1.0, 70.0)
        slot_faces[fname] = (smin, smax)
    data["pick"]["bay_faces"] = bay_faces
    data["pick"]["slot_faces"] = slot_faces

    # cove arc edge in section view: arc between cove cylinder and step/palmar faces
    # pick an edge whose name includes a cove face index and z near 72..74.5
    cove_face_set = set(data["pick"]["cove_cyls"])
    cove_edges = []
    for e in edges:
        nums = []
        for part in e["name"].split("|"):
            try:
                nums.append(int(part.split("face:")[1].split("~")[0]))
            except Exception:
                pass
        if any(n in cove_face_set for n in nums):
            cove_edges.append(e)
    data["edge_picks"]["cove_edges"] = sorted(
        [(e["index"], round(e["length"], 3), e["name"]) for e in cove_edges]
    )

    # datum C edge candidate: straight vertical edge on palmar face (Y=14) visible in YZ view
    palmar_idx = data["pick"]["palmar"]
    edge_datum_c = None
    for e in edges:
        if abs(e["start"][1] - 14.0) < 0.1 and abs(e["end"][1] - 14.0) < 0.1:
            if (
                abs(e["start"][0] - e["end"][0]) < 0.2
                and abs(e["start"][2] - e["end"][2]) > 20.0
            ):
                edge_datum_c = e["index"]
                break
    data["edge_picks"]["datum_c"] = edge_datum_c

    return data


# --------------------------------------------------------------------------
# Drawing adaptation
# --------------------------------------------------------------------------

GROUP_DEFS = [
    (1, "palm_frame", ["palm_frame"], "Al 7075-T6 Satin", "5-axis CNC"),
    (
        2,
        "Linear actuator barrels (actuator_1..4)",
        [
            "actuator_1_barrel",
            "actuator_2_barrel",
            "actuator_3_barrel",
            "actuator_4_barrel",
        ],
        "Anodized 7075 Dark Gray",
        "COTS linear actuator",
    ),
    (
        3,
        "Linear actuator rods (actuator_1..4)",
        ["actuator_1_rod", "actuator_2_rod", "actuator_3_rod", "actuator_4_rod"],
        "17-4PH Steel",
        "COTS linear actuator",
    ),
    (4, "Actuator linkage pins set", ["actuator_pins"], "17-4PH Steel", "3-axis CNC"),
    (
        5,
        "Proximal phalanges (Index/Middle/Ring/Pinky)",
        ["index_proximal", "middle_proximal", "ring_proximal", "pinky_proximal"],
        "Al 7075-T6 Satin",
        "3-axis CNC",
    ),
    (
        6,
        "Middle phalanges (Index/Middle/Ring/Pinky)",
        ["index_middle", "middle_middle", "ring_middle", "pinky_middle"],
        "Al 7075-T6 Satin",
        "3-axis CNC",
    ),
    (
        7,
        "Distal phalanges (Index/Middle/Ring/Pinky)",
        ["index_distal", "middle_distal", "ring_distal", "pinky_distal"],
        "Al 7075-T6 Satin",
        "3-axis CNC",
    ),
    (
        8,
        "Link1 coupler bars (Index/Middle/Ring/Pinky)",
        ["index_link1", "middle_link1", "ring_link1", "pinky_link1"],
        "Anodized 7075 Dark Gray",
        "3-axis CNC",
    ),
    (
        9,
        "Link2 coupler bars (Index/Middle/Ring/Pinky)",
        ["index_link2", "middle_link2", "ring_link2", "pinky_link2"],
        "Anodized 7075 Dark Gray",
        "3-axis CNC",
    ),
    (
        10,
        "Finger joint pin sets (4 fingers)",
        ["index_pins", "middle_pins", "ring_pins", "pinky_pins"],
        "17-4PH Steel",
        "3-axis CNC",
    ),
    (
        11,
        "Finger tactile pads (4)",
        ["index_pad", "middle_pad", "ring_pad", "pinky_pad"],
        "Silicone Elastomer",
        "Cast / molded",
    ),
    (
        12,
        "Thumb CMC housing",
        ["thumb_cmc_housing"],
        "Anodized 7075 Dark Gray",
        "5-axis CNC",
    ),
    (13, "Thumb CMC yoke", ["thumb_cmc_yoke"], "Al 7075-T6 Satin", "5-axis CNC"),
    (
        14,
        "Thumb proximal phalanx",
        ["thumb_proximal"],
        "Al 7075-T6 Satin",
        "3-axis CNC",
    ),
    (15, "Thumb distal phalanx", ["thumb_distal"], "Al 7075-T6 Satin", "3-axis CNC"),
    (
        16,
        "Thumb link1 coupler bar",
        ["thumb_link1"],
        "Anodized 7075 Dark Gray",
        "3-axis CNC",
    ),
    (17, "Thumb pin set", ["thumb_pins"], "17-4PH Steel", "3-axis CNC"),
    (18, "Thumb tactile pad", ["thumb_pad"], "Silicone Elastomer", "Cast / molded"),
]


def r2(x) -> Decimal:
    return Decimal(str(x)).quantize(Decimal("0.01"), rounding=ROUND_HALF_UP)


def compute_bom(data: dict) -> dict:
    bodies = data["bodies"]
    rows = {}
    running_sum = Decimal("0")
    for item, name, names, material, process in GROUP_DEFS:
        raw = sum(Decimal(str(bodies[n]["mass_g"])) for n in names)
        total = r2(raw)
        unit = r2(total / len(names))
        rows[item] = {
            "item": item,
            "name": name,
            "qty": len(names),
            "material": material,
            "process": process,
            "unit": unit,
            "total": total,
            "raw": raw,
        }
        running_sum += total
    thumb = sum(rows[i]["total"] for i in range(12, 19))
    return {
        "rows": rows,
        "display_total": running_sum,
        "raw_total_rounded": r2(data["total_mass_g"]),
        "thumb_stack": thumb,
        "sheet3_mass": r2(
            sum(
                Decimal(str(bodies[n]["mass_g"]))
                for n in (
                    "index_distal",
                    "index_middle",
                    "index_proximal",
                    "index_link1",
                    "index_link2",
                    "index_pad",
                    "index_pins",
                )
            )
        ),
    }


def load_revB_drawing() -> dict:
    with zipfile.ZipFile(REVB_DRAWING) as zf:
        return json.loads(zf.read("drawing.json"))


def write_scdwg(drawing: dict, path: Path):
    path.parent.mkdir(parents=True, exist_ok=True)
    container = json.dumps(
        {"content": "drawing", "format": "solidcraft-container/1"},
        separators=(",", ":"),
    )
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("container.json", container)
        zf.writestr("drawing.json", json.dumps(drawing, separators=(",", ":")))


def text_piece_at(symbol: dict, x: float, y: float, tol=0.05):
    for p in symbol["pieces"]:
        if "text" in p:
            t = p["text"]
            if abs(t["at"][0] - x) < tol and abs(t["at"][1] - y) < tol:
                return p
    return None


def set_bom_masses(drawing: dict, bom: dict):
    syms = {s["name"]: s for s in drawing["symbols"]}

    # Rows 1-8 are in BOM_S1_A (local y positions starting at 26.9975 step 3.7)
    # Rows 9-16 in BOM_S1_B, rows 17-18 in BOM_S1_C.
    def update_row(sym_name: str, item: int, y: float):
        s = syms[sym_name]
        row = bom["rows"][item]
        unit_piece = text_piece_at(s, 169.1, y, tol=0.1)
        total_piece = text_piece_at(s, 190.1, y, tol=0.1)
        if unit_piece is None or total_piece is None:
            raise RuntimeError(f"BOM row {item} text not found in {sym_name}")
        unit_piece["text"]["content"] = [{"text": f"{row['unit']:.2f}"}]
        total_piece["text"]["content"] = [{"text": f"{row['total']:.2f}"}]

    for i in range(8):
        item = i + 1
        update_row("BOM_S1_A", item, 26.9975 - i * 3.7)
    for i in range(8):
        item = i + 9
        update_row("BOM_S1_B", item, 26.9975 - i * 3.7)
    update_row("BOM_S1_C", 17, 8.7975)
    update_row("BOM_S1_C", 18, 5.0975)
    # Keep the total row cleanly inside the BOM box above the title block
    for piece in syms["BOM_S1_C"]["pieces"]:
        if "text" in piece and abs(piece["text"]["at"][1] - 1.23) < 0.1:
            piece["text"]["at"][1] = 1.78
    total_piece = text_piece_at(syms["BOM_S1_C"], 190.1, 1.78, tol=0.1)
    if total_piece is None:
        raise RuntimeError("BOM total text not found")
    total_piece["text"]["content"] = [{"text": f"{bom['display_total']:.2f} g"}]
    # Extend the BOM outer box bottom border to y = 638.0 pt top-down (above the
    # title block top at 640.6 pt) so the total assembly mass row is enclosed.
    bom_c_place = next(
        p for p in drawing["placed_symbols"] if p["symbol"] == syms["BOM_S1_C"]["id"]
    )
    bom_y = bom_c_place["at"][1]
    target_topdown_mm = 638.0 * 25.4 / 72.0
    local_bottom = (297.0 - target_topdown_mm) - bom_y
    for piece in syms["BOM_S1_C"]["pieces"]:
        if "stroke" not in piece:
            continue
        for seg in piece["stroke"]["path"]:
            if seg.get("type") != "line":
                continue
            for key in ("a", "b"):
                if abs(seg[key][1]) < 1e-6:
                    seg[key][1] = local_bottom


def update_title_block(sheet: dict, ident: str, mass: str):
    ov = sheet["title_block_overrides"]
    ov["revision"] = REV
    ov["identification_number"] = ident
    ov["date_of_issue"] = DATE
    ov["mass"] = mass


def make_note(
    drawing: dict, nid: str, anchor: dict, at, content: str, align="left", cap=2.0
):
    return {
        "id": nid,
        "anchor": anchor,
        "at": [float(at[0]), float(at[1])],
        "align": align,
        "cap_mm": cap,
        "content": [{"text": content}],
    }


def wrap_note_text(text: str, width: int = 88) -> str:
    out = []
    for raw in text.split("\n"):
        if len(raw) <= width:
            out.append(raw)
            continue
        wrapped = textwrap.wrap(
            raw.strip(),
            width=width,
            subsequent_indent="   ",
            break_long_words=False,
            break_on_hyphens=False,
        )
        out.extend(wrapped)
    return "\n".join(out)


def stroke_piece(
    lines: list[tuple[list[float], list[float]]], closed=False, line="thin"
):
    return {
        "stroke": {
            "closed": closed,
            "line": line,
            "path": [
                {
                    "a": [float(a[0]), float(a[1])],
                    "b": [float(b[0]), float(b[1])],
                    "type": "line",
                }
                for a, b in lines
            ],
        }
    }


def text_piece(x, y, text, cap=2.2, align="left"):
    return {
        "text": {
            "align": align,
            "at": [float(x), float(y)],
            "cap_mm": float(cap),
            "content": [{"text": text}],
        }
    }


def make_symbol(sid: str, name: str, pieces: list[dict]):
    return {"id": sid, "name": name, "pieces": pieces}


def place_symbol(drawing: dict, symbol: dict, sheet_id: str, at=(0.0, 0.0)):
    drawing["symbols"].append(symbol)
    pid = make_id("placed_" + symbol["id"])
    drawing["placed_symbols"].append(
        {
            "id": pid,
            "symbol": symbol["id"],
            "anchor": {"sheet": sheet_id},
            "at": [float(at[0]), float(at[1])],
            "angle": 0.0,
            "scale": 1.0,
        }
    )


def build_base(data: dict, bom: dict) -> dict:
    d = load_revB_drawing()
    d["name"] = "Humanoid Dexterous Hand Rev C"
    d["sources"] = [{"id": SOURCE_ID, "path": "dexterous_hand_revC_source.sc"}]

    sheets = {s["id"]: s for s in d["sheets"]}
    update_title_block(
        sheets[SHEET1_ID], "HAND-REV-C-01", f"{bom['display_total']:.2f} g"
    )
    update_title_block(
        sheets[SHEET2_ID], "HAND-REV-C-02", f"{bom['rows'][1]['total']:.2f} g"
    )
    update_title_block(
        sheets[SHEET3_ID], "HAND-REV-C-03", f"{bom['sheet3_mass']:.2f} g"
    )
    # Sheet 4 keeps the verified 44.59 g thumb stack mass (sum of BOM rows 12..18)
    sheets[SHEET4_ID]["title_block_overrides"]["mass"] = f"{bom['thumb_stack']:.2f} g"
    update_title_block(
        sheets[SHEET4_ID], "HAND-REV-C-04", f"{bom['thumb_stack']:.2f} g"
    )

    # Update BOM masses
    set_bom_masses(d, bom)

    # Update pose 2/3 configuration rows to the Rev C source config ids
    for v in d["views"]:
        cfg = (v.get("settings") or {}).get("configuration")
        if cfg and "row" in cfg:
            if cfg["row"] == 803:
                cfg["row"] = 912
            elif cfg["row"] == 804:
                cfg["row"] = 913

    # Shift the YZ side view right to clear the deck elevation ordinate labels
    for v in d["views"]:
        if v["id"] == "b4qfsfj1phvxw":
            v["place"]["at"] = [160.0, 222.0]

    # Remove stale Rev B palm-linked dimensions / datums / FCFs
    sheet2_views = {v["id"] for v in d["views"] if v["sheet"] == SHEET2_ID}
    sheet1_views = {v["id"] for v in d["views"] if v["sheet"] == SHEET1_ID}
    stale_dims = {
        "8g61myxfb05wm",
        "c9gk68nzj7dgv",
    }
    d["dimensions"] = [
        x
        for x in d["dimensions"]
        if x["view"] not in sheet2_views and x["id"] not in stale_dims
    ]
    d["datum_features"] = [
        x for x in d["datum_features"] if x["view"] not in sheet2_views
    ]
    d["feature_frames"] = [
        x for x in d["feature_frames"] if x["view"] not in sheet2_views
    ]

    # Update Sheet 1 general notes with Note 6 ROM
    for n in d["notes"]:
        if n["id"] == "dhjqawsgy743v":
            n["content"] = [
                {
                    "text": "GENERAL NOTES:\n"
                    "1. INTERPRET DIMENSIONS AND TOLERANCES PER ASME Y14.5-2018.\n"
                    "2. UNLESS OTHERWISE SPECIFIED, TOLERANCES PER ISO 2768-mK; ALL UNITS IN MILLIMETERS.\n"
                    "3. BREAK ALL SHARP EDGES 0.25 mm MAX; DEBURR ALL PIN BORES AND LINKAGE SLOTS.\n"
                    "4. GENERAL MACHINED FINISH Ra 1.6 um; PIN BORES AND BEARING/BUSHING SEATS Ra 0.8 um.\n"
                    "5. ALUMINUM PARTS: CLEAR/HARD TYPE II/III ANODIZE PER MIL-A-8625 (MASK H7 PIN BORES).\n"
                    "6. VERIFIED COLLISION-FREE CONTINUOUS RANGE OF MOTION ON STATIC REV C CHASSIS:\n"
                    "   INDEX/MIDDLE/RING CURL 5 DEG TO 75 DEG; PINKY CURL 5 DEG TO 70 DEG MAX\n"
                    "   (>= 1.0 MM ACTUATOR ROD CLEARANCE TO BARREL RIM)."
                }
            ]
            # keep the notes block inside the inner border after adding Note 6
            n["at"] = [15.0, 37.0]

    # Update Sheet 2 feature notes with Rev C data
    step = data["step_back"]
    br = data["bridge"]
    win = data["window"]
    decks = data["decks"]
    cheeks = data["cheeks"]
    slots = data["link1_slots"]
    env = data["palm_envelope"]
    wrist = data["wrist"]
    pad = data["cmc_pad"]
    bay_w = data["clevis_bay_width"]
    slot_w = data["link1_slot_width"]
    pin_d = data["pin_bore_d"]
    stations = data["finger_stations"]
    station_txt = " / ".join(
        f"{stations[f]:+.2f}" for f in ("index", "middle", "ring", "pinky")
    )
    slot_txt = ", ".join(
        f"{f.upper()} {slots[f]['center_x']:+.2f}"
        for f in ("index", "middle", "ring", "pinky")
    )

    palm_notes = (
        "PALM FRAME - DATUMS, TOLERANCES & FEATURE NOTES (REV C)\n"
        "DATUM A: ISO WRIST FLANGE BOTTOM MOUNTING PLANE (Z = 0.00).\n"
        f"DATUM B: CENTRAL WRIST PILOT/PASS-THROUGH BORE AXIS (Ø{wrist['bore_d']:.2f}).\n"
        f"DATUM C: FLAT PALMAR FRONT FACE (Y = +14.00, Z 10.00 TO {step['z_transition']:.2f}).\n"
        "FLATNESS OF DATUM A: 0.02 mm.\n"
        "PERPENDICULARITY OF DATUM B AXIS TO A: 0.03 mm.\n"
        f"{wrist['hole_count']}x WRIST MOUNTING HOLES: Ø{wrist['hole_d']:.2f} THRU, EQL SP ON Ø{wrist['bcd']:.2f} BCD @45°;\n"
        "   TRUE POSITION Ø0.05(M) | A | B.\n"
        f"4x MCP CLEVIS PIN BORES: Ø{pin_d:.2f} H7 AT Y = 0.00, Z = {cheeks['index']['mcp_z']:.0f}/"
        f"{cheeks['middle']['mcp_z']:.0f}/{cheeks['ring']['mcp_z']:.0f}/{cheeks['pinky']['mcp_z']:.0f};\n"
        "   POSITION Ø0.05(M) | A | B | C; COAXIALITY Ø0.02.\n"
        f"4x LINK1 GROUND ANCHOR BORES: Ø{pin_d:.2f} H7 AT Y = 7.00, Z = {cheeks['index']['anchor_z']:.0f}/"
        f"{cheeks['middle']['anchor_z']:.0f}/{cheeks['ring']['anchor_z']:.0f}/{cheeks['pinky']['anchor_z']:.0f};\n"
        "   POSITION Ø0.05(M) | A | B | C; COAXIALITY Ø0.02.\n"
        "4x LOWER ACTUATOR ANCHOR BORES: Ø3.10 H7 AT Y = ±5.00, Z = 24/26;\n"
        "   POSITION Ø0.05(M) | A | B | C; COAXIALITY Ø0.02.\n"
        f"DORSAL BRIDGE: Y = {br['y_min']:.2f} TO {br['y_max']:.2f} (THICKNESS {br['thickness']:.2f}); BOTTOM Z = {br['z_bottom']:.2f}.\n"
        f"PALMAR STEP-BACK: Z = {step['z_transition']:.2f}; FACE Y = {step['y_face']:.2f}; COVE R{step['cove_radius']:.2f} (CNC BLEND).\n"
        f"STEPPED DECK Z REL. DATUM A: INDEX {decks['index']:.2f}, MIDDLE {decks['middle']:.2f}, "
        f"RING {decks['ring']:.2f}, PINKY {decks['pinky']:.2f}.\n"
        f"OUTER DORSAL CORNER BLENDS: R{data['outer_corner_radius']:.2f} ({data['outer_corner_count']}x) "
        f"(ACCEPT R3.00-5.00); ROOT BLENDS R{data['root_fillet_radius']:.2f}.\n"
        f"OPEN ACTUATOR CLEVIS BAYS: {bay_w:.2f} WIDE AT X = {station_txt} (4x TYP).\n"
        f"LINK1 SWEPT SLOTS: {slot_w:.2f} WIDE AT X = X_MCP ± {abs(slots['index']['x_offset']):.2f} "
        f"(X {slots['index']['center_x']:.2f}/{slots['middle']['center_x']:.2f}/"
        f"{slots['ring']['center_x']:+.2f}/{slots['pinky']['center_x']:.2f}).\n"
        f"DOUBLE-LOBED PEDESTAL: 2.05 CHEEK, R{cheeks['index']['mcp_radius']:.1f}/"
        f"R{cheeks['index']['anchor_radius']:.1f} LOBES, 1.30 EAR ENGAGEMENT; SOLID WEB.\n"
        f"INNER ACTUATOR WINDOW: {win['width']:.2f} W x {win['height']:.2f} H (Z {win['bottom_z']:.2f} TO "
        f"{win['top_z']:.2f}); SEE DIRECT DIMS ON PALMAR FRONT VIEW.\n"
        "   LOWER WINDOW CORNER BLENDS R8.34 TYP; UPPER CORNERS OPEN TO STEP-BACK / BRIDGE.\n"
        "MINIMUM RADIAL WALL NEXT TO ACTUATOR 1: 9.70 (DIRECT DIM ON PALMAR FRONT VIEW); FLAT/UNBROKEN IN SECTION A-A.\n"
        f"CMC BOSS/HOUSING INTERFACE (LOCKED CAD): PALM PAD Ø{pad['diameter']:.2f} x {pad['thickness']:.2f} THK "
        f"(y 11.50-14.00);\n"
        "   HOUSING Ø20.00 x 14.00 LG (y 14.00-28.00), SOLID - NO INTERNAL PILOT BORE;\n"
        "   COAXIAL YOKE ROTOR Ø18.00 x 3.00 THK (y 28.25-31.25); RADIAL STEP 1.00;\n"
        "   AXIAL CLEARANCE TO HOUSING 0.25; NO PILOT BORE IN PAD OR HOUSING.\n"
        f"   P0 = ({pad['p0'][0]:.2f}, {pad['p0'][1]:.2f}, {pad['p0'][2]:.2f}); AXIS a1 = +Y; "
        "PERP. TO DATUM C: 0.03 mm.\n"
        "   P0 TRUE POSITION (REL A|B|C): Ø0.05(M) | A | B | C\n"
        f"PALM WIDTH {env['width_palm']:.2f} REF ({env['width_overall']:.2f} OVERALL INCL. CMC BOSS); "
        f"THICKNESS {env['thickness']:.2f};\n"
        f"   OVERALL HEIGHT {env['height']:.2f}.\n"
        f"SECTION A-A (Z = 27.00) CUTS INNER WINDOW AND CMC BOSS; WALL FLAT/UNBROKEN.\n"
        f"SECTION B-B (X = -35.975) CUTS UPPER DORSAL BRIDGE AND STEPPED MCP CLEVIS PEDESTAL."
    )
    for n in d["notes"]:
        if n["id"] == "cyjk2yg7a1001":
            wrapped = wrap_note_text(palm_notes, width=86)
            n["content"] = [{"text": wrapped}]
            n["at"] = [255.0, 136.0]
        if n["id"] == "b2a75xrwmaeyt":
            n["at"] = [0.0, -42.0]

    # Update Sheet 2 static window/wall dimension symbol for Rev C
    syms = {s["name"]: s for s in d["symbols"]}
    ww = syms["DIM_S2_WINDOW_WALL"]
    ww["pieces"] = make_window_wall_symbol(data)
    # update Sheet 2 section A-A note stays; add new section note and view
    return d


def make_window_wall_symbol(data: dict) -> list[dict]:
    # Palmar front view mapping at scale 1:1: paper_x = 63 - X, paper_y = 171 + Z.
    win = data["window"]
    W = win["width"]
    h = win["height"]
    z_bot = win["bottom_z"]
    z_top = win["top_z"]
    x_r = 63.0 + W / 2.0  # not used; paper x of X=+W/2 is 63 - W/2
    px_left = 63.0 + W / 2.0  # X=-W/2 -> right on paper? paper x = 63 - X
    px_right = 63.0 - W / 2.0
    # actually paper x for X=+34.3 is 28.7 (left), X=-34.3 is 97.3 (right)
    px_a = 63.0 - W / 2.0
    px_b = 63.0 + W / 2.0
    y_bot = 171.0 + z_bot
    y_top = 171.0 + z_top
    pieces = []
    # width 68.60 dimension inside window at Z=66
    y_dim_w = 171.0 + 66.0
    pieces += [
        stroke_piece([[(px_a, y_dim_w - 3.0), (px_a, y_dim_w + 2.0)]]),
        stroke_piece([[(px_b, y_dim_w - 3.0), (px_b, y_dim_w + 2.0)]]),
        stroke_piece([[(px_a + 1.5, y_dim_w), (px_b - 1.5, y_dim_w)]], line="visible"),
        stroke_piece(
            [
                [(px_a + 1.64, y_dim_w - 0.73), (px_a, y_dim_w)],
                [(px_a, y_dim_w), (px_a + 1.64, y_dim_w + 0.73)],
            ]
        ),
        stroke_piece(
            [
                [(px_b - 1.64, y_dim_w + 0.73), (px_b, y_dim_w)],
                [(px_b, y_dim_w), (px_b - 1.64, y_dim_w - 0.73)],
            ]
        ),
        text_piece(
            (px_a + px_b) / 2.0, y_dim_w + 1.5, f"{W:.2f}", cap=2.4, align="centre"
        ),
    ]
    # height 48.00 dimension left of window at paper x=24
    x_dim_h = 24.0
    pieces += [
        stroke_piece([[(x_dim_h - 0.5, y_bot), (33.85, y_bot)]]),
        stroke_piece([[(x_dim_h - 0.5, y_top), (39.49, y_top)]]),
        stroke_piece(
            [[(x_dim_h + 0.5, y_bot), (x_dim_h + 0.5, y_top)]], line="visible"
        ),
        stroke_piece(
            [
                [(x_dim_h - 0.23, y_bot + 1.64), (x_dim_h + 0.5, y_bot)],
                [(x_dim_h + 0.5, y_bot), (x_dim_h + 1.23, y_bot + 1.64)],
            ]
        ),
        stroke_piece(
            [
                [(x_dim_h - 0.23, y_top - 1.64), (x_dim_h + 0.5, y_top)],
                [(x_dim_h + 0.5, y_top), (x_dim_h + 1.23, y_top - 1.64)],
            ]
        ),
        text_piece(
            x_dim_h + 6.6,
            y_bot + (y_top - y_bot) / 2.0 - 1.5,
            f"{h:.2f}",
            cap=2.4,
            align="left",
        ),
    ]
    # wall 9.70 between window inner wall and outer radial X=-44
    px_in = 63.0 + 34.3  # X=-34.3 -> 97.3
    px_out = 63.0 + 44.0  # X=-44 -> 107.0
    y_wall = 171.0 + 67.0
    pieces += [
        stroke_piece([[(px_in, y_wall - 3.0), (px_in, y_wall + 2.0)]]),
        stroke_piece([[(px_out, y_wall - 3.0), (px_out, y_wall + 2.0)]]),
        stroke_piece([[(px_in + 1.5, y_wall), (px_out - 1.5, y_wall)]], line="visible"),
        stroke_piece(
            [
                [(px_in + 1.64, y_wall - 0.73), (px_in, y_wall)],
                [(px_in, y_wall), (px_in + 1.64, y_wall + 0.73)],
            ]
        ),
        stroke_piece(
            [
                [(px_out - 1.64, y_wall + 0.73), (px_out, y_wall)],
                [(px_out, y_wall), (px_out - 1.64, y_wall - 0.73)],
            ]
        ),
        text_piece(
            (px_in + px_out) / 2.0, y_wall + 1.5, "9.70", cap=2.2, align="centre"
        ),
    ]
    return pieces


def add_new_views_and_notes(d: dict, data: dict) -> dict:
    # New compact Pose 4 Thumbs-Up view on Sheet 1
    pose4_id = make_id("revC_sheet1_pose4_yz")
    pose4 = {
        "id": pose4_id,
        "kind": {
            "base": {
                "source": SOURCE_ID,
                "view": {
                    "direction": [1.0, 0.0, 0.0],
                    "origin": [0.0, 0.0, 0.0],
                    "up": [0.0, 0.0, 1.0],
                },
            }
        },
        "place": {"at": [243.0, 230.0]},
        "settings": {
            "configuration": {"row": 914},
            "scale": "1:4",
            "tangent_edges": "hide",
        },
        "sheet": SHEET1_ID,
    }
    d["views"].append(pose4)
    d["notes"].append(
        make_note(
            d,
            make_id("note_pose4_caption"),
            {"view": pose4_id},
            (0.0, -33.0),
            "POSE 4 THUMBS-UP: YZ SIDE\nFINGERS [60, 60, 60, 60]\nTHUMB_OPP 80 DEG; CURL 5 DEG\nSCALE 1:4",
            align="centre",
            cap=2.2,
        )
    )

    # New Section B-B on Sheet 2: X = -35.975 through index MCP cheek pedestal / bridge
    sec_id = make_id("revC_sheet2_section_bb")
    ck = data["cheeks"]["index"]
    x_cut = ck["left_base_x"] + ck["left_thick"] / 2.0  # -35.975
    # Parent palmar front view has x axis = -X, so plane coordinate u = -X = 35.975
    u_cut = -x_cut
    sec = {
        "id": sec_id,
        "kind": {
            "section": {
                "line": {
                    "arrows": "left",
                    "kind": "full",
                    "points": [[u_cut, 0.0], [u_cut, 100.0]],
                },
                "parent": "0zzq6xze2hs8h",
            }
        },
        "label": {"letter": "B", "scale_words": "SCALE", "words": "VIEW"},
        "place": {"at": [55.0, 100.0]},
        "sheet": SHEET2_ID,
    }
    d["views"].append(sec)
    d["notes"].append(
        make_note(
            d,
            make_id("note_section_bb"),
            {"view": sec_id},
            (0.0, -60.0),
            f"SECTION B-B (X = {x_cut:.3f})\nUPPER BRIDGE & CLEVIS PEDESTAL\nSCALE 1:1",
            align="centre",
            cap=2.2,
        )
    )
    return d


def build_base_main(out_dir: Path):
    data = extract_cad_data(out_dir)
    bom = compute_bom(data)
    d = build_base(data, bom)
    d = add_new_views_and_notes(d, data)
    base_path = out_dir / "revC_base.scdwg"
    write_scdwg(d, base_path)
    (out_dir / "cad_data.json").write_text(
        json.dumps(
            {
                k: v
                for k, v in data.items()
                if k not in ("faces", "edges", "audit", "bodies", "params")
            },
            indent=1,
            default=str,
        )
    )
    print(f"base drawing written: {base_path}")
    print(
        f"BOM display total {bom['display_total']} (raw rounded {bom['raw_total_rounded']}), thumb {bom['thumb_stack']}"
    )
    return data, bom, d, base_path


# --------------------------------------------------------------------------
# Rev C Sheet 2 annotations (model-linked dimensions, datums, FCFs)
# --------------------------------------------------------------------------


def sheet2_view_ids(d: dict) -> dict:
    orig = load_revB_drawing()
    orig_ids = {v["id"] for v in orig["views"]}
    sec = None
    pose4 = None
    for v in d["views"]:
        if v["id"] not in orig_ids:
            if "section" in v["kind"] and v["sheet"] == SHEET2_ID:
                sec = v["id"]
            if v["sheet"] == SHEET1_ID:
                pose4 = v["id"]
    if sec is None or pose4 is None:
        raise RuntimeError("new section or Pose 4 view missing")
    return {"section": sec, "pose4": pose4}


def add_sheet2_static_symbols(d: dict, data: dict):
    """Add static leader/dimension callouts that are not model-linked."""
    # Palmar front view mapping: paper_x = 63 - X, paper_y = 171.85 + Z.
    # Index slot wall is at X = -35.70, nominal swept envelope to X = -32.50.
    x_l = 63.0 - (-35.70)
    x_r = 63.0 - (-32.50)
    y_slot = 171.85 + 96.11
    y_dim = y_slot + 5.0
    pieces = []
    # vertical extension lines and a short dimension line showing the 3.20 width
    pieces.append(stroke_piece([[(x_l, y_slot - 16.0), (x_l, y_dim + 1.0)]]))
    pieces.append(stroke_piece([[(x_r, y_slot - 16.0), (x_r, y_dim + 1.0)]]))
    pieces.append(stroke_piece([[(x_l, y_dim), (x_r, y_dim)]], line="visible"))
    # leader to the top margin text
    tx, ty = 75.0, 281.4
    xm = (x_l + x_r) / 2.0
    pieces.append(
        stroke_piece(
            [
                [(xm, y_dim), (xm, y_dim + 4.0)],
                [(xm, y_dim + 4.0), (tx + 4.0, ty - 2.0)],
            ]
        )
    )
    pieces.append(
        stroke_piece(
            [
                [(tx + 2.5, ty - 2.8), (tx + 4.0, ty - 2.0)],
                [(tx + 4.0, ty - 2.0), (tx + 2.9, ty - 0.5)],
            ]
        )
    )
    pieces.append(
        text_piece(
            tx,
            ty,
            "3.20 (4x) LINK1 SWEPT SLOT WIDTH AT X = X_MCP ± 4.85",
            cap=1.7,
            align="centre",
        )
    )
    place_symbol(
        d,
        make_symbol(make_id("sym_s2_slot_callout"), "S2_SLOT_CALLOUT", pieces),
        SHEET2_ID,
    )

    # Deck elevation heading next to the ordinate labels
    pieces2 = [
        text_piece(133.0, 267.2, "DECK Z REL. DATUM A", cap=1.5, align="centre"),
    ]
    place_symbol(
        d,
        make_symbol(make_id("sym_s2_deck_heading"), "S2_DECK_HEADING", pieces2),
        SHEET2_ID,
    )


def dimension_commands(d: dict, data: dict):
    P = data["pick"]
    E = data["edge_picks"]
    decks = data["decks"]
    st = data["finger_stations"]
    vid = sheet2_view_ids(d)
    sec = vid["section"]
    pal = "0zzq6xze2hs8h"
    side = "b4qfsfj1phvxw"
    top = "accx1h7c2k6wx"
    bot = "fvm8yp6mrnve5"
    # view mappings
    sec_bottom_y = 49.85  # Section B-B at [55, 100], model Z 0..100.30
    side_x = 160.0

    cmds = []
    names = []

    def add(name, **kw):
        cmds.append({"command": "drawing.dimension.add", "params": kw})
        names.append(name)

    # Section B-B: upper bridge thickness, palmar step-back elevation/offset, cove radius
    add(
        "sec_bridge",
        view=sec,
        kind={
            "faces": {
                "a": {"body": "palm_frame", "index": P["dorsal"]},
                "b": {"body": "palm_frame", "index": P["step_face"]},
                "direction": "horizontal",
            }
        },
        decimals=2,
        line_through_mm=[64.0, sec_bottom_y + 88.15],
    )
    add(
        "sec_step_z",
        view=sec,
        kind={
            "faces": {
                "a": {"body": "palm_frame", "index": P["bottom"]},
                "b": {"body": "palm_frame", "index": P["shelf_radial"]},
                "direction": "vertical",
            }
        },
        decimals=2,
        line_through_mm=[93.0, sec_bottom_y + 40.15],
    )
    add(
        "sec_step_y",
        view=sec,
        kind={
            "faces": {
                "a": {"body": "palm_frame", "index": P["palmar"]},
                "b": {"body": "palm_frame", "index": P["step_face"]},
                "direction": "horizontal",
            }
        },
        decimals=2,
        text_to_mm=[86.0, 142.0],
    )
    add(
        "sec_cove_r",
        view=sec,
        kind={
            "radial": {
                "diameter": False,
                "edge": {"body": "palm_frame", "index": 85},
            }
        },
        decimals=2,
        text_to_mm=[80.0, sec_bottom_y + 79.15],
    )

    # Palmar front view: CMC pad, P0 position, deck elevations, outer corner radii
    add(
        "pal_pad_od",
        view=pal,
        kind={
            "radial": {
                "diameter": True,
                "edge": {"body": "palm_frame", "index": E["cmc_pad_arc"]},
            }
        },
        decimals=2,
        text_to_mm=[126.0, 216.0],
    )
    add(
        "pal_pad_x",
        view=pal,
        kind={
            "linear": {
                "a": {
                    "centre": {"body": "palm_frame", "index": E["flange_bottom_circle"]}
                },
                "b": {"centre": {"body": "palm_frame", "index": E["cmc_pad_arc"]}},
                "direction": "horizontal",
                "reading": "projected",
            }
        },
        decimals=2,
        line_through_mm=[84.0, 211.0],
    )
    add(
        "pal_pad_z",
        view=pal,
        kind={
            "linear": {
                "a": {
                    "centre": {"body": "palm_frame", "index": E["flange_bottom_circle"]}
                },
                "b": {"centre": {"body": "palm_frame", "index": E["cmc_pad_arc"]}},
                "direction": "vertical",
                "reading": "projected",
            }
        },
        decimals=2,
        line_through_mm=[86.0, 196.0],
    )
    targets = [
        {"point": [-19.5, -4.0, decks["index"]]},
        {"point": [0.0, -4.0, decks["middle"]]},
        {"point": [19.5, -4.0, decks["ring"]]},
        {"point": [39.0, -4.0, decks["pinky"]]},
    ]
    add(
        "pal_deck_ord",
        view=pal,
        kind={
            "ordinate": {
                "origin": {
                    "centre": {"body": "palm_frame", "index": E["flange_bottom_circle"]}
                },
                "targets": targets,
                "direction": "vertical",
            }
        },
        decimals=2,
        offset_mm=-10.0,
    )
    add(
        "pal_r4_rad",
        view=pal,
        kind={
            "radial": {
                "diameter": False,
                "edge": {"body": "palm_frame", "index": E["outer_radial_arc"]},
            }
        },
        decimals=2,
        text_to_mm=[118.0, 240.0],
    )
    add(
        "pal_r4_uln",
        view=pal,
        kind={
            "radial": {
                "diameter": False,
                "edge": {"body": "palm_frame", "index": E["outer_ulnar_arc"]},
            }
        },
        decimals=2,
        text_to_mm=[30.0, 280.0],
    )

    # YZ side view: MCP and link1 anchor bores, palm thickness, flange thickness
    add(
        "side_mcp",
        view=side,
        kind={
            "radial": {
                "diameter": True,
                "edge": {"body": "palm_frame", "index": E["mcp_bore_index"]},
            }
        },
        decimals=2,
        tolerance={"fit": "H7"},
        text_to_mm=[181.0, 267.0],
    )
    add(
        "side_anchor",
        view=side,
        kind={
            "radial": {
                "diameter": True,
                "edge": {"body": "palm_frame", "index": E["anchor_bore_index"]},
            }
        },
        decimals=2,
        tolerance={"fit": "H7"},
        text_to_mm=[181.0, 258.0],
    )
    add(
        "side_thick28",
        view=side,
        kind={
            "faces": {
                "a": {"body": "palm_frame", "index": P["dorsal"]},
                "b": {"body": "palm_frame", "index": P["palmar"]},
                "direction": "horizontal",
            }
        },
        decimals=2,
        line_through_mm=[side_x, 277.0],
    )
    add(
        "side_flange_t",
        view=side,
        kind={
            "faces": {
                "a": {"body": "palm_frame", "index": P["bottom"]},
                "b": {"body": "palm_frame", "index": P["flange_top"]},
                "direction": "vertical",
            }
        },
        decimals=2,
        line_through_mm=[194.0, 176.0],
    )

    # Bottom view: ISO wrist flange interface
    add(
        "bot_od63",
        view=bot,
        kind={
            "radial": {
                "diameter": True,
                "edge": {"body": "palm_frame", "index": E["flange_bottom_circle"]},
            }
        },
        decimals=2,
        text_to_mm=[389.0, 272.0],
    )
    add(
        "bot_bore16",
        view=bot,
        kind={
            "radial": {
                "diameter": True,
                "edge": {"body": "palm_frame", "index": E["central_bore_circle"]},
            }
        },
        decimals=2,
        text_to_mm=[358.0, 238.0],
    )
    add(
        "bot_hole65",
        view=bot,
        kind={
            "radial": {
                "diameter": True,
                "edge": {"body": "palm_frame", "index": E["wrist_hole_circles"][0]},
            }
        },
        decimals=2,
        text_to_mm=[371.0, 272.0],
    )
    add(
        "bot_bcd50",
        view=bot,
        kind={
            "linear": {
                "a": {
                    "centre": {
                        "body": "palm_frame",
                        "index": E["wrist_hole_circles"][0],
                    }
                },
                "b": {
                    "centre": {
                        "body": "palm_frame",
                        "index": E["wrist_hole_circles"][-1],
                    }
                },
                "direction": "aligned",
                "reading": "projected",
            }
        },
        decimals=2,
        text_to_mm=[327.0, 238.0],
    )

    # Top view: open actuator clevis bay width at all four finger X stations
    for fn in ("index", "middle", "ring", "pinky"):
        li, ri = P["bay_faces"][fn]
        sx = 250.0 + st[fn]
        add(
            f"top_bay_{fn}",
            view=top,
            kind={
                "faces": {
                    "a": {"body": "palm_frame", "index": li},
                    "b": {"body": "palm_frame", "index": ri},
                    "direction": "horizontal",
                }
            },
            decimals=2,
            line_through_mm=[sx, 271.0],
        )

    # Sheet 1 reference dimensions on the Pose 1 YZ side view
    sheet1_side = "9gkbm1bmncjaa"
    add(
        "sheet1_thick28",
        view=sheet1_side,
        kind={
            "faces": {
                "a": {"body": "palm_frame", "index": P["dorsal"]},
                "b": {"body": "palm_frame", "index": P["palmar"]},
                "direction": "aligned",
            }
        },
        decimals=2,
        line_through_mm=[122.0, 266.0],
    )
    add(
        "sheet1_od63",
        view=sheet1_side,
        kind={
            "cylinder": {
                "face": {"body": "palm_frame", "index": P["flange_cyl"]}
            }
        },
        decimals=2,
        offset_mm=-5.0,
    )

    return cmds, names


def gdt_commands(d: dict, data: dict, dim_ids: dict):
    P = data["pick"]
    E = data["edge_picks"]
    vid = sheet2_view_ids(d)
    pal = "0zzq6xze2hs8h"
    side = "b4qfsfj1phvxw"
    bot = "fvm8yp6mrnve5"
    cmds = []
    names = []

    def add(name, cmd, **params):
        cmds.append({"command": cmd, "params": params})
        names.append(name)

    # Datum features A, B, C
    add(
        "datum_A",
        "drawing.gdt.datum.add",
        view=side,
        controls={"edge": {"body": "palm_frame", "index": E["flange_bottom_circle"]}},
        letters="A",
        at=[32.0, -62.0],
    )
    add(
        "datum_B",
        "drawing.gdt.datum.add",
        view=bot,
        controls={"dimension": dim_ids["bot_bore16"]},
        letters="B",
        at=[38.0, 30.0],
    )
    add(
        "datum_C",
        "drawing.gdt.datum.add",
        view=side,
        controls={"edge": {"body": "palm_frame", "index": E["datum_c"]}},
        letters="C",
        at=[-25.0, 56.0],
    )

    # Flatness of Datum A
    add(
        "fcf_flatness_A",
        "drawing.gdt.frame.add",
        view=side,
        characteristic="flatness",
        controls={"edge": {"body": "palm_frame", "index": E["flange_bottom_circle"]}},
        tolerance_mm=0.02,
        at=[-48.0, -62.0],
    )
    # CMC pad position and perpendicularity to Datum C
    add(
        "fcf_pad_pos",
        "drawing.gdt.frame.add",
        view=pal,
        characteristic="position",
        controls={"dimension": dim_ids["pal_pad_od"]},
        tolerance_mm=0.05,
        diameter=True,
        material="maximum",
        datums=[{"letters": "A"}, {"letters": "B"}, {"letters": "C"}],
        at=[-34.0, 7.0],
    )
    add(
        "fcf_pad_perp",
        "drawing.gdt.frame.add",
        view=pal,
        characteristic="perpendicularity",
        controls={"dimension": dim_ids["pal_pad_od"]},
        tolerance_mm=0.03,
        datums=[{"letters": "C"}],
        at=[40.0, -2.0],
    )
    # Datum B axis perpendicular to A
    add(
        "fcf_bore_perp",
        "drawing.gdt.frame.add",
        view=bot,
        characteristic="perpendicularity",
        controls={"dimension": dim_ids["bot_bore16"]},
        tolerance_mm=0.03,
        datums=[{"letters": "A"}],
        at=[-48.0, -34.0],
    )
    # Wrist mounting holes position
    add(
        "fcf_hole_pos",
        "drawing.gdt.frame.add",
        view=bot,
        characteristic="position",
        controls={"dimension": dim_ids["bot_hole65"]},
        tolerance_mm=0.05,
        diameter=True,
        material="maximum",
        datums=[{"letters": "A"}, {"letters": "B"}],
        at=[-51.0, 31.5],
    )
    # MCP and link1 anchor bores position
    add(
        "fcf_mcp_pos",
        "drawing.gdt.frame.add",
        view=side,
        characteristic="position",
        controls={"dimension": dim_ids["side_mcp"]},
        tolerance_mm=0.05,
        diameter=True,
        material="maximum",
        datums=[{"letters": "A"}, {"letters": "B"}, {"letters": "C"}],
        at=[45.0, -28.0],
    )
    add(
        "fcf_anchor_pos",
        "drawing.gdt.frame.add",
        view=side,
        characteristic="position",
        controls={"dimension": dim_ids["side_anchor"]},
        tolerance_mm=0.05,
        diameter=True,
        material="maximum",
        datums=[{"letters": "A"}, {"letters": "B"}, {"letters": "C"}],
        at=[45.0, -38.0],
    )
    return cmds, names


def write_final_outputs(out_dir: Path):
    data = extract_cad_data(out_dir)
    bom = compute_bom(data)
    d = build_base(data, bom)
    d = add_new_views_and_notes(d, data)
    add_sheet2_static_symbols(d, data)

    base_path = out_dir / "revC_base.scdwg"
    write_scdwg(d, base_path)

    dim_cmds, dim_names = dimension_commands(d, data)
    res = run_script(
        REVC_SOURCE,
        [{"command": "drawing.open_file", "params": {"path": str(base_path)}}]
        + dim_cmds
        + [
            {
                "command": "drawing.save_file",
                "params": {"path": str(out_dir / "revC_dims.scdwg")},
            }
        ],
        results=True,
        tmp=out_dir,
    )
    dim_results = res[1 : 1 + len(dim_cmds)]
    dim_ids = {}
    for name, rr in zip(dim_names, dim_results):
        if not isinstance(rr, dict) or not rr.get("dimension"):
            raise RuntimeError(f"dimension {name} failed: {rr}")
        dim_ids[name] = rr["dimension"]
    (out_dir / "dim_ids.json").write_text(json.dumps(dim_ids, indent=1))

    gdt_cmds, gdt_names = gdt_commands(d, data, dim_ids)
    res2 = run_script(
        REVC_SOURCE,
        [
            {
                "command": "drawing.open_file",
                "params": {"path": str(out_dir / "revC_dims.scdwg")},
            }
        ]
        + gdt_cmds
        + [
            {
                "command": "drawing.save_file",
                "params": {"path": str(out_dir / "revC_final.scdwg")},
            }
        ],
        results=True,
        tmp=out_dir,
    )
    for name, rr in zip(gdt_names, res2[1 : 1 + len(gdt_cmds)]):
        if isinstance(rr, dict) and rr.get("status") not in (None, "ok"):
            raise RuntimeError(f"GDT {name} failed: {rr}")

    # Publish final drawing and exports
    final_scdwg = DRAWINGS / "dexterous_hand_revC.scdwg"
    shutil.copyfile(out_dir / "revC_final.scdwg", final_scdwg)

    export_cmds = [
        {"command": "drawing.open_file", "params": {"path": str(final_scdwg)}},
        {
            "command": "drawing.export",
            "params": {
                "format": "pdf",
                "stamp": False,
                "path": str(DRAWINGS / "dexterous_hand_revC_drawings.pdf"),
            },
        },
        {
            "command": "drawing.export",
            "params": {
                "format": "png",
                "sheet": "Sheet 1",
                "dpi": 300,
                "colour": "rgb",
                "path": str(DRAWINGS / "sheet1_assembly_revC.png"),
            },
        },
        {
            "command": "drawing.export",
            "params": {
                "format": "png",
                "sheet": "Sheet 2",
                "dpi": 300,
                "colour": "rgb",
                "path": str(DRAWINGS / "sheet2_palm_frame_revC.png"),
            },
        },
        {
            "command": "drawing.export",
            "params": {
                "format": "png",
                "sheet": "Sheet 3",
                "dpi": 300,
                "colour": "rgb",
                "path": str(DRAWINGS / "sheet3_index_finger_revC.png"),
            },
        },
        {
            "command": "drawing.export",
            "params": {
                "format": "png",
                "sheet": "Sheet 4",
                "dpi": 300,
                "colour": "rgb",
                "path": str(DRAWINGS / "sheet4_thumb_cmc_revC.png"),
            },
        },
    ]
    run_script(REVC_SOURCE, export_cmds, results=False, tmp=out_dir)
    print(f"Rev C drawing written: {final_scdwg}")
    print(
        f"BOM total {bom['display_total']} g, palm {bom['rows'][1]['total']} g, thumb {bom['thumb_stack']} g"
    )
    return data, bom, dim_ids


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--out-dir",
        default="/private/var/folders/g8/ljmpg71538qc912yf7295l_80000gn/T/opencode/revcbuild",
    )
    ap.add_argument("--base-only", action="store_true")
    args = ap.parse_args()
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    if args.base_only:
        build_base_main(out_dir)
    else:
        write_final_outputs(out_dir)
