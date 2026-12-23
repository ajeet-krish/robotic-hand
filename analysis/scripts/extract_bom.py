#!/usr/bin/env python3
"""Extract locked Rev D body volumes, masses, materials, and STEP geometry.

Reads the four locked Rev D STEP exports (read-only), the locked Rev D master
eval (build/revD_drawings/eval_pose1.json), and audit/revD_kinematics_verification.json.
Writes analysis/results/geometry_pose*.json and bom_materials.json.

Every STEP solid is classified to one of the 67 locked Rev D bodies. Pin
groups (8 pins per finger, 4 thumb pins, 4 actuator anchor pins) are split into
individual FEA components named <group>_<n> so each pin has its own axis and
cylindrical tie set. Structural body masses are matched to the locked BOM to
0.01 g using the audit/eval body volumes (the exported palm_frame BRep carries
a 167.99 mm3 / 0.47 g export-only volume delta versus the locked master, which
is recorded and corrected by the density model).
"""

import json
import sys
from pathlib import Path

sys.path.insert(0, "/opt/homebrew/lib")
import gmsh  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "analysis" / "results"
OUT.mkdir(parents=True, exist_ok=True)

POSES = {
    "pose1_open": ROOT / "exports" / "revD" / "hand_revD_pose1_open.step",
    "pose2_pinch": ROOT / "exports" / "revD" / "hand_revD_pose2_pinch.step",
    "pose3_fist": ROOT / "exports" / "revD" / "hand_revD_pose3_fist.step",
    "pose4_thumbs_up": ROOT / "exports" / "revD" / "hand_revD_pose4_thumbs_up.step",
}

MATERIALS = {
    "Al 7075-T6": {
        "E_Pa": 71.7e9,
        "nu": 0.33,
        "rho_kg_m3": 2810.0,
        "Sy_Pa": 503.0e6,
    },
    "17-4PH H900": {
        "E_Pa": 197.0e9,
        "nu": 0.272,
        "rho_kg_m3": 7800.0,
        "Sy_Pa": 1170.0e6,
    },
    "Silicone Elastomer": {
        "E_Pa": None,
        "nu": 0.45,
        "rho_kg_m3": 1150.0,
        "Sy_Pa": None,
    },
}

MATERIAL_MAP = {
    "Al 7075-T6 Ceramic White": "Al 7075-T6",
    "Anodized 7075 Dark Gray": "Al 7075-T6",
    "Anodized 7075 Signal Red": "Al 7075-T6",
    "17-4PH Steel Bright": "17-4PH H900",
    "17-4PH Steel": "17-4PH H900",
    "Silicone Elastomer Gray": "Silicone Elastomer",
}

FINGER_X = {"index": -29.25, "middle": -9.75, "ring": 9.75, "pinky": 29.25}
ACTUATOR_X = {1: -27.9, 2: -11.1, 3: 11.1, 4: 28.0}
PIN_GROUP_SHELLS = {
    "index_pins": 8,
    "middle_pins": 8,
    "ring_pins": 8,
    "pinky_pins": 8,
    "thumb_pins": 4,
    "actuator_pins": 4,
}


def load_eval_bodies():
    ev = json.load(open(ROOT / "build" / "revD_drawings" / "eval_pose1.json"))
    audit = json.load(open(ROOT / "audit" / "revD_kinematics_verification.json"))
    bodies = {}
    for b in ev["bodies"]:
        name = b["name"]
        mass_audit = audit["body_masses_g"].get(name)
        if mass_audit is None:
            raise RuntimeError(f"audit missing body {name}")
        if abs(float(b["mass_g"]) - float(mass_audit)) > 0.01:
            raise RuntimeError(
                f"mass mismatch {name}: eval {b['mass_g']} vs audit {mass_audit}"
            )
        mat_raw = b["material"]
        if mat_raw not in MATERIAL_MAP:
            raise RuntimeError(f"unmapped material {mat_raw} on {name}")
        bodies[name] = {
            "name": name,
            "volume_mm3_locked": float(b["volume_mm3"]),
            "mass_g_locked": float(b["mass_g"]),
            "material_raw": mat_raw,
            "material": MATERIAL_MAP[mat_raw],
            "shells": int(b["kernel"]["shells"]),
            "center_pose1": [float(x) for x in b["center_of_mass"]],
            "bbox_pose1": b["bbox"],
        }
    if len(bodies) != 67:
        raise RuntimeError(f"expected 67 bodies, got {len(bodies)}")
    return bodies, ev, audit


def import_step(path):
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add("revd")
    gmsh.model.occ.importShapes(str(path))
    gmsh.model.occ.synchronize()
    raw = []
    for dim, tag in gmsh.model.getEntities(3):
        vol = float(gmsh.model.occ.getMass(dim, tag))
        com = [float(x) for x in gmsh.model.occ.getCenterOfMass(dim, tag)]
        bb = gmsh.model.getBoundingBox(dim, tag)
        raw.append(
            {
                "tag": int(tag),
                "occ_name": gmsh.model.getEntityName(dim, tag) or "",
                "volume_mm3": vol,
                "center": com,
                "bbox_min": [float(bb[i]) for i in range(3)],
                "bbox_max": [float(bb[i + 3]) for i in range(3)],
            }
        )
    gmsh.finalize()
    return raw


def nearest_finger(x):
    return min(FINGER_X, key=lambda f: abs(x - FINGER_X[f]))


def nearest_actuator(x):
    return min(ACTUATOR_X, key=lambda k: abs(x - ACTUATOR_X[k]))


def classify_pose(pose, raw, bodies):
    """Assign each STEP volume to a locked body or an individual pin component."""
    single = {n: b for n, b in bodies.items() if b["shells"] == 1 and n != "palm_frame"}
    by_vol = {}
    for n, b in single.items():
        by_vol.setdefault(round(b["volume_mm3_locked"], 2), []).append(n)
    # Duplicated volumes are only the four identical actuator parts.
    dup_names = {
        "actuator_1_collar",
        "actuator_2_collar",
        "actuator_3_collar",
        "actuator_4_collar",
        "actuator_1_nut",
        "actuator_2_nut",
        "actuator_3_nut",
        "actuator_4_nut",
        "actuator_1_jam_nut",
        "actuator_2_jam_nut",
        "actuator_3_jam_nut",
        "actuator_4_jam_nut",
        "actuator_1_clevis",
        "actuator_2_clevis",
        "actuator_3_clevis",
        "actuator_4_clevis",
    }
    assigned = []
    remaining = []
    assigned_bodies = set()
    palm = None
    for v in raw:
        if v["volume_mm3"] > 50000.0:
            if palm is not None:
                raise RuntimeError(f"{pose}: multiple palm candidates")
            palm = v
            assigned.append((v, "palm_frame", "palm_frame", None))
            assigned_bodies.add("palm_frame")
            continue
        # Unique single-volume body: nearest volume match not yet assigned.
        cand = []
        for rv, names in by_vol.items():
            if abs(v["volume_mm3"] - rv) < 0.25:
                for n in names:
                    if n not in dup_names and n not in assigned_bodies:
                        cand.append((abs(v["volume_mm3"] - rv), n))
        if cand:
            cand.sort()
            if cand[0][0] < 0.2:
                matched = cand[0][1]
                assigned.append((v, matched, matched, None))
                assigned_bodies.add(matched)
                continue
        # Identical actuator parts resolved by x position.
        dup_match = None
        for rv, names in by_vol.items():
            if abs(v["volume_mm3"] - rv) < 0.05 and all(n in dup_names for n in names):
                suffix = names[0].split("_", 2)[2]
                k = nearest_actuator(v["center"][0])
                dup_match = f"actuator_{k}_{suffix}"
                break
        if dup_match is not None and dup_match not in assigned_bodies:
            assigned.append((v, dup_match, dup_match, None))
            assigned_bodies.add(dup_match)
            continue
        remaining.append(v)
    if palm is None:
        raise RuntimeError(f"{pose}: palm_frame not found")
    missing_single = [
        n for n in single if n not in assigned_bodies and n != "thumb_link1"
    ]
    if missing_single:
        raise RuntimeError(f"{pose}: unmatched single-volume bodies {missing_single}")

    # Remaining volumes: thumb_link1 varies per pose (locked master pose volume)
    # and is the only non-pin volume above 400 mm3; all others are individual pins.
    thumb_link = None
    pin_vols = []
    for v in remaining:
        if 400.0 < v["volume_mm3"] < 600.0 and thumb_link is None:
            thumb_link = v
        else:
            pin_vols.append(v)
    if thumb_link is not None:
        assigned.append((thumb_link, "thumb_link1", "thumb_link1", None))
    elif not any(a[1] == "thumb_link1" for a in assigned):
        raise RuntimeError(f"{pose}: thumb_link1 not found")

    # Pin groups by bbox distance to the already matched body groups.
    group_boxes = {f: [] for f in ("index", "middle", "ring", "pinky", "thumb")}
    for v, body, comp, pin_idx in assigned:
        if pin_idx is not None or body in ("palm_frame",):
            continue
        if body.startswith("thumb_"):
            group_boxes["thumb"].append(v)
        else:
            for f in FINGER_X:
                if body.startswith(f + "_"):
                    group_boxes[f].append(v)
                    break

    def bbox_dist(c, v):
        d2 = 0.0
        for i in range(3):
            lo = v["bbox_min"][i]
            hi = v["bbox_max"][i]
            if c[i] < lo:
                d2 += (lo - c[i]) ** 2
            elif c[i] > hi:
                d2 += (c[i] - hi) ** 2
        return d2**0.5

    groups = {"actuator_pins": [], "thumb_pins": []}
    for f in FINGER_X:
        groups[f"{f}_pins"] = []
    for v in pin_vols:
        if abs(v["volume_mm3"] - 67.152) < 0.1 and v["center"][2] < 35.0:
            groups["actuator_pins"].append(v)
            continue
        c = v["center"]
        ds = {g: min(bbox_dist(c, bv) for bv in group_boxes[g]) for g in group_boxes}
        best = min(ds, key=ds.get)
        groups[f"{best}_pins"].append(v)
    for g, exp in PIN_GROUP_SHELLS.items():
        items = groups[g]
        if len(items) != exp:
            raise RuntimeError(
                f"{pose}: {g} expected {exp} pin volumes, got {len(items)}"
            )
        if g == "actuator_pins":
            items.sort(key=lambda v: v["center"][0])
        else:
            items.sort(
                key=lambda v: (
                    round(v["center"][2], 2),
                    round(v["center"][1], 2),
                    v["center"][0],
                )
            )
        for i, v in enumerate(items):
            comp = f"{g}_{i + 1}"
            assigned.append((v, g, comp, i + 1))

    if len(assigned) != len(raw):
        raise RuntimeError(f"{pose}: {len(assigned)} assigned vs {len(raw)} volumes")
    # Build per-body records. The locked master palm_frame volume is used for
    # mass parity; every other body uses its pose STEP volume (which equals the
    # locked master pose volume, including the pose-dependent thumb_link1).
    out = []
    for v, body, comp, pin_idx in assigned:
        b = bodies[body]
        if body == "palm_frame":
            v_locked = b["volume_mm3_locked"]
        else:
            v_locked = v["volume_mm3"]
        rho = MATERIALS[b["material"]]["rho_kg_m3"]
        out.append(
            {
                "component": comp,
                "body": body,
                "pin_index": pin_idx,
                "material": b["material"],
                "material_raw": b["material_raw"],
                "volume_mm3": v["volume_mm3"],
                "volume_mm3_locked": v_locked,
                "mass_g_locked": round(v_locked * rho / 1e6, 6),
                "center": v["center"],
                "bbox_min": v["bbox_min"],
                "bbox_max": v["bbox_max"],
                "tag": v["tag"],
                "occ_name": v["occ_name"],
            }
        )
    out.sort(key=lambda c: c["component"])
    # Validate body group sums against locked masses.
    group_vol = {}
    for c in out:
        if c["pin_index"] is not None:
            group_vol[c["body"]] = group_vol.get(c["body"], 0.0) + c["volume_mm3"]
    for g, v in group_vol.items():
        locked = bodies[g]["volume_mm3_locked"]
        if abs(v - locked) > 0.5:
            raise RuntimeError(
                f"{pose}: {g} pin volume sum {v:.3f} vs locked {locked:.3f}"
            )
    return out


def main():
    bodies, ev, audit = load_eval_bodies()
    all_pose = {}
    for pose, path in POSES.items():
        raw = import_step(path)
        comps = classify_pose(pose, raw, bodies)
        all_pose[pose] = comps
        with open(OUT / f"geometry_{pose}.json", "w") as f:
            json.dump(
                {"pose": pose, "step": str(path.relative_to(ROOT)), "solids": comps},
                f,
                indent=2,
            )
        print(
            pose,
            "STEP volumes",
            len(raw),
            "FEA components",
            len(comps),
            "STEP total volume mm3",
            round(sum(c["volume_mm3"] for c in comps), 2),
            "locked total volume mm3",
            round(sum(c["volume_mm3_locked"] for c in comps), 2),
        )

    # BOM summary from locked eval/audit, grouped by material class.
    mat_totals = {}
    for n, b in bodies.items():
        m = b["material"]
        t = mat_totals.setdefault(
            m,
            {
                "material": m,
                "density_kg_m3": MATERIALS[m]["rho_kg_m3"],
                "body_count": 0,
                "volume_mm3": 0.0,
                "mass_g": 0.0,
            },
        )
        t["body_count"] += 1
        t["volume_mm3"] += b["volume_mm3_locked"]
        t["mass_g"] += b["mass_g_locked"]
    for t in mat_totals.values():
        t["volume_mm3"] = round(t["volume_mm3"], 4)
        t["mass_g"] = round(t["mass_g"], 4)
    total_mass_g = round(sum(t["mass_g"] for t in mat_totals.values()), 4)
    structural_mass_g = round(
        sum(t["mass_g"] for k, t in mat_totals.items() if k != "Silicone Elastomer"), 4
    )
    pad_mass_g = round(mat_totals.get("Silicone Elastomer", {}).get("mass_g", 0.0), 4)

    # Pose mass reconciliation from audit pose_masses (locked master).
    pose_masses = audit["pose_masses"]
    palm_locked = bodies["palm_frame"]["volume_mm3_locked"]
    palm_step = next(
        c["volume_mm3"]
        for c in all_pose["pose1_open"]
        if c["component"] == "palm_frame"
    )
    bom_out = {
        "source": {
            "master": "dexterous_hand_revD.sc",
            "master_sha256": audit["master"]["sha256"],
            "step_exports": {k: str(v.relative_to(ROOT)) for k, v in POSES.items()},
            "locked_eval": "build/revD_drawings/eval_pose1.json",
            "audit": "audit/revD_kinematics_verification.json",
            "units": "mm, g, kg/m3, Pa",
        },
        "materials": MATERIALS,
        "bom_material_assignment": MATERIAL_MAP,
        "material_totals": mat_totals,
        "total_mass_g": total_mass_g,
        "structural_mass_g": structural_mass_g,
        "pad_mass_g": pad_mass_g,
        "audit_total_mass_g": float(audit["total_mass_g"]),
        "audit_pose_masses": pose_masses,
        "mass_parity": {
            "bom_vs_audit_g": round(total_mass_g - float(audit["total_mass_g"]), 4),
            "pass": abs(total_mass_g - float(audit["total_mass_g"])) <= 0.01,
        },
        "palm_frame_volume": {
            "locked_master_mm3": round(palm_locked, 4),
            "step_export_mm3": round(palm_step, 4),
            "delta_mm3": round(palm_step - palm_locked, 4),
            "delta_mass_g": round((palm_step - palm_locked) * 2.81 / 1000.0, 4),
            "note": (
                "The locked master palm_frame volume (audit) is used for FEA mass "
                "parity; the exported STEP BRep carries an export-only 167.99 mm3 "
                "delta that the density model corrects."
            ),
        },
        "body_count": len(bodies),
        "bodies": {n: {k: v for k, v in b.items()} for n, b in sorted(bodies.items())},
        "component_count": {p: len(c) for p, c in all_pose.items()},
        "pin_groups": {g: n for g, n in PIN_GROUP_SHELLS.items()},
    }
    with open(OUT / "bom_materials.json", "w") as f:
        json.dump(bom_out, f, indent=2)
    print(
        "Wrote bom_materials.json; total mass g:",
        total_mass_g,
        "audit:",
        audit["total_mass_g"],
        "materials:",
        {k: round(v["mass_g"], 2) for k, v in mat_totals.items()},
    )


if __name__ == "__main__":
    main()
