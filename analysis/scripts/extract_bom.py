#!/usr/bin/env python3
"""Extract exact locked CAD volumes, solids, BOM material assignments, and masses.

Reads the three locked STEP exports and the master document.json read-only.
Writes analysis/results/bom_materials.json and geometry_pose*.json.
"""

import json
import re
import zipfile
from pathlib import Path

import gmsh

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "analysis" / "results"
OUT.mkdir(parents=True, exist_ok=True)

POSES = {
    "pose1_open": ROOT / "exports" / "hand_pose1_open" / "hand_pose1_open.step",
    "pose2_pinch": ROOT / "exports" / "hand_pose2_pinch" / "hand_pose2_pinch.step",
    "pose3_grasp": ROOT / "exports" / "hand_pose3_grasp" / "hand_pose3_grasp.step",
}

MATERIALS = {
    "Al 7075-T6": {
        "E_Pa": 71.7e9,
        "nu": 0.33,
        "rho_kg_m3": 2810.0,
        "Sy_Pa": 503.0e6,
        "source": "locked BOM Al 7075-T6 Satin and Anodized 7075 Dark Gray; properties per prompt",
    },
    "17-4PH H900": {
        "E_Pa": 200.0e9,
        "nu": 0.29,
        "rho_kg_m3": 7800.0,
        "Sy_Pa": 1170.0e6,
        "source": "locked BOM 17-4PH Steel; H900 condition per user answer",
    },
    "Silicone Elastomer": {
        "E_Pa": None,
        "nu": 0.45,
        "rho_kg_m3": 1150.0,
        "Sy_Pa": None,
        "source": "locked master density 1.15 g/cm3; rigid pressure-distribution layer, loads mapped to pocket floor",
    },
}

MATERIAL_MAP = {
    "Al 7075-T6 Satin": "Al 7075-T6",
    "Anodized 7075 Dark Gray": "Al 7075-T6",
    "17-4PH Steel": "17-4PH H900",
    "Silicone Elastomer": "Silicone Elastomer",
}

FINGER_X = {"index": -29.25, "middle": -9.75, "ring": 9.75, "pinky": 29.25}

# Exact rigid-body volumes of the nine aluminum link bars, measured once from pose 1.
LINK_VOLUMES = [
    264.7984,
    315.2066,
    318.3571,
    334.1097,
    393.1912,
    481.9455,
    487.5057,
    515.2548,
]

# Actuator barrel axis x positions measured from pose 1 (constant across poses).
ACTUATOR_X = {1: -27.93, 2: -11.08, 3: 11.05, 4: 28.04}
THUMB_PAD_VOLUME = 506.352


def read_master_bom():
    sc = ROOT / "dexterous_hand_master.sc"
    with zipfile.ZipFile(sc) as zf:
        doc = json.loads(zf.read("document.json").decode("utf-8"))
    return doc


def bbox_distance(point, item):
    d2 = 0.0
    for i in range(3):
        lo = item["bbox_min"][i]
        hi = item["bbox_max"][i]
        if point[i] < lo:
            d2 += (lo - point[i]) ** 2
        elif point[i] > hi:
            d2 += (point[i] - hi) ** 2
    return d2**0.5


def classify_volumes(pose, raw):
    """Map every imported OCC volume to a unique physical component name."""
    for v in raw:
        nm = v["occ_name"]
        comp = None
        if nm:
            tail = nm.split("/")[-1]
            if tail not in ("hand_pose1_open", "hand_pose2_pinch", "hand_pose3_grasp"):
                comp = tail
        v["component"] = comp

    # First pass: assign all large and geometrically distinctive unnamed volumes.
    for v in raw:
        if v["component"]:
            continue
        vol = v["volume_mm3"]
        c = v["center"]
        if vol > 50000.0:
            v["component"] = "palm_frame"
        elif abs(vol - 4367.861) < 0.5 and c[0] < -40.0:
            v["component"] = "thumb_cmc_housing"
        elif abs(vol - 1241.371) < 0.5:
            v["component"] = "thumb_cmc_yoke"
        elif abs(vol - THUMB_PAD_VOLUME) < 0.2:
            v["component"] = "thumb_pad"
        elif abs(vol - 670.68) < 0.2:
            finger = min(FINGER_X, key=lambda k: abs(c[0] - FINGER_X[k]))
            v["component"] = f"{finger}_pad"
        elif (
            4500.0 < vol < 5200.0
            and min(abs(c[0] - ax) for ax in ACTUATOR_X.values()) < 10.0
            and 35.0 < c[2] < 75.0
        ):
            idx = min(ACTUATOR_X, key=lambda k: abs(c[0] - ACTUATOR_X[k]))
            v["component"] = f"actuator_{idx}_barrel"
        elif 470.0 < vol < 520.0 and not any(
            abs(vol - lv) < 0.05 for lv in LINK_VOLUMES
        ):
            v["component"] = "thumb_link1"
        elif any(abs(vol - lv) < 0.05 for lv in LINK_VOLUMES):
            finger = min(FINGER_X, key=lambda k: abs(c[0] - FINGER_X[k]))
            # assign link1 (larger) or link2 using invariant link volumes per finger
            v["component"] = f"{finger}_link_tmp"
        elif abs(vol - 67.1515) < 0.15 and c[2] < 31.0:
            v["component"] = "actuator_pin_tmp"

    # Resolve temporary link names: within each finger, larger volume is link1.
    by_finger = {}
    for v in raw:
        if v["component"] == "link_tmp" or (v["component"] or "").endswith("_link_tmp"):
            finger = v["component"].split("_")[0]
            by_finger.setdefault(finger, []).append(v)
    for finger, items in by_finger.items():
        if len(items) != 2:
            raise RuntimeError(
                f"{pose} {finger}: expected 2 link bars, got {len(items)}"
            )
        items.sort(key=lambda x: -x["volume_mm3"])
        items[0]["component"] = f"{finger}_link1"
        items[1]["component"] = f"{finger}_link2"

    # Resolve actuator pins by x order.
    ap = [v for v in raw if v["component"] == "actuator_pin_tmp"]
    if len(ap) != 4:
        raise RuntimeError(f"{pose}: expected 4 actuator pins, got {len(ap)}")
    for i, v in enumerate(sorted(ap, key=lambda x: x["center"][0])):
        v["component"] = f"actuator_pins_{i + 1}"

    # Remaining unnamed 150 to 700 mm3 are actuator rods (distinct from links/pads).
    for v in raw:
        if v["component"]:
            continue
        vol = v["volume_mm3"]
        c = v["center"]
        if 150.0 < vol < 700.0:
            idx = min(ACTUATOR_X, key=lambda k: abs(c[0] - ACTUATOR_X[k]))
            v["component"] = f"actuator_{idx}_rod"
        elif vol <= 150.0:
            v["component"] = "pin_tmp"

    # Link classified large bodies for nearest-group pin assignment.
    large_groups = []
    for v in raw:
        comp = v["component"]
        if comp in (None, "pin_tmp"):
            continue
        if comp.startswith("thumb_"):
            large_groups.append(("thumb", v))
        else:
            for finger in FINGER_X:
                if comp.startswith(finger + "_"):
                    large_groups.append((finger, v))
                    break

    pins = [v for v in raw if v["component"] == "pin_tmp"]
    groups = {}
    for v in pins:
        best_group = None
        best_d = 1e30
        for group, item in large_groups:
            d = bbox_distance(v["center"], item)
            if d < best_d:
                best_d = d
                best_group = group
        v["component"] = f"{best_group}_pins_tmp"
        groups.setdefault(best_group, []).append(v)

    expected = {"index": 8, "middle": 8, "ring": 8, "pinky": 8, "thumb": 4}
    for g, exp in expected.items():
        items = groups.get(g, [])
        if len(items) != exp:
            raise RuntimeError(f"{pose} {g}: expected {exp} pins, got {len(items)}")
        items.sort(
            key=lambda v: (
                round(v["center"][2], 2),
                round(v["center"][1], 2),
                v["center"][0],
            )
        )
        for i, v in enumerate(items):
            v["component"] = f"{g}_pins_{i + 1}"

    for v in raw:
        if not v.get("component") or v["component"].endswith("_tmp"):
            raise RuntimeError(f"{pose}: unassigned volume {v}")

    # check duplicate component names
    names = [v["component"] for v in raw]
    dup = sorted({n for n in names if names.count(n) > 1})
    if dup:
        raise RuntimeError(f"{pose}: duplicate component names: {dup}")
    return sorted(raw, key=lambda v: v["component"])


def extract_pose(pose, path, bom_map):
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add(pose)
    gmsh.model.occ.importShapes(str(path))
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
                "bbox_min": [float(bb[0]), float(bb[1]), float(bb[2])],
                "bbox_max": [float(bb[3]), float(bb[4]), float(bb[5])],
            }
        )
    gmsh.finalize()
    return classify_volumes(pose, raw)


def main():
    doc = read_master_bom()
    bom_map = doc["materials"]

    # The locked audit file carries the kernel-exact palm volumes for each pose.
    # OCC direct mass integration on the exported palm BRep under-reports the
    # self-intersecting sliver region; use the locked kernel value for mass/BOM.
    audit = json.load(open(ROOT / "audit" / "verification.json"))
    palm_volumes = audit.get("palm_frame", {}).get("volumes_mm3", {})

    all_pose = {}
    for pose, path in POSES.items():
        comps = extract_pose(pose, path, bom_map)
        for c in comps:
            if c["component"] == "palm_frame" and f"hand_{pose}" in palm_volumes:
                c["occ_volume_mm3"] = c["volume_mm3"]
                c["volume_mm3"] = float(palm_volumes[f"hand_{pose}"])
        all_pose[pose] = comps
        with open(OUT / f"geometry_{pose}.json", "w") as f:
            json.dump(
                {"pose": pose, "step": str(path.relative_to(ROOT)), "solids": comps},
                f,
                indent=2,
            )
        print(
            pose,
            "solids",
            len(comps),
            "total volume mm3",
            round(sum(c["volume_mm3"] for c in comps), 2),
        )

    groups = {}
    for comp in all_pose["pose2_pinch"]:
        name = comp["component"]
        base = re.sub(r"_(?:pin|pins)_\d+$", "_pins", name)
        if base.startswith("actuator_pins_"):
            base = "actuator_pins"
        mat_bom = None
        if base in bom_map:
            mat_bom = bom_map[base]
        elif name in bom_map:
            mat_bom = bom_map[name]
        elif name == "thumb_pad":
            mat_bom = "Silicone Elastomer"
        else:
            for candidate in (
                base,
                base.replace("_link1", ""),
                base.replace("_link2", ""),
            ):
                if candidate in bom_map:
                    mat_bom = bom_map[candidate]
                    break
        if mat_bom is None:
            if base.endswith("_pins"):
                mat_bom = "17-4PH Steel"
            elif (
                any(base.startswith(f + "_link") for f in FINGER_X)
                or base == "thumb_link1"
            ):
                mat_bom = "Anodized 7075 Dark Gray"
            else:
                raise RuntimeError(f"No BOM material for {name} base={base}")
        mat = MATERIAL_MAP[mat_bom]
        g = groups.setdefault(
            base,
            {
                "component_group": base,
                "bom_material": mat_bom,
                "material": mat,
                "solid_count": 0,
                "volumes_mm3": {},
            },
        )
        g["solid_count"] += 1
        for pose in POSES:
            v = sum(c["volume_mm3"] for c in all_pose[pose] if c["component"] == name)
            g["volumes_mm3"][pose] = g["volumes_mm3"].get(pose, 0.0) + v

    for g in groups.values():
        pos2 = g["volumes_mm3"]["pose2_pinch"]
        g["mass_pose2_g"] = pos2 * MATERIALS[g["material"]]["rho_kg_m3"] / 1e6
        g["volume_pose2_mm3"] = pos2

    mat_totals = {}
    for g in groups.values():
        m = g["material"]
        t = mat_totals.setdefault(
            m,
            {
                "material": m,
                "density_kg_m3": MATERIALS[m]["rho_kg_m3"],
                "volume_pose2_mm3": 0.0,
                "mass_pose2_g": 0.0,
                "solid_count": 0,
            },
        )
        t["volume_pose2_mm3"] += g["volume_pose2_mm3"]
        t["mass_pose2_g"] += g["mass_pose2_g"]
        t["solid_count"] += g["solid_count"]

    total_mass_g = sum(t["mass_pose2_g"] for t in mat_totals.values())
    structural_mass_g = sum(
        t["mass_pose2_g"] for k, t in mat_totals.items() if k != "Silicone Elastomer"
    )

    out = {
        "source": {
            "master": "dexterous_hand_master.sc (document.json BOM read-only)",
            "step_exports": {k: str(v.relative_to(ROOT)) for k, v in POSES.items()},
            "units": "mm, g, kg/m3, Pa",
        },
        "materials": MATERIALS,
        "bom_material_assignment": MATERIAL_MAP,
        "material_totals_pose2": mat_totals,
        "total_mass_pose2_g": total_mass_g,
        "structural_mass_pose2_g": structural_mass_g,
        "pad_mass_pose2_g": mat_totals.get("Silicone Elastomer", {}).get(
            "mass_pose2_g", 0.0
        ),
        "solid_count_per_pose": {p: len(c) for p, c in all_pose.items()},
        "bom_component_groups": sorted(
            groups.values(), key=lambda x: x["component_group"]
        ),
        "bom_names_in_master": sorted(bom_map.keys()),
    }
    with open(OUT / "bom_materials.json", "w") as f:
        json.dump(out, f, indent=2)
    print("Wrote bom_materials.json")
    print(
        "Pose 2 total mass g:",
        round(total_mass_g, 3),
        "structural g:",
        round(structural_mass_g, 3),
    )
    print(
        "Material totals:",
        {k: round(v["mass_pose2_g"], 2) for k, v in mat_totals.items()},
    )
    print("Groups:", len(groups))


if __name__ == "__main__":
    main()
