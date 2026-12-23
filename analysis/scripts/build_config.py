#!/usr/bin/env python3
"""Build analysis/results/study_config.json for the Rev D CrucibleFEA driver."""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RES = ROOT / "analysis" / "results"

POSES = ("pose1_open", "pose2_pinch", "pose3_fist", "pose4_thumbs_up")

bom = json.load(open(RES / "bom_materials.json"))
pad_info = json.load(open(RES / "pad_info.json"))

materials = {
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
        "E_Pa": 0.0,
        "nu": 0.45,
        "rho_kg_m3": 1150.0,
        "Sy_Pa": 0.0,
    },
}

component_material = {}
cad_volumes = {}
for pose in POSES:
    geom = json.load(open(RES / f"geometry_{pose}.json"))
    cad_volumes[pose] = {}
    for s in geom["solids"]:
        name = s["component"]
        component_material[name] = s["material"]
        cad_volumes[pose][name] = s["volume_mm3_locked"]

config = {
    "units": "SI in driver (mesh meters, Pa, kg); geometry metadata mm",
    "revision": "Rev D",
    "materials": materials,
    "component_material": component_material,
    "cad_volumes_mm3": cad_volumes,
    "pads": {p: pad_info[p] for p in POSES},
    "wrist_interface": {
        "bottom_face_z_mm": 0.0,
        "bottom_face_tol_mm": 0.05,
        "flange_thickness_mm": 10.0,
        "bolt_circle_radius_mm": 25.0,
        "bolt_hole_centers_mm": [
            [17.6776695297, 17.6776695297],
            [-17.6776695297, 17.6776695297],
            [-17.6776695297, -17.6776695297],
            [17.6776695297, -17.6776695297],
        ],
        "bolt_hole_radius_mm": 3.25,
        "bolt_wall_radial_tol_mm": 0.15,
    },
    "tie_parameters": {
        "pin_bore_tolerance_mm": 0.30,
        "pin_bore_stiffness_N_per_m": 1.0e9,
        "locked_coupling_radius_mm": 0.35,
        "locked_coupling_stiffness_N_per_m": 1.0e9,
    },
    "actuator_submodel": {
        "pose": "pose3_fist",
        "components": [
            "actuator_1_housing",
            "actuator_1_collar",
            "actuator_1_screw",
            "actuator_1_nut",
            "actuator_1_slider_rod",
            "actuator_1_jam_nut",
            "actuator_1_clevis",
        ],
        "screw_pitch_mm": 1.0,
        "screw_efficiency": 0.35,
        "anchor_bore_diameter_mm": 3.10,
        "pushrod_od_mm": 4.7,
        "pushrod_id_mm": 3.4,
    },
}
with open(RES / "study_config.json", "w") as f:
    json.dump(config, f, indent=2)
print("wrote study_config.json", len(component_material), "components")
