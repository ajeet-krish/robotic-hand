#!/usr/bin/env python3
"""Build study_config.json consumed by the C++ CrucibleFEA study driver."""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RES = ROOT / "analysis" / "results"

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
        "E_Pa": 200.0e9,
        "nu": 0.29,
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
for pose in ("pose1_open", "pose2_pinch", "pose3_grasp"):
    geom = json.load(open(RES / f"geometry_{pose}.json"))
    for s in geom["solids"]:
        name = s["component"]
        if name.endswith("_pad"):
            component_material[name] = "Silicone Elastomer"
        elif (
            "_pins_" in name
            or name.startswith("actuator_pins")
            or name.endswith("_rod")
        ):
            component_material[name] = "17-4PH H900"
        else:
            component_material[name] = "Al 7075-T6"

# exact locked CAD (kernel) volumes per pose per component
cad_volumes = {}
for pose in ("pose1_open", "pose2_pinch", "pose3_grasp"):
    geom = json.load(open(RES / f"geometry_{pose}.json"))
    cad_volumes[pose] = {s["component"]: s["volume_mm3"] for s in geom["solids"]}

config = {
    "units": "SI in driver (mesh meters, Pa, kg); geometry metadata mm",
    "materials": materials,
    "component_material": component_material,
    "cad_volumes_mm3": cad_volumes,
    "pads": pad_info,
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
}
with open(RES / "study_config.json", "w") as f:
    json.dump(config, f, indent=2)
print("wrote study_config.json", len(component_material), "components")
