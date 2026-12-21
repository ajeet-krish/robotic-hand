# Prompt for `crucible-fea` & `anvil-mesh` Agent Session: Enable Native Multi-Body Pinned Assembly FEA

Use this prompt in a separate agent session inside `/Users/ajeet/Projects/Tools/crucible-fea` and `/Users/ajeet/Projects/Tools/anvil-mesh` to eliminate the custom C++ driver (`analysis/src/main_hand_study.cpp`) and custom Gmsh script (`analysis/scripts/mesh_assembly.py`) currently required for the 74-body Rev C humanoid hand FEA study (`humanoid-hand`).

---

## Copy-Paste Prompt

> Goal: Upgrade `anvil` (`anvil-mesh`) and `crucible` (`crucible-fea`) under `sim-contract-v2` / `crucible-job-v1` so a multi-body, multi-material, pin-jointed STEP assembly (79 STEP solids: 74 structural solids in Al 7075-T6 + 17-4PH H900 steel, 5 excluded silicone pads retained as modal point masses, 40 dowel pins tied to cylindrical bores, 6 locked actuator/housing interfaces) can run end-to-end with pure `anvil` + `crucible` CLI and **zero** custom C++ drivers.
>
> ### 1. Required Upgrades in `anvil-mesh` (`/Users/ajeet/Projects/Tools/anvil-mesh`)
> 1. **Straight-sided Tet10 option (`second_order_linear: true`) in `mesh-spec-v1`:**
>    - Currently, `anvil` emits curved quadratic Tet10s (`Mesh.SecondOrderLinear = 0`), which produced `10` negative-Jacobian elements on `exports/revC/palm_frame_revC.step` fillets and caused `crucible run` to fail `mesh_validity` (exit code 8) even though `anvil` reported `verdict: verified`.
>    - Add `second_order_linear: bool` (default `true` for `target: "crucible-fea"` when `element_order == 2`) and run the exact positive-Jacobian Tet10 check inside `anvil mesh generate` before returning `verdict: verified`.
> 2. **Always export `dim: 3` volume elements when `dimension == 3`:**
>    - Currently, if `groups` only declares `dim: 2` boundary groups (e.g., `wrist_fixed`, `index_deck`), Gmsh omits all 3D volume elements from `mesh.msh` (`crucible inspect` sees `elements: 0`). Auto-export all ungrouped 3D volumes (or auto-create a default volume physical group) whenever `dimension == 3`.
> 3. **Named STEP solid preservation & per-solid sizing/exclusion:**
>    - Expose STEP solid names (`solids[]` with `name`, `volume_mm3`, `bbox`) in `anvil geometry inspect`.
>    - Support `exclude_solids` (e.g., `["*_pad"]`) and `solid_sizes` / `per_group_sizes` (e.g., `1.0 mm` for `*_pins_*`, `1.25 mm` for `*_link*`, `2.8 mm` for phalanges, `5.0 mm` for `palm_frame`) in `mesh-spec-v1`, while preserving all 74 named 3D volume physical groups in `mesh.msh`.
>
> ### 2. Required Upgrades in `crucible-fea` (`/Users/ajeet/Projects/Tools/crucible-fea`)
> 1. **Per-volume material assignments (`materials` map or array in `job-v1`):**
>    - Currently `job.material` must be a single JSON object. Support `material_assignments: [{"set": "<volume_set_or_glob>", "E": ..., "nu": ..., "rho": ..., "sigma_y": ...}]` (with fallback to `job.material`).
> 2. **3D Multi-Body Ties / MPCs (`ties` in `job-v1`):**
>    - Support `ties` in `job.boundary_conditions` or `job.ties`:
>      - `type: "pin_bore_tie"` (T10-extrapolation multi-node penalty tie with cylindrical bore radial-normal filter, `stiffness_N_per_m: 1e9`, `tolerance_m`, and isolated clearance-patch pruning).
>      - `type: "projected_tie"` (general surface/volume projected penalty tie for locked actuator rod-barrel and CMC housing-palm / yoke-housing engagements).
>    - Include all tie stiffness and internal-force/moment contributions in `fea::assemble`, `compute_equilibrium` (reaction recovery), and `dynamics::modal_analysis`.
> 3. **Lumped Point Masses & Exact CAD Mass Scaling for Modal:**
>    - Support `point_masses: [{"mass_kg": ..., "attach_set": "...", "distribution": "uniform_surface"}]` (to retain the 5 excluded silicone pad masses in modal analysis) and optional `volume_mass_overrides` so modal mass matches exact CAD kernel volumes.
> 4. **Solver Selection & Memory Budget Fix (`cholesky` vs `eigen`):**
>    - `crucible plan` currently estimates `69,916 MB` (`over_budget`) for `solver: "cholesky"` (`backend: "builtin"`) on a 67,689-DOF T10 mesh, whereas `solver: "eigen"` (`Eigen::SimplicialLDLT`) fits in `3,749 MB` estimated / `814 MB` actual RSS and solves in `1.66 s`. Route `cholesky` / `auto` to sparse `Eigen::SimplicialLDLT` (or fix the `cholesky` workspace estimator) so 3D T10 jobs don't falsely fail budget checks.
> 5. **Per-Component Post-Processing & Joint Reactions:**
>    - Output per-volume-set `peak_elem_vm_pa`, `peak_nodal_vm_pa`, `min_yield_fos` (using each volume's own `sigma_y`), and `tie_reactions` (force/moment vectors per tied pair) in `result.json`.
> 6. **Verification:**
>    - Add unit tests in `tests/fea_test.cpp` for multi-material 3D T10, 3D `pin_bore_tie` rigid-body objectivity and reaction recovery, and `point_masses` modal frequency shift.
>    - Validate by running `palm_frame_revC.step` and `hand_revC_pose1_open.step` through pure `anvil` + `crucible` CLI with exit code `0` (`verdict: "verified"`).
