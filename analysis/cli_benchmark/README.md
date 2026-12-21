# Standalone `anvil` + `crucible` CLI Benchmark (`palm_frame_revC.step`)

This directory records the standalone `sim-contract-v2` CLI benchmark run on the Rev C static chassis (`exports/revC/palm_frame_revC.step`), alongside the concrete gaps that prevent pure `anvil` + `crucible` CLI from executing the full 74-body multi-material pinned assembly.

## 1. Benchmark Execution (`sim-contract-v2`)

1. **Geometry Inspection:**
   - `anvil geometry inspect exports/revC/palm_frame_revC.step` -> `palm_inspect.json` (`252` surface entities, `units=mm` inferred).
   - Identified `wrist_fixed` (`entity_ids: [84, 83, 85, 87, 88]` = `Z=0` wrist flange bottom + 4x Ø6.5 mm bolt walls) and `index_deck` (`entity_id: 111`).
2. **Mesh Spec & Approval (`palm_mesh_spec.json`):**
   - `anvil check` -> `valid: true`, `confirmations_needed: []`.
   - `anvil plan` -> `plan_hash: effc8b78a317db3587d6ba43b8d0b93d04ae82d4bf5274a16a4908bdec7b1000`.
   - `anvil mesh generate --approve ...` -> `anvil_out/mesh.msh` (`22,563` nodes, `11,536` Tet10 elements, `578` Tri6 boundary elements, `anvil` verdict: `verified`).
   - **Important `anvil` quirk:** If `groups` only declares `dim: 2` boundary groups, `anvil` omits all 3D volume elements from `mesh.msh` (`crucible inspect` reports `elements: 0`). A `dim: 3` volume group (`palm_solid`) must be declared explicitly.
3. **Solver Plan & Run (`palm_static_job.json`):**
   - Al 7075-T6 (`E = 71.7 GPa`, `nu = 0.33`, `rho = 2810 kg/m^3`, `sigma_y = 503 MPa`), `wrist_fixed` constrained (`[0, 1, 2]`), `150 N` `+Z` on `index_deck`.
   - With `solver: "cholesky"` (`backend: builtin`), `crucible plan` estimated `69,916 MB` workspace (`over_budget` against `4096 MB`).
   - With `solver: "cg"` (`IC(0)`), `crucible plan` fit (`716 MB`), but `crucible run` hit `10,000` iterations without converging and exited `8` (`verification_failed`).
   - With `solver: "eigen"` (`3,749 MB` estimated, `814 MB` actual peak RSS, `1.66 s` wall time), `crucible run` solved all linear/equilibrium/energy/reaction checks cleanly, **but exited `8` (`verification_failed`) on `mesh_validity` (`invalid_element_count: 10`)** because `anvil` emits curved quadratic Tet10s (`Mesh.SecondOrderLinear = 0`) that produce 10 non-positive Jacobians on small fillets. Per `sim-contract-v2`, exit code `8` is NOT treated as a valid result.

## 2. Verified Gaps Blocking Full 74-Body Assembly in Pure CLI

1. **`crucible` CLI (`crucible-job-v1`):**
   - **Single global `material` object only:** Rejects per-volume material maps (`Al 7075-T6` vs `17-4PH H900` steel).
   - **No 3D multi-body ties / MPCs:** Rejects `ties`, `mpc`, `interfaces`; `contact_pair` is 2D Q4 only. Cannot couple the 40 dowel pins to cylindrical bore walls or tie locked actuators/CMC joints.
   - **No lumped `point_masses` or per-volume mass scaling:** Cannot retain the 5 excluded silicone pad masses for modal analysis.
   - **Global-only summary metrics:** No per-component material-specific yield FoS or per-pin reaction breakdowns.
2. **`anvil` CLI (`mesh-spec-v1`):**
   - **No `SecondOrderLinear` / straight-sided T10 option:** Curved mid-side nodes on CAD fillets caused `10` negative-Jacobian Tet10s in `crucible`.
   - **Omitted 3D elements when only `dim: 2` groups are declared.**
   - **No per-solid target sizing or solid exclusion:** Cannot assign `1.0 mm` to pins, `1.25 mm` to links, `2.8 mm` to phalanges, `5.0 mm` to palm, or exclude the 5 silicone pad solids.
   - **No STEP solid-name volume group preservation** across multi-solid assemblies.
