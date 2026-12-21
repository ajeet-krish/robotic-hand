# CrucibleFEA report: palm_frame_revC_cli_benchmark (static)

> **FAILED RUN. No verified claim is permitted. Do not use these values as validated results.**

**Verdict: failed** | Status: error | Maturity: stable | V&V pack: vv-static-v2

## Intent

What is the linear static elastic structural response: displacements and stresses under the supplied constraints and loads of model 'palm_frame_revC_cli_benchmark'? No acceptance criteria were supplied, so this run is descriptive.

- Analysis: static
- Model: `/Users/ajeet/Projects/CAD/humanoid-hand/analysis/cli_benchmark/anvil_out/mesh.msh`
- Descriptive: yes

## Inputs

- Mesh: `/Users/ajeet/Projects/CAD/humanoid-hand/analysis/cli_benchmark/anvil_out/mesh.msh` (2.256300E+04 nodes, 1.153600E+04 elements, 6.768900E+04 DOFs, T10=11536)
- Material (SI, source inline in job file '/Users/ajeet/Projects/CAD/humanoid-hand/analysis/cli_benchmark/palm_static_job.json'): E = 7.170000E+10 Pa, nu = 3.300000E-01, rho = 2.810000E+03 kg/m3, thickness = 1.000000E-02 m, k = 4.500000E+01 W/mK
- Units: declared SI; conversion: none; SI inputs

| # | Type | Selector | Nodes | Faces | Resolved |
|---|---|---|---|---|---|
| 0.000000E+00 | constraint | set:wrist_fixed | 1.174000E+03 | - | yes |
| 1.000000E+00 | force | set:index_deck | 6.700000E+01 | - | yes |

## Units

Declared: SI; original: SI; conversion applied: no. Inputs are SI; original and SI values are identical. Output keys encode SI units (_m, _pa, _k, _hz).

## Assumptions

- Linear elastic, isotropic material response with small strains and small rotations.
- Material properties are constant with temperature and time; no initial or residual stress is included.
- 3D continuum model uses the element formulations present in the mesh.
- Boundary conditions and loads are idealised as stated in the job; rigid body motions are removed by the constraints.
- Steady static loading; inertia, damping, contact and nonlinear effects are neglected.

## Method and execution

1. Read job JSON, resolve paths relative to the job file and validate schema, capabilities and mesh references.
1. Load mesh '/Users/ajeet/Projects/CAD/humanoid-hand/analysis/cli_benchmark/anvil_out/mesh.msh' with 22563 nodes and 11536 supported elements (T10=11536).
1. Assign material properties, resolve every boundary condition selector to nodes or faces, and record the resolved counts.
1. Assemble the global system in COO format with deterministic per-thread entry buffers, convert to CSR, and apply boundary conditions.
1. Solve the linear system with the selected backend and preconditioner under the configured thread, memory and time budget.
1. Recover element stresses and principal stresses from the displacement solution.
1. Run the mandatory solver-owned verification checks, compute deterministic field hash, render standard plots and explain the result.

Solver: requested cg, used cg, preconditioner IC(0), iterations 1.000000E+04, converged no.

Mandatory checks are solver-owned and fail closed; a failed check yields status error and exit code 8 with no verified verdict.

## Results

Results for palm_frame_revC_cli_benchmark (static): max_displacement_m = 3.442184E-04; max_von_mises_pa = 2.611797E+08; element_stress_count = 1.153600E+04

| Quantity | Value |
|---|---|
| max_displacement_m | 3.442184E-04 |
| max_von_mises_pa | 2.611797E+08 |
| element_stress_count | 1.153600E+04 |

Extreme value locations:

- max_displacement: 3.442184E-04 at node 2009 at (-0.037, -0.00129762, 0.0960995) m
- max_von_mises: 2.611797E+08 at element 6569 centroid at (-0.0337216, -0.00525, 0.0727893) m

## Verification

**Verdict: failed** (V&V pack vv-static-v2, evidence `verification.json`)

| Check | Meaning | Value | Threshold | Status | Consequence of failure | Remedy | Evidence |
|---|---|---|---|---|---|---|---|
| mesh_validity | Mesh elements and nodes are valid and finite | 1.000000E+01 | == 0.000000E+00 | fail | The model contains invalid or degenerate geometry; results are meaningless | Repair or remesh the flagged elements (run inspect and inspect quality metrics), then rerun | verification.json |
| boundary_resolution | Every boundary condition selected the intended nodes or faces | 1.241000E+03 | >= 1.000000E+00 | pass | A load or constraint did not attach to the model; the solve does not represent the intended problem | Fix the selector set name or node list shown in boundary_evidence and rerun validate | verification.json |
| finite_values | All displacement, stress, frequency and temperature results are finite | 0.000000E+00 | == 0.000000E+00 | pass | The solution contains NaN or infinity; no engineering conclusion is valid | Check mesh validity, material values, constraints and solver options, then rerun | verification.json |
| linear_residual | Solved displacements satisfy the linear system to solver tolerance | 1.426214E+00 | <= 1.000000E-07 | fail | The reported displacements do not solve the intended equations; stresses and reactions are unreliable | Use a direct solver (eigen/cholesky), tighten cg_tol, or switch preconditioner, then rerun | verification.json |
| equilibrium | Free nodes are in force equilibrium with the applied loads | 1.426214E+00 | <= 1.000000E-06 | fail | Internal forces do not balance applied loads at free nodes; the stress field is not in equilibrium | Refine or repair the mesh, check load application, and rerun with a direct solver if needed | verification.json |
| reaction_balance | Support reactions balance the total applied load | 1.638708E-01 | <= 1.000000E-06 | fail | Global force balance is violated; the solution or load path is inconsistent | Check constraints, applied loads and solver convergence, then rerun | verification.json |
| energy_balance | Strain energy equals external work for the linear solution | 3.657542E-06 | <= 1.000000E-06 | fail | The solution violates work-energy balance; displacement and stress results cannot be trusted | Check constraints, loads and solver convergence, then rerun with a direct solver if needed | verification.json |
| stress_sanity | Recovered stresses are finite and internally consistent | 0.000000E+00 | == 0.000000E+00 | pass | Stress recovery produced invalid values; strength conclusions are unreliable | Check element quality, material values and postprocessing, then rerun | verification.json |
| solver_convergence | Linear solver reported convergence within its iteration limit | 1.000000E+04 | <= 1.000000E+04 | fail | An unconverged iterative solve can return a plausible but inaccurate displacement field | Increase cg_max_iter, use a stronger preconditioner, or select the eigen direct solver | verification.json |

- **mesh_validity** (fail): invalid_element_count counts elements with non-positive or non-finite Jacobian, degenerate measure, invalid connectivity or non-finite coordinates. Must be zero.
- **boundary_resolution** (pass): resolved_boundary_targets is the total number of nodes (or faces for surface conditions) matched by all boundary condition selectors. Must be at least 1 and every condition must resolve.
- **finite_values** (pass): nonfinite_value_count counts NaN or infinite values in the engineering result fields. Must be zero.
- **linear_residual** (fail): relative_residual = ||K u - f||_2 / ||f||_2 on the matrix and right-hand side actually solved after boundary conditions. A value near 1e-10 means the linear equations are satisfied to roughly ten significant figures; the threshold is solver-owned.
- **equilibrium** (fail): relative_equilibrium_residual = ||(K u - f)_free||_2 / ||f_free||_2, computed only on unconstrained degrees of freedom. It measures how well internal forces balance external loads away from supports.
- **reaction_balance** (fail): relative_reaction_balance_error = ||sum(R_support) + sum(f_applied)||_2 / max(||sum(R_support)||_2, ||sum(f_applied)||_2) over translational components. Reactions are recovered from the original assembled stiffness at constrained DOFs.
- **energy_balance** (fail): relative_energy_error = |0.5 u^T K u - 0.5 u^T f| / max(|0.5 u^T K u|, |0.5 u^T f|). For a converged linear elastic solution the two energies agree; a large gap signals an inconsistent solve.
- **stress_sanity** (pass): invalid_stress_count counts elements with non-finite principal stresses or von Mises, negative von Mises, or principal stresses out of descending order (sigma_1 >= sigma_2 >= sigma_3 in 3D; sigma_1 >= sigma_2 in 2D).
- **solver_convergence** (fail): cg_iterations is the iteration count (0 for direct solvers); CG must set its converged flag and stay within cg_max_iter. Direct solvers pass when factorization and back-substitution return without error.

## Acceptance outcome

**descriptive**: No acceptance criteria were supplied. This analysis is descriptive and does not establish adequacy, fitness for service, certification or compliance with any limit.

## Caveats

- **slow_iterative_convergence**: CG used 10000 of 10000 allowed iterations; residual growth or near-singularity is possible Remedy: Try preconditioner ssor, ic0 or block, or use the eigen solver; confirm residual before relying on results

## Plots

This run failed verification. Plots are intentionally not generated so no unlabelled valid-looking graphic can be mistaken for a verified result.

## Not checked

- mesh convergence or discretization error unless a separate convergence study is run
- material nonlinearity, plasticity, creep, buckling, contact or large deformation
- fatigue life, fracture, residual stress or environmental degradation
- temperature-dependent properties, anisotropy or composite layups
- dynamic, impact or vibration effects

## Prohibited conclusions

- Do not claim fitness for service, certification, or design adequacy beyond the stated linear static assumptions.
- Do not extrapolate stresses or displacements beyond the linear elastic, small-deformation regime.
- Do not present results as verified when the verdict is failed; failed runs carry no verified claim.
- Do not treat this descriptive analysis as proof of meeting acceptance criteria unless criteria were separately evaluated.

## Sensitivity untested

- mesh convergence or discretization error unless a separate convergence study is run
- material nonlinearity, plasticity, creep, buckling, contact or large deformation
- fatigue life, fracture, residual stress or environmental degradation
- temperature-dependent properties, anisotropy or composite layups
- dynamic, impact or vibration effects

## Next steps

| Action | Reason | Command or request | Expected outcome |
|---|---|---|---|
| Fix the failing mandatory checks and rerun | Mandatory check(s) failed: mesh_validity, linear_residual, equilibrium, reaction_balance, energy_balance, solver_convergence; no verified claim is permitted | `inspect result.json verification.checks, apply the listed remedy, then run: crucible run /Users/ajeet/Projects/CAD/humanoid-hand/analysis/cli_benchmark/palm_static_job.json` | a new run directory with verdict verified or usable_with_caveats |
| Address caveat slow_iterative_convergence | CG used 10000 of 10000 allowed iterations; residual growth or near-singularity is possible | `Try preconditioner ssor, ic0 or block, or use the eigen solver; confirm residual before relying on results; then rerun: crucible run /Users/ajeet/Projects/CAD/humanoid-hand/analysis/cli_benchmark/palm_static_job.json --out <new_output_dir>` | caveat removed or verdict remains usable_with_caveats with a documented reason |
| Review the report and verification evidence before communicating results | The verdict, mandatory check table and captioned plots are the evidence a reviewer needs | `crucible report /Users/ajeet/Projects/CAD/humanoid-hand/analysis/cli_benchmark/crucible_out (supported)` | report.md and report.html regenerated from result.json alone with the same verdict |
| Archive the run directory and reproduction manifest | Job and mesh hashes, resources, platform and fields_hash allow audit and deterministic rerun | `crucible result /Users/ajeet/Projects/CAD/humanoid-hand/analysis/cli_benchmark/crucible_out --summary (supported)` | the same engineering values and fields_hash on a reproducible rerun |
| State explicit acceptance limits before using the result for a design decision | This run has no acceptance criteria and never implies adequacy; criteria and the check command are planned P1 capabilities | `record limits in the project review (planned P1: job acceptance_criteria with crucible check)` | a pass, fail or unknown acceptance outcome with measured margin once P1 ships |
| Assess mesh sensitivity if peak values govern the design | Discretization error is not quantified in a single-mesh run; convergence study is a planned P1 capability | `refine the mesh, update mesh path in a copy of the job, and run: crucible run <new_job> --out <new_output_dir>` | quantified peak value change between meshes and a convergence verdict |

## Provenance and reproduction

- Job: `/Users/ajeet/Projects/CAD/humanoid-hand/analysis/cli_benchmark/palm_static_job.json` (sha256:1588ef8f9c98358c359089ed8eb072a4589c485f9419e279933a4799dd016d75)
- Mesh: `/Users/ajeet/Projects/CAD/humanoid-hand/analysis/cli_benchmark/anvil_out/mesh.msh` (sha256:c376fb8468f4e8a3994bbfdadc8d22f6998ea64fbf3bdf64f8c288451d9e399f)
- Deterministic field hash: `sha256:377d3bb73993c909d26414126155a0ffed4bbaacbe093ccb4388403d34ef4308`
- CLI/schema: 1.0.0 / schema v1.000000E+00
- V&V pack: vv-static-v2 | Build: crucible 1.0.0 / C++20 / /Users/ajeet/Projects/Tools/crucible-fea/build/crucible
- Platform: macOS (darwin) | Command: `crucible run /Users/ajeet/Projects/CAD/humanoid-hand/analysis/cli_benchmark/palm_static_job.json --out /Users/ajeet/Projects/CAD/humanoid-hand/analysis/cli_benchmark/crucible_out`
- Resources: profile balanced, threads 5.000000E+00, memory budget 4.096000E+03 MB, timeout 6.000000E+02 s
- Determinism: Engineering values and fields_hash are deterministic for the same job, mesh, build and platform; timings, PIDs and timestamps are excluded. Fields hash is SHA-256 over IEEE-754 little-endian doubles.
- Drift status: fresh run; current job and mesh match the provenance manifest

