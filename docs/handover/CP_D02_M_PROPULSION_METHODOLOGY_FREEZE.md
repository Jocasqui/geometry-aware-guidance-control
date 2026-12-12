# CP-D02-M — Propulsion methodology freeze

Date: 2026-12-12. Repository placement: `docs/handover/CP_D02_M_PROPULSION_METHODOLOGY_FREEZE.md`.

**Status: METHODOLOGY FREEZE — SYNTHETIC PYTHON REFERENCE PASS — MATLAB AND EXPERIMENTAL VALIDATION PENDING.**

This additive checkpoint on `experimental` records the authorized freeze of the offline methodology. It is not a closed CP-D02, calibrated motor model, validated physical limit, or flight authorisation. No merge into main, no source-plant parameter change, and no experimental data publication.

## Repository anchor (read-only audit)

Repository: https://github.com/Jocasqui/geometry-aware-guidance-control

| Ref | SHA / purpose |
|---|---|
| `main` | `87329ebba69c90ed709e284df78d0a23b463f473` |
| `feature/geometry-optimisation-v02` | `f983c13bdb2f006e222ec00dcd4f21a48dda3ea2` |
| CP-D01 | `23e81a18c4a1570f72cba68b9286496df52f8845` |
| `experimental` HEAD, CP-D02 | `7537d170b0dd5274590867b6d9354a77f0829e1f` |

`experimental` is ahead of `main` by six commits and the geometry feature branch by two, behind neither. CP-D01 adds the independent Python Newton–Euler plant and its nine reported unit tests. CP-D02 adds the handover protocol only. The existing protocol requires evidence before closing CP-D02. This subordinate checkpoint freezes the method, not the experimental result.

Source records: [CP-D02 handover](https://github.com/Jocasqui/geometry-aware-guidance-control/blob/7537d170b0dd5274590867b6d9354a77f0829e1f/docs/handover/CP_D02_VICON_PROPULSION_IDENTIFICATION.md); [CP-D01 audit](https://github.com/Jocasqui/geometry-aware-guidance-control/blob/23e81a18c4a1570f72cba68b9286496df52f8845/docs/cp_d01_dynamics_audit.md); [geometry integration](https://github.com/Jocasqui/geometry-aware-guidance-control/blob/f983c13bdb2f006e222ec00dcd4f21a48dda3ea2/docs/geometry_optimisation_v02.md).

The original SLX (`4acc8e4b6b15511df769ad0ba692ac869cfa2478`) and SLDD (`b79f57fe2c4d60b3d89d0b84127f59e3bec27bba`) have matching Git blob identifiers in main and experimental. The numerical source-dictionary values below are documented in the CP-D01/CP-D02 audit; no native MATLAB dictionary read was performed here. The reported `Act_Kp=9.0519`, `Act_Tp1=0.060538 s`, 1.8639 N/motor legacy cap, mass 0.38 kg, and reaction torque/thrust ratio 0.6 m must remain unchanged pending physical calibration. The gain's input scaling (voltage vs normalized command) must be reconciled; `ga_session.m` sets the model cap to `Act_Kp` for normalized command. That convention is not a verified physical ceiling. The CP-D01 target cap and SLX output saturation also need reconciliation. `T_max` signal denotes four dynamic actuator outputs, not the physical maximum.

## Frozen evidence

- `vicon_thrust_estimator_v01.zip` SHA-256 `833953b7356078e4b89755d66e74455a116fe3de3d590009751587fdfb03b1fe`.
- `propulsion_identification_v02.zip` SHA-256 `d749514591351c78466e8a29b5aa0147225b4e998e9c84c6b68443e29825a0bb`. Contains 19 files, including v0.1 and v0.2 code, synthetic fixtures and documentation.
- ZIP CRC check and matching all 19 extracted files to current package directory: PASS.
- Both Python reference scripts rerun from an isolated copy of the exact v0.2 archive, Python 3.13.5, NumPy 2.3.5, SciPy 1.17.0, single BLAS/OMP thread. Both produced PASS and byte-identical result JSONs compared with the archived reference. The frozen archive was not modified.

| Synthetic result | Value |
|---|---|
| Effective thrust RMSE, noisy 160 ms | 0.150727605 N |
| Collective identification reserved-block RMSE | 0.152839210 N |
| Individual identification reserved-block RMSE | 0.152268422 N |
| Common-input individual fit | REJECT_EXCITATION |

Synthetic only; aerodynamic truth is supplied to the reference fit; temporal holdout within synthetic runs is not independent flight validation. `CANDIDATE` denotes numerical checks only. Native MATLAB/Simulink and ev-MOGA remain unexecuted in this audit. No Vicon experimental recording has been accessed or analysed. The CP-D01 test suite was reviewed, not re-executed in this audit.

All 19 files from the exact v0.2 archive are included under `scripts/identification/propulsion/`, with matching Git blob identifiers computed from the original local bytes. The archive itself is preserved separately; its extracted files, not a duplicate ZIP, are tracked. For SHA-256 verification against the manifest below, replace the original `propulsion_identification_v02/` prefix by `scripts/identification/propulsion/` when running from repository root. The archived README statements about no GitHub changes and dictionary values refer to the original authoring session; this checkpoint is the subsequent authorized import. The numerical source-dictionary values are documented audit values, not newly extracted by MATLAB.

## Placement in CP-D02

| Gate from existing handover | Status |
|---|---|
| D02-A — audit/provenance | Adapter available, real import and metadata validation pending |
| D02-B — kinematics/inverse wrench | Translational inverse-force method frozen; angular rates, angular accelerations, net moments and actual calibration pending |
| D02-C — envelope | Not established; compute quality-controlled observed force distributions and robust percentiles on real runs; observed peak is not physical capacity |
| D02-D — model discrimination | First-order collective/individual fitting method frozen; actual baseline scaling, aero model, excitation, clock alignment and validation pending; RPM/voltage/inflow and torque maps remain open |
| D02-E — validation | Python synthetic PASS; native MATLAB, independent experimental runs, uncertainty and residual assessment pending |

No extension to physical modelling, controllers, estimator, guidance, planner or geometry optimiser before the corresponding gates. Do not equate this tooling checkpoint to closure of D02-A–E.

## Resume: 2026-12-14 or when data are available

1. Locate this CP-D02-M commit on `experimental`, verify the package hashes, and review any subsequent changes before proceeding. Keep `main` untouched. The standalone offline tools are at `scripts/identification/propulsion/`. Preserve the legacy binary files and plant parameters. Do not publish raw recordings, pilot identifiers or unpublished experimental data in the public repository.
2. Recover original position/orientation files, timestamps or frame counts, actual sampling frequency, units and conventions, quality/occlusion flags, vehicle mass, CoM lever arm, configuration and available independent logs. Use right-handed +X forward, +Z thrust, +Z world up to align with CP-D01; confirm transforms and use consistent gravity (CP-D01 uses 9.81, estimator default 9.80665).
3. Run `run_synthetic_validation(false)` and `run_identification_validation(true)` in MATLAB before real inference. The current import adapter handles flat/verified tables; native multi-row Vicon headers require an audited mapping. Inspect validity and window sensitivity. Add angular inverse-dynamics only when data and inertia allow.
4. If pose only, report apparent axial force and transversal force, with uncertainty; no ESC transfer-function or physical-ceiling claim. If synchronized final ESC commands exist, use justified aero hypotheses and a collective first-order candidate before individual identification. If commands are faster than Vicon, extend integration to native ESC timestamps before estimating fast lag. Preserve independent training/validation flights; check sensitivity, residuals, confidence ranges and independent synchronization.
5. Reconcile command units, actuator saturation, voltage and RPM effects with original identification experiment and bench data. Obtain calibrated torque/propeller data or record the limitations. Only close CP-D02 after recording experimental evidence, what is identifiable and the remaining uncertainties, consistent with the existing protocol. Proceed in order CP-D03 aerodynamics, CP-D04 mass distribution, CP-D05 trim/linearisation/dynamic validation, then GNC and optimisation.

## Archive manifest (SHA-256)

```text
52dbc92c665cec994e6e28c9c6a09173bcd5cec681be329f77eafa1b8763375f  propulsion_identification_v02/README.md
533e368a839b93f0ffc2412e2a6873101fe3db90f839af7b94defa021a2e03b5  propulsion_identification_v02/README_v02.md
c99b7be2129def294cbd1fb72639cb6b7efcdf7e1e2018f76c5124d61802954d  propulsion_identification_v02/align_esc_commands.m
a4d90986e7fb09051ebbc6343416245bd5e2acd55f5fa589162f839bd5d455f0  propulsion_identification_v02/estimate_collective_thrust.m
af8281e89aecaab087e1735dd89a087c104a7a13aca8839a5a24250a45a9261e  propulsion_identification_v02/fit_lateral_drag.m
ada3aa4feb561eaef75e6d538eb17c747239670c46b3bebaa320ebb425d3858e  propulsion_identification_v02/identification_common.csv
f3262c56537ab2e02d3458aa3c54b9bf8d484d032628b8357fac5bf1cbaecf7e  propulsion_identification_v02/identification_results.json
55356a2db827410b12f8638db7f09f30f0b1047173f6e477b50e3616488453a8  propulsion_identification_v02/identification_rich.csv
466eaf92bd57f777537e42f2186245d623a00d2679001a14a17ef395c776b90c  propulsion_identification_v02/identify_propulsion.m
629314875db779a1dd0b74e20c79a52d22f5ba212db6ad5fc62036fbe2acc8f8  propulsion_identification_v02/process_vicon_capture.m
1e0c60b5758ff1ee7468f86d659ba462f4d163ce518f95218f95cd19577f8c79  propulsion_identification_v02/reference_noisy_0p16.csv
f613a3b1e00b43cf7211c70c6d8a85d8c19c608dc8561b15f9d836223815b867  propulsion_identification_v02/run_identification_validation.m
c50b05515da706c2fe9976bf74c5a4c6687952969fbde84396509ff5c0a0ed67  propulsion_identification_v02/run_synthetic_validation.m
27ea0d224b57eb21e9f0ac71b69336715e6d9ddc474e17d743a928b0fdf8ba27  propulsion_identification_v02/synthetic_config.json
39f5b6ce62a8f98bb06f57705ba48cc8dae1f3fb882d69c3b1afde33cc89df7e  propulsion_identification_v02/synthetic_racing.csv
5c61860b717ad6e458fe870931ac3e8ba02aac85e0211836881cc4be8d6b4e3a  propulsion_identification_v02/validate_identification.py
441c1b375ffb17e722a09e8adff28000517516b3da1eb204179f397c8ae0e729  propulsion_identification_v02/validate_reference.py
65937e8630955c082ce43ba15c69a664ffdcef137997046977b36371134a1269  propulsion_identification_v02/validation_results.json
b21fb128ee5ab7846355a463d55e8d27aca7b8ba4cc5751955994936c2cf455c  propulsion_identification_v02/vicon_align_frames.m
```
