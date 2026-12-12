# Geometry optimisation v0.2 — integration checkpoint

Status: implementation in a feature branch; **MATLAB/Simulink execution pending**.
No new Simulink-derived optimum is claimed. No physical flight or manufacturing authorisation.
Base: 87329ebba69c90ed709e284df78d0a23b463f473.

## Scientific scope

The integration uses the nonlinear core, identified actuator dynamics, LoS waypoint
manager, guidance and LQR cascade of the actual NonlinearModelSimulink model.
The original binary model and dictionary are not edited: a disposable copy is
patched in memory, and every candidate is checked after simulation for P, mixer,
trim and controller consistency. The existing model has a 2 x 2 m waypoint
example and constant per-segment speed, not the complete calibrated racing
benchmark from the article. The new smoke stadium is a software integration
test. The race configuration uses 50 m straights and 2.5 m radius curves but
the current LoS/speed law may not pass at its provisional nominal speed.
Do not tune per candidate. Establish a feasible common reference benchmark first.

Source: Castiblanco Quintero et al. (2026), DOI 10.1017/aer.2026.10140,
Tables 1–2 and 5–6; Fig. 1 uses +Y forward while current ZYX control model
uses +X forward. Candidate inertia bounds are interpreted by named physical
roll/pitch/yaw axes, not a blind axis index swap. Seven genes consist of
four geometry variables and three central-box dimensions. Unlike the
published seven variables, the inertias are derived from a provisional mass
model; CAD/mass/drag/thrust calibration is still required. The 2% inertia
margin and geometric tolerances are exploratory decisions.

All six flight indices are reported: J1 straight speed, J2 curve speed,
J3 first ordered lap time, J4 peak acceleration, J5 normalized ESC-command
RMS (proxy, not volts or energy), JP peak absolute pitch. The default active
objectives are -J1, -J2, J3 and J5 with tracking, altitude, motor saturation,
tilt and lap gates. Peak acceleration/pitch are diagnostics rather than
blindly maximised. Objective subsets and signs can be changed explicitly.
The two-run scientific reproduction should calibrate objectives and reference
track before changing these settings. Fixed LQR weights are established once
on the dictionary baseline and used for every candidate (algebraic LQR
solution recomputed for the new plant); FIXED_GAINS is a separate experiment.
This is not a full estimator/sensor uncertainty model.

## Corrections

- The article's included front/rear angles are not the diagonal azimuths
  expected by buildP. Use explicit CoM-relative coordinates and check
  physical channel permutation and spin pattern. No silent geometry repair.
- The signal named T_max is the four dynamic actuator outputs, not the
  physical maximum. Original InitFcn hardcodes 1.8639 N and master runner
  uses initial samples and 2 x hover trim. The optimisation path reads
  Act_Kp with the model's normalized 0..1 ESC limit and uses Act_Tp1
  unchanged. Do not mix this bound with the article's other motor model.
- A trim-dependent bound would favour some geometries artificially.
  Recompute real wrench component bounds from M and fixed actuator ceiling;
  retain individual motor saturation and measure actual clipping.
- S-function now uses its owning model root. The central FD linearizer
  no longer uses a 1e-12 perturbation at zero; analytic hover B cross-check.
- Scratch session prevents candidate dictionary contamination. No changes
  to main, source SLX or source SLDD.

## Execution

MATLAB, Simulink, Control System Toolbox, System Identification Toolbox
and official ev-MOGA 1.71 (File Exchange 31080) are required. No substitute
optimizer is selected automatically.

From repository root, with the original model and dictionary closed:

    addpath(fullfile(pwd,'scripts','optimisation'));
    test_ga_geometry
    test_ga_metrics
    ga_probe_evMOGA
    report=ga_smoke(pwd)
    assert(report.pass)

Only after the smoke test passes:

    c=ga_config("smoke");
    result=ga_run_evMOGA(pwd,c);

For the aggressive benchmark, use ga_config("race") and validate the
same baseline before searching. A baseline failure, solver API mismatch,
missing logs, callback override, numerical inconsistency or no feasible
refined solution prevents candidate export. Every valid candidate is run
in both directions. Two seeds, cached evaluations, explicit invalid reasons,
checkpoints, exact Pareto filtering, half-step refinement of the coarse
front and normalized-ideal selection are provided. The candidate JSON,
Pareto CSV, MAT data and scale geometry PNG are generated only on a
successful run. A selected compromise is not a proof of global convergence.

## Offline numerical audit actually performed

The prior v0.1 Python screening was rerun for its synthetic reference and
G01 with the original model InitFcn's stated nominal limit 1.8639 N/motor
instead of the prior assumed 5 N/motor. Both directions, dt=5 ms, 25 and
40 ms deterministic filtered-state proxies. This is a sensitivity test,
not the dictionary-calibrated Simulink run.

| Filter | Reference time (s) | G01 time (s) | Reference thrust RMS/limit | G01 thrust RMS/limit | Reference RMS track (m) | G01 RMS track (m) |
|---|---:|---:|---:|---:|---:|---:|
| 25 ms | 13.265 | 13.230 | 0.513868 | 0.504286 | 0.414095 | 0.401799 |
| 40 ms | 13.270 | 13.240 | 0.518211 | 0.508798 | 0.412256 | 0.413538 |

G01 remains feasible under the earlier screening gates, but its relative
tracking benefit disappears at 40 ms. The candidate is retained as a seed,
not a new optimum. The above values are not directly comparable to the
new J5 normalized ESC-command metric.

An independent Python/SciPy numerical cross-check also verified positive
hover reserve, normalized mixer conditioning (1.000 reference, 1.0312 G01),
local frozen-weight LQR stability and ordered gate arithmetic on synthetic
perfect-path traces. The separate rate-loop stability check was strengthened
to include a first-order actuator state and the complete attitude/rate
cascade. With provisional reference parameters and 60.538 ms lag, the
minimum damping ratio of the augmented linear cascade is approximately
0.032: stable but lightly damped. This is diagnostic only; the true model
must pass closed-loop time-domain tests. The session reads the actual
identified Act_Tp1 instead of assuming this illustrative time constant.

MATLAB/Simulink and the official solver were unavailable to the integration
authoring environment. The MATLAB tests and smoke run are supplied but have
not yet been executed. Static inspection used the actual SLX XML and source.
