# CP-D02 — Propulsion identification from professional-pilot Vicon data

**Checkpoint:** 2026-12-12 (Saturday)  
**Resume:** 2026-12-14 (Monday), or when the original Vicon datasets are accessible.  
**Status:** CP-D01 implemented; CP-D02 scientific protocol defined; experimental data pending.  
**Working branch:** experimental only. Do not merge into main.  
**Parent checkpoint:** 23e81a18c4a1570f72cba68b9286496df52f8845.

## 1. Research intent and current baseline

The objective is to improve the physical fidelity of a racing quadrotor model before revisiting the rate, attitude and position/velocity control loops, guidance, trajectory planning and geometry optimisation. Exploit the achievable propulsion envelope while retaining the directional control authority needed for manoeuvres; maximum collective thrust is not an unconstrained control target.

Scientific references:

- Castiblanco Quintero et al. (2022), *Co-simulation platform for geometric design, trajectory control, and guidance of racing drones*. DOI: 10.1177/17568293221143785.
- Castiblanco Quintero et al. (2026), *Optimising drone airframes for racing and flight dynamics performance*. DOI: 10.1017/aer.2026.10140.

CP-D01 provides an additive 6-DoF Newton–Euler Python plant at `python/geometry_dynamics/plant.py`, with position, body velocity, scalar-first quaternion mapping body to inertial, and body angular rates. It supports full inertia, component-based mass properties, individual rotor forces/moments, relative airflow, linear drag and optional quadratic drag. The latter is not identified and defaults to zero. See `docs/cp_d01_dynamics_audit.md`. The previous checkpoint records nine numerical tests and equation-level checks; these are not experimental or Simulink time-series validation.

The MATLAB/Simulink integration v0.2 is preserved. The standalone Python optimisation v0.3 was delivered separately and is not yet committed in this branch; its G03 candidate remains an exploratory result from the prior plant, not a result of CP-D01 or CP-D02. Do not restart optimisation until the physical model is consolidated.

## 2. Propulsion model to review

The inherited first-order model is

    G(s) = 9.0519 / (1 + 0.060538 s).

The source dictionary gives Act_Kp = 9.0519 and Act_Tp1 = 0.060538 s. The paper describes an input in volts whereas the repository uses a normalized command; verify the exact identification input, scaling, operating conditions and units against the original experiment. Do not infer the physical maximum thrust from the numerical gain alone. The 1.8639 N hard-coded limit in the old SLX is a separate model restriction. The inherited kM = 0.6 N m/N reaction-torque coefficient is unverified and requires a units/identification audit. The original plant has m = 0.38 kg and diagonal J = diag(0.0021, 0.0021, 0.0041) kg m^2. These are repository reference values only; do not assume they describe the professional pilot's vehicle.

The researcher reports that the original propulsion identification was associated with a slower pilot, whereas the new Vicon datasets record more demanding flights performed by a professional racing pilot. No new dataset has been accessed yet. Their exact sampling rate, metadata, vehicle, manoeuvres and recording quality are unknown.

## 3. What to retrieve when Vicon access is available

Required first:
- Original position and orientation exports (CSV preferred), including time/frame numbers, units, sample rate, rigid-body name, coordinate-system definitions, rotation convention and missing-frame indicators.
- All available velocity and angular-rate exports, if stored. Establish whether these are Vicon-derived quantities or independently measured.
- Actual mass of the vehicle in each session, battery/payload configuration, and available inertia/geometry documentation. Identify the Vicon rigid-body origin relative to the physical centre of mass and the rotation between its marker frame and the model body frame.
- Preserve multiple runs, dates, session IDs, pilot/vehicle associations and any known take-off/landing or manoeuvre boundaries.

If available, also retrieve synchronized FC/ESC logs: commands, PWM/DShot mapping, RPM per motor, battery voltage and current, timestamps, gyro/accelerometer signals, motor/propeller specifications, and any bench thrust/torque curves. Record unavailable channels explicitly; do not invent them.

Raw pilot/session data may be sensitive and the repository is public. Do not commit raw recordings or personal identifiers without explicit authorization. Use a local private data directory; share anonymised aggregates and provenance only when approved.

## 4. Inverse dynamics with Vicon

Frame convention follows CP-D01: right-handed body +X forward, +Z thrust, inertial +Z up. Let R map body to inertial; g_I = [0,0,-g]^T; e3 = [0,0,1]^T. Use measured timestamps rather than assuming a sample interval. Transform marker pose to the actual CoM before differentiating:

    p_CM,I = p_marker,I + R * r_marker_to_CM,B

where the fixed offset is expressed in consistent body axes. Failure to correct this offset can confuse rotational acceleration with translational acceleration. Verify angle units, handedness, quaternion convention and alignment; use quaternion sign continuity, not naive Euler differentiation. Reject or segment occlusions, invalid poses, timestamp gaps, and discontinuities. Smooth position and orientation with documented methods; differentiate to velocity, acceleration, body angular rate and angular acceleration. Compare derived velocities to any stored Vicon velocities, assess derivative sensitivity across defensible bandwidths, and report edge effects and uncertainty.

For parallel thrust axes, the reconstructed collective thrust conditional on an aerodynamic force model is

    b3 = R e3
    F_non_gravity,I = m (a_CM,I - g_I)
    T_est = b3^T [F_non_gravity,I - F_aero,I]
    r_perp = (I - b3 b3^T) [F_non_gravity,I - F_aero,I].

The perpendicular residual is a model/measurement diagnostic, not thrust. Without a drag estimate, b3^T F_non_gravity,I is an apparent axial force, not necessarily pure propeller thrust. Vicon alone identifies net non-gravitational force; axial drag and collective thrust are not independently observable without additional assumptions or measurements.

The net rotational moment about CoM is

    tau_net,B = J omega_dot_B + omega_B x (J omega_B).

Subtract aerodynamic moments and other modeled contributions before attributing the remainder to propulsion. If rotor angular momentum is modeled in a future version, use a consistent momentum balance and avoid counting motor reaction torque twice. Unknown inertia introduces further uncertainty. Per-motor thrust can be inferred only conditionally under a known, valid allocation map with known reaction coefficients and negligible unmodeled moments; it is not directly observed by Vicon.

## 5. Identification plan and acceptance gates

D02-A — Data audit and provenance: verify frame transforms, units, sample timing, CoM offset, actual mass and inertia. Report missing information and data-quality exclusions before force reconstruction.

D02-B — Kinematics and inverse wrench: reconstruct position/velocity/acceleration and attitude/rates; check hover against mg where applicable, time continuity, physical signs, and uncertainty. Compare multiple smoothing settings and report effective bandwidth. Compute apparent axial force, conditional collective thrust, lateral residual, and net moment. Keep estimates and assumptions separate.

D02-C — Envelope: quantify observed force/acceleration and angular-rate distributions, robust high percentiles, peaks after quality checks, thrust-to-weight estimates, and time spent near observed high demand. Compare slower and professional sessions only if vehicle and measurement conditions are comparable, or explicitly account for differences. The observed peak is a lower bound on possible available peak thrust only if thrust is reliably reconstructed and conditions are comparable; it is never proof of a physical maximum.

D02-D — Model discrimination: preserve the first-order baseline. If only Vicon data exist, identify a defensible apparent-force/envelope description and residual model, not an ESC-to-thrust transfer function. If synchronized inputs and/or RPM are available, compare first-order thrust dynamics with a physically parameterised rotor-speed/propeller model, e.g. T_i = rho n_i^2 D_i^4 C_T(J_i) and Q_i = rho n_i^2 D_i^5 C_Q(J_i), with rotational speed n in rev/s and advance ratio J_i defined consistently with the inflow model. These relations are candidate formulations, not identified parameters. Consider voltage dependence, actuator lag, inflow and saturation only with suitable evidence. Do not add a freely fitted term that duplicates an existing lumped force.

D02-E — Validation: fit on complete training runs, reserve independent runs/manoeuvres for evaluation, report error and uncertainty, compare predictive improvement over the inherited model and assess parameter identifiability. Report sensor/measurement limitations, model scope, and confidence intervals or sensitivity ranges. If data are insufficient, stop at the identifiable envelope and specify the missing experiment. No physical maximum, calibrated torque map, or verified motor model may be claimed from pose-only data.

## 6. Resume order

1. Obtain the original professional-pilot Vicon captures and the relevant mass/configuration metadata.
2. Start D02-A without changing the existing plant; create a reproducible offline data ingestion/quality report.
3. Reconstruct the experimental inverse-dynamics quantities before proposing new model coefficients.
4. Proceed to identification/held-out validation only if justified by available channels.
5. Freeze CP-D02 only after recording the evidence, limitations and tests. Then continue CP-D03 aerodynamics, CP-D04 physical mass distribution, CP-D05 trim/linearisation and dynamic validation.
6. Only thereafter review each control loop, guidance/planning and the multi-objective optimiser in that order.

No changes to the plant, controllers, estimator, guidance, planner or optimiser are made in this handover. No experimental data have been analysed. No flight or manufacturing authorization is implied.
