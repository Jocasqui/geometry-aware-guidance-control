# CP-D01 — rigid-body dynamics audit and experimental plant

Status: numerical unit tests passed; not experimentally identified or flight validated.
Scope: plant only. No controller, sensor/estimator, guidance, planner or optimiser changes.
Source: experimental at f983c13bdb2f006e222ec00dcd4f21a48dda3ea2; original dictionary blob b79f57fe2c4d60b3d89d0b84127f59e3bec27bba.
Keep the legacy MATLAB model intact; the new Python kernel is additive.

## Findings

1. Newton–Euler equations in NonlinearModel2_core.m are valid for a constant-mass rigid body. R=Rz Ry Rx maps body to inertial (the original comment says the reverse); gravity is correctly transformed with R transpose. Translation states are body velocities; position is integrated outside the old core.
2. The Euler ZYX rate matrix is singular at pitch +/-90 deg. Clamping cos(theta) alone does not remove tan(theta) singularity. Use a scalar-first unit quaternion mapping body to inertial, with position explicitly in the state. Normalise quaternion at accepted integration steps in a future simulation driver; the rotation helper normalises for evaluation, while the continuous quaternion equation preserves its norm analytically. No change to legacy Euler-controller interfaces yet.
3. buildP constructs a diagonal inertia and can silently repair a singular mixer. The core itself supports a full tensor. Use component masses, centres and own-CoM inertia tensors transformed to common body axes, then parallel-axis theorem to the *actual* assembly CoM. Reject invalid mass/inertia instead of inventing a repair. Rotor positions must be referred to that CoM. No CAD dimensions, masses or component tensors assumed.
4. The dictionary lumps drag into Dv=diag(0.15,0.15,0.25) N s/m and Dw=diag(0.01,0.01,0.014) N m s/rad. Preserve the linear baseline. Add relative wind and an optional axiswise quadratic drag interface, with zero default; the latter is NOT identified and cannot simply be added to previously fitted lumped drag without checking double counting. Rotor inflow, rotor drag and aerodynamic moments require separate identified models.
5. The legacy rotor reaction coefficient kM=0.6 N m/N has length units, and a 1 N change on motor 1 yields body moments [0.088388, -0.088388, 0.6] N m. The yaw moment is 6.7882 times the roll moment for this input. This is a plausibility flag, not proof of a unit error. Do not select another coefficient without torque/RPM/thrust measurements and verified sign conventions.
6. Identified actuator gain 9.0519 N per unit command and time constant 0.060538 s are separate from the hard-coded SLX limit 1.8639 N. The optional target cap in actuator_rate is explicit, and is not equivalent to a downstream output clamp during transients. The old model is first order in thrust, not a rotor-speed or electrical model. No rotor gyroscopic torque is added without rotor inertia and speed data.

## New state and force model

State: 13 scalar entries [position_I(3), velocity_B(3), quaternion_IB(wxyz,4), omega_B(3)]. The quaternion has one norm constraint. SI; right-handed body +X front, +Z thrust; inertial +Z up. The original paper's drawing uses +Y forward; transform CAD data explicitly before using it here.

Each rotor produces F_i=T_i n_i and moment r_i cross F_i + s_i kappa_i T_i n_i (kq_over_t = kappa_i is the nonnegative torque/thrust ratio; no division by actual thrust). Sign s_i denotes reaction torque on body, not an assumed rotor spin direction. Sum about CoM. The external wrench is a force/moment in body axes about CoM.

The aerodynamic force is -Dv v_air - C2*(abs(v_air) elementwise v_air); v_air=velocity_B-R.T wind_I. Rotational damping remains -Dw omega. C2 is zero in the dictionary reference. These are lumped models, not a full rotor aerodynamic model. Full inertia is validated for symmetry, positive definiteness and physical principal-moment triangle inequalities. Separate actuator helper supplies first-order thrust derivative when needed; the rigid-body RHS takes actual thrusts.

## Reproduction

    python -m pip install -r python/requirements-dynamics.txt
    PYTHONPATH=python python -m unittest discover -s python/tests -v

9 numerical tests passed in this environment. Checks: hover; 250 independent legacy-equation samples; pitch +/-90 deg continuity; ballistic motion; torque-free energy and inertial angular momentum; component mass and tensor assembly; relative airflow and passive drag; per-rotor wrench/tilted axes; analytical actuator step.

Additional direct comparison against local Python v0.3 core, 500 seeded samples (Euler nonsingular region): max component absolute difference 1.137e-13 m/s^2 for body acceleration, 4.548e-13 rad/s^2 for angular acceleration, and 3.936e-8 1/s for central-difference rotation matrix rate (finite-difference error included). This is equation-level equivalence, not proof of Simulink time-series equivalence. With additions disabled, the legacy physics is preserved.

## Next dynamics gates (before any GNC or optimisation work)

- D02: identify thrust and reaction torque maps versus rotor RPM, voltage and inflow; obtain motor/propeller inertia and speed dynamics, distinguish motor reaction torque and gyroscopic angular momentum so terms are not double counted. Compare first-order and expanded models on held-out data.
- D03: separate airframe drag, rotor in-plane forces and aerodynamic moments; identify directional/geometry-dependent coefficients with flight data and/or test bench. Use held-out speeds and manoeuvres; assess residuals and model complexity.
- D04: assemble actual component mass distributions from CAD/weighing and validate inertia, CoM and geometry changes. Consider structural modes only if measurements show meaningful coupling; do not make a flexible-body model by default.
- D05: validate trim and linearisation of the revised plant across high-speed operating points and compare measured trajectories/open-loop force responses. Only after this gate revisit the inner rate loop.

References: Castiblanco Quintero et al. (2022), DOI 10.1177/17568293221143785; Castiblanco Quintero et al. (2026), DOI 10.1017/aer.2026.10140; Faessler et al. (2018), DOI 10.1109/LRA.2017.2776353; Sun et al. (2019), DOI 10.2514/1.C035135; Hoffmann et al. (2011), DOI 10.1016/j.conengprac.2011.04.005.
