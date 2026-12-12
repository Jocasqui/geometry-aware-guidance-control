# Propulsion identification v0.2 — 12 December 2026

Status: synthetic independent Python/SciPy reference PASS; MATLAB implementation and harness supplied but **not executed in MATLAB**. No real racing Vicon data, motor dictionary values or hardware limits have been analysed. No changes to GitHub. All v0.1 files are retained unchanged. See `README.md` for the inverse-dynamics estimator.

## Scientific contract

Reference branch: `feature/geometry-optimisation-v02`, [geometry_optimisation_v02.md](https://github.com/Jocasqui/geometry-aware-guidance-control/blob/feature/geometry-optimisation-v02/docs/geometry_optimisation_v02.md), blob `d376d4fd515f556e97d3612ffc2c0a4f53e1c208` previously retrieved. `T_max` is the four dynamic actuator outputs, not the physical limit. `Act_Kp` and `Act_Tp1` remain the baseline gain and first-order lag. No actual numerical dictionary values have been retrieved. No parameter is automatically written to the dictionary or repository.

Input contract: final normalized motor commands, not RC stick values, Nx4 on the time grid of the Vicon estimator; each input held constant until next grid sample. Motor numbering and command normalization must be documented. `FaW` is an explicit Nx3 hypothesized/independently estimated external aerodynamic force in N, expressed in world coordinates. An unknown axial aero force and collective rotor thrust cannot be uniquely separated using pose alone; even with inputs, parameter estimates are conditional on the aero hypothesis. Never substitute zero silently. Synthetic oracle forces are used to verify the algorithm, not realistic availability of aero truth.

## Forward model and observation

T_i[k+1] = exp(-dt/tau_i) T_i[k] + K_i (1-exp(-dt/tau_i)) u_i[k].

Use a unit-gain response z_i, T_i = K_i z_i; for the collective candidate use the mean command and one equivalent gain and lag. This is exact only for the corresponding equal-parameter model (or common input and lag); otherwise an approximation. Conditional on the lags, the prediction is linear in K. Fit by variable projection: nonnegative least squares on gains, multistart bounded nonlinear optimisation on tau. Python uses scipy least_squares; MATLAB uses fminsearch and enumerates the active sets of the small nonnegative linear least-squares problem. Algorithms are independent, not bitwise identical.

Define H[F] = b(t)^T D2{double integral of F(t)}, with b the measured and filtered world thrust axis and D2 the same local polynomial differentiator as in v0.1. Integrate forces by piecewise-linear interpolation (exact integration of that interpolant); constant gravity cancels after differentiation and gravity compensation. The unknown initial position and velocity are affine terms annihilated by D2. Columns are H[b z_i]; observation offset H[FaW]. Fit y = T_eff - H[FaW] on the first 65% of the time span, reserve the last 35%, and leave a guard h_position + h_attitude on each side so raw smoothing windows do not overlap. On each uninterrupted segment initialise z_i at u_i(0), then discard 6*tau_upper plus half the position window to reduce unknown initial state bias. No gap bridging. The raw attitude is not simulated; measured filtered attitude is treated as an input. Model discretisation and attitude noise remain limitations.

The `naive` diagnostic compares instantaneous thrust + axial aero directly with the filtered Vicon result. Not recommended for final identification. The `aware` model projects after applying the forward observation operator. Only the differentiation chain is exactly reproduced; uncertainty in pose/CoM correction, filtering of attitude and aerodynamic force is not fully modelled.

## Identifiability and validation gates

Exploratory defaults: lag range 15–200 ms (change only with documented physics), minimum std of each fitted input 0.005 normalized units, centered input singular-value ratio >=0.02, full log-parameter sensitivity ratio >=0.001, positive gains, no lag at bounds, optimiser convergence. A `CANDIDATE` passes these numerical checks only, not a physical or statistical validation. An identical input to all motors cannot identify motor-labelled gains individually. A near-zero singular-value ratio or poorly conditioned full sensitivity matrix flags insufficient excitation. No confidence intervals claimed: residuals are time-correlated because of filtering. Use flight/block bootstrap and independent flight validation once sufficient real records exist. A single temporal split is not independent flight validation; repeat across entire held-out flights before any parameter acceptance. Inspect residual autocorrelation and dependence on command, speed, voltage, attitude, and acceleration.

## Run MATLAB

```matlab
addpath(pwd);
r1 = run_synthetic_validation(false);
assert(strcmp(r1.status,'PASS'));
r2 = run_identification_validation(true);
assert(strcmp(r2.status,'PASS'));
```

Independent Python reference (NumPy/SciPy): `python validate_identification.py`. This regenerates both synthetic fixtures and the JSON results with fixed seeds. The old v0.1 reference can separately be reproduced using `python validate_reference.py`.

## Real-data usage after calibration

```matlab
% p, q and t: original Vicon; cfg: real frame/mass/lever calibration.
out = estimate_collective_thrust(t,p,q,cfg);
% tESC, motorCommands: actual final ESC channels, normalized explicitly.
% clockScale and clockOffsetS must be established independently.
[U,sync] = align_esc_commands(t,tESC,motorCommands,clockScale,clockOffsetS,maxAgeS);
assert(~sync.downsampleWarning,'Use the original command grid before fitting fast dynamics');
% FaW: independently justified aero force hypothesis, not a hidden default.
opt = struct('model','collective','aeroLabel','documented aero model');
% If recovered from the actual dictionary, supply these four-element vectors:
% opt.baselineK_N = Act_Kp_vector;
% opt.baselineTau_s = Act_Tp1_vector;
f = identify_propulsion(out,U,FaW,opt);
% Only after inspecting diagnostics, attempt the labelled individual model:
opt.model='individual';
fi = identify_propulsion(out,U,FaW,opt);
```

`align_esc_commands` maps `t_Vicon = clockScale*t_ESC + clockOffsetS`; use relative origins to avoid floating-point loss on epoch timestamps. Positive offset delays ESC timestamps. ZOH on the Vicon grid can lose fast command updates. The helper warns if ESC updates are faster than Vicon; a higher-fidelity integration using all original ESC timestamps and interpolated rotation is a required future extension for that case. Do not silently use downsampled fast commands to identify a short motor lag. No clock offset is guessed by minimising the same loss used to identify tau. Ground truth clock alignment, drift and transport delay must be considered separately. No interpolation over stale or invalid commands.

## Decision hierarchy

1. Vicon only: report effective force, not motor parameters or physical ceiling.
2. Vicon + adequate synchronized final commands + justified aero force model: fit a collective first-order candidate; compare with frozen baseline in the same observation chain. Individual fits only if excitation/sensitivity gates pass.
3. Add voltage, motor RPM, and calibrated thrust data to model gain variation, nonlinear input map and limits. Treat omitted battery/inflow effects as uncertainty; no maximum observed in a flight is a physical ceiling. No flight/propulsion operating instruction or authorization is supplied.

## New files

- `identify_propulsion.m`: collective/individual fitting, aware and naive observation, optional baseline, conditioning diagnostics, predictions.
- `align_esc_commands.m`: clock mapping, ZOH, age checks and fast-input warning.
- `run_identification_validation.m`: synthetic tests (not executed natively here).
- `validate_identification.py`: executed independent reference.
- `identification_rich.csv` and `identification_common.csv`: synthetic pose, aero truth, motor commands and rotor truth; 200 Hz, 14 s.
- `identification_results.json`: final reference results, including the 30 ms additional guard for attitude filter support.
