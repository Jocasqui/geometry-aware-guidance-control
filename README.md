# Geometry-Aware Guidance Control

Geometry-Aware Guidance Control is a research platform for the analysis and design of high-performance drone flight under demanding physical and computational conditions. The framework is intended for scenarios in which performance is shaped not only by speed, agility, and aggressive manoeuvring, but also by actuator limitations, demanding dynamic loads, and the computational constraints of the subsystems used for modelling, guidance, and control.

The central premise of the platform is that geometric reasoning should not be restricted to airframe shape alone. Instead, geometry is distributed across the full guidance-and-control architecture: from the physical structure of the vehicle and its dynamic model, to trajectory construction, reference generation, and control-layer organisation. This enables the study of trajectories as a function of drone structure, whilst also supporting numerically consistent models and control strategies aligned with computationally tractable formulations.

In this sense, the platform is not only a simulation and control environment, but also a global algorithmic framework that can be embedded within optimisation and search procedures. It is therefore suitable both for physics-informed analysis and for higher-level heuristic or optimisation-driven reconfiguration of structural parameters, control layers, or multi-objective performance criteria. In the present research line, this baseline repository precedes the forthcoming integration of a multi-objective optimisation layer.

## Overview

At its current stage, the repository provides an operational baseline architecture for:

- nonlinear drone dynamics
- trim computation
- implicit linearisation
- Simulink-based model execution
- geometry-aware helper functions used by the guidance and orientation logic

This baseline is already sufficiently developed to support the exploration of physically demanding operating regimes and to serve as a stable starting point for future optimisation-oriented extensions.

## Reproducibility & Integration

This project is integrated with MATLAB File Exchange and linked to a public GitHub repository, ensuring reproducibility and structured dissemination.

## How to run the platform

A default execution example is:

```matlab
cfg = make_cfg_min("near");          % or "baseline"
out = run_trim_and_linearize(1,true,6.7,cfg);
```

This command sequence builds a default configuration and executes the current workflow, including the trim, linearisation, and simulation stages required to observe the present behaviour of the platform.

To explore other trajectories, alter dynamic conditions, or analyse particular operating cases, users should inspect and modify the execution script:

```matlab
run_trim_and_linearize.m
```

The basic arguments and configurable parameters are documented there and provide the current entry point for adjusting the route, simulation settings, timing, and configuration structure.

## Repository structure

```text
sim/
  models/             Simulink models
  data_dictionary/    Simulink data dictionary
  sfunctions/         Simulink-related external functions

scripts/
  runs/               Main execution scripts
  setup/              Model setup and parameter construction
  trim/               Trim-related functions
  dynamics/           Nonlinear dynamics functions
  linearization/      Implicit linearisation tools
  guidance/           External helper functions used by guidance/orientation logic
  config/             Configuration helpers
  postprocess/        Optional post-processing utilities
```

## Current role of the platform

The present repository should be understood as a baseline research platform rather than a closed software product. Its purpose is to support the study of high-performance drone dynamics and trajectory behaviour through a geometry-aware and computationally coherent framework.

It is particularly intended for research questions in which physical structure, dynamic response, and control organisation must be analysed together rather than in isolation.

## Citation

If you use this repository in academic work, please cite one of the following references.

**Preferred citation:**

Castiblanco Quintero, J. M., Ignatyev, D., Garcia-Nieto, S., & Zolotas, A. (2026). *Optimising drone airframes for racing and flight dynamics performance*. *The Aeronautical Journal*, 1–45. doi:10.1017/aer.2026.10140

**Related platform paper:**

Castiblanco Quintero, J. M., Garcia-Nieto, S., Simarro, R., & Salcedo, J. V. (2022). *Co-simulation platform for geometric design, trajectory control, and guidance of racing drones*. *International Journal of Micro Air Vehicles*, 14. doi:10.1177/17568293221143785

## Geometry optimisation — experimental integration

The feature branch includes a geometry-to-Simulink evaluator and an adapter for the original ev-MOGA toolbox. See [integration checkpoint and execution gates](docs/geometry_optimisation_v02.md). The branch is not a validated reproduction of the published racing benchmark; MATLAB/Simulink execution is pending.
