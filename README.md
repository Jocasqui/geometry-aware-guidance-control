# geometry-aware-guidance-control

Validated baseline for geometry-aware drone guidance, trim, and linearization before multi-objective genetic optimization.

## Overview

This repository contains the current baseline architecture of a geometry-aware guidance and control framework for high-performance drone trajectory tracking.

At this stage, the project has already reached a coherent and operational structure for:

- nonlinear drone dynamics
- trim computation
- implicit linearization
- Simulink-based model execution
- guidance-related helper functions required by the current control architecture

This version corresponds to the stage completed before integrating the multi-objective genetic algorithm.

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
  linearization/      Implicit linearization tools
  guidance/           External helper functions used by guidance/orientation logic
  config/             Configuration helpers
  postprocess/        Optional postprocessing utilities
