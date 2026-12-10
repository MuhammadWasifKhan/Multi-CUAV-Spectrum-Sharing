# Interference-Aware Joint Resource Optimization for Multi Cognitive UAV Spectrum Sharing Networks

This repository provides the MATLAB implementation of the proposed interference-aware power reallocation (IAPR) scheme for multi-cognitive unmanned aerial vehicle (C-UAV) spectrum sharing networks operating over licensed and unlicensed bands.

## Proposed IAPR Framework

The proposed scheme jointly optimizes C-UAV–SU association, dual-band subchannel allocation, coordinated beamforming, transmit power allocation, and C-UAV trajectories to maximize the average secondary network sum rate while satisfying individual primary user (PU) and Wi-Fi user (WU) interference constraints and independent per-band transmit power budgets.

## Alternating Optimization Framework

The proposed AO framework comprises seven sequential optimization blocks:

1. C-UAV–SU association using the dual-band highest channel gain criterion.
2. Dual-band subchannel allocation using the Hungarian algorithm.
3. MM-based coordinated beamforming.
4. Initial unprotected KKT-based power allocation.
5. Four-case interference evaluation.
6. SCA-based interference-aware power reallocation.
7. SCA-based C-UAV trajectory optimization.

## Four-Case Interference-Aware Power Reallocation

The proposed IAPR mechanism classifies interference conditions into four cases:

- **Case I:** Licensed-band interference violation only.
- **Case II:** Unlicensed-band interference violation only.
- **Case III:** Interference violations in both bands.
- **Case IV:** No interference violation in either band.

Based on the identified interference conditions, the proposed scheme exploits opposite-band power reallocation among different SUs associated with the same C-UAV to compensate for interference-induced rate losses without compromising the aggregate dual-band rate of the SU from which power is reallocated.

The SCA-based power optimization incorporates individual PU and WU interference constraints and independent per-band transmit power budgets. Candidate reallocations are accepted only when the prescribed feasibility and rate improvement conditions are satisfied. If no acceptable reallocation is obtained, the protected power allocation is retained.

## Software Requirements

- MATLAB
- CVX 2.2
- MOSEK 11.2.8

## Repository Structure

```text
Multi-CUAV-Spectrum-Sharing/
├── functions/
├── simulation_scripts/
├── figures/
├── results/
├── iapr_run_experiment.m
├── run_all_IAPR_figures.m
├── selftest_IAPR.m
├── README.md
├── VALIDATION.md
└── .gitignore
```

## Running the Simulations

Download or clone the repository and set the MATLAB current folder to the project root.

### MATLAB Initialization

```matlab
clear functions;
addpath(genpath(pwd));
```

### Self-Test

```matlab
selftest_IAPR
```

### Preliminary Test

```matlab
run_fig01_number_wus('smoke')
```

### Full Simulation

Run a full simulation with 200 Monte Carlo realizations and 10 independent network deployments:

```matlab
cfg = struct();
cfg.MC = 200;
cfg.NDrops = 10;
cfg.resume = false;

run_fig01_number_wus(cfg)
```

### Faster Simulation

For preliminary performance evaluation with reduced computational time, use 5 Monte Carlo realizations and 1 network deployment:

```matlab
cfg = struct();
cfg.MC = 5;
cfg.NDrops = 1;
cfg.resume = false;

run_fig01_number_wus(cfg)
```

### Resume an Interrupted Simulation

To resume an interrupted simulation, retain the numerical settings of the original simulation and enable the resume option:

```matlab
cfg.resume = true;

run_fig01_number_wus(cfg)
```

### Run All Simulation Studies

To execute all nine simulation studies:

```matlab
cfg = struct();
cfg.MC = 200;
cfg.NDrops = 10;
cfg.resume = false;

run_all_IAPR_figures(cfg)
```

The full simulation configuration may require substantial computational time.

## Simulation Studies

| MATLAB Simulation Script | Simulation Study |
|---|---|
| `run_fig01_number_wus.m` | Impact of the number of WUs |
| `run_fig02_unlicensed_power.m` | Impact of maximum unlicensed-band transmit power |
| `run_fig03_pbs_power.m` | Impact of PBS transmit power |
| `run_fig04_unlicensed_leakage.m` | Impact of unlicensed-band interference leakage tolerance |
| `run_fig05_flight_time.m` | Impact of C-UAV flight time |
| `run_fig06_number_uavs.m` | Impact of the number of C-UAVs |
| `run_fig07_ao_convergence.m` | Convergence of the proposed AO-based algorithm |
| `run_fig09_imperfect_csi.m` | Impact of imperfect channel state information |
| `run_fig11_uav_altitude.m` | Impact of C-UAV altitude |

Default system parameters are specified in `functions/iapr_defaults.m`.

The AO convergence study uses a dedicated trajectory optimization procedure, with one trajectory optimization run per independent network deployment.

## Simulation Results and Reproducibility

Simulation outputs and checkpoints are stored in `results/V3_DONOR_TRANSFER`. Generated figures are stored in the designated figures directory.

Existing checkpoints must correspond to the same algorithm configuration and simulation parameters. Checkpoints from earlier algorithm implementations should not be reused.

Under imperfect CSI, interference protection constraints are imposed using estimated channels, while actual interference leakage is evaluated using the true channels.

This repository contains the implementation of the proposed IAPR scheme. See `VALIDATION.md` for the scope of software validation. Numerical results should be verified through MATLAB/CVX/MOSEK execution.

## Authors

- Muhammad W. Khan
- Van-Linh Nguyen
- Ren-Hung Hwang
- Keshav Singh
- Chang Liu
