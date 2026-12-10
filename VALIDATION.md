# Validation report — V3 donor transfer

## Checks completed in the preparation environment

- Opened and inspected the actual supplied V2 ZIP, including the shared solver and experiment driver.
- All 23 original files remain in the project; 18 are byte-identical, and five are modified (README, shared solver, defaults version identifier, experiment driver, and self-test). All eleven individual simulation drivers remain byte-identical.
- Independently reproduced the new SCA LP's chord constraints, power-transfer equality, donor-rate floors and protection/budget constraints with SciPy HiGHS for a constructed four-stream unit case. This is a mathematical unit check, not execution of MATLAB code or a wireless simulation.
  - Positive case: protected starting powers `[0.15, 0.05, 0.10, 0.30]` W (k licensed, ell licensed, k unlicensed, ell unlicensed). LP solution `[0.15, 0.35, 0.30, 0.10]` W; 0.20 W moved from donor to recipient in the unlicensed band. Donor dual-band throughput increased from 4.5849625 to 6.1699250 Mbps in this constructed example. Both normalized leakage and per-band budgets passed.
  - Negative case: freeze the donor's licensed power and require a positive donation of at least 0.05 W with no interference reduction. HiGHS correctly reported the LP infeasible. No individual donating-band throughput preservation is claimed; the implemented floor is dual-band total throughput.
- Added MATLAB-side tests for candidate directions I–IV, feasible and infeasible positive donation, and a full physical single-slot run checking leakage, budgets and accepted-transfer audit. These MATLAB tests have NOT been executed in this environment.

## Not verified

MATLAB, CVX and MOSEK are not installed here. The MATLAB project has not been compiled or run, and its full simulation outputs, empirical donor-transfer occurrence rate, runtime, sum-rate gain and convergence have not been verified. No new paper result is claimed. The SCA method uses conservative pair selection and may legitimately find no admissible positive transfer. Run `selftest_IAPR` and the smoke test before full simulation; do not publish old V2 results as V3 results.
