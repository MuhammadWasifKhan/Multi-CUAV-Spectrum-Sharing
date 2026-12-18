# Validation and reproducibility

## Independent mathematical checks

The script `validation/check_reuse_independent.py` independently reproduces the case-guided direction rules, reduction-only reference, and joint LP minorants using NumPy and SciPy HiGHS. It checks:

- All 16 ordered combinations of the four SU interference cases.
- One, two, and three simultaneous reciprocal SU pairs, including same-band power accounting, interference and power budget feasibility, aggregate rate floors, and sum-rate improvement relative to their reduction-only references.
- A blocked-transfer fixture that retains a feasible reduction-only solution.
- A comparison of the analytic reduction-only reference against independent HiGHS LP optima for 500 randomized nonnegative leakage matrices with one protected receiver per stream.
- Near-threshold fixed-safe-power and extreme-leakage cases.

Run the independent checks with Python, NumPy, and SciPy installed:

```bash
python validation/check_reuse_independent.py
```

These are constructed mathematical test fixtures, not MATLAB/CVX execution or physical-channel simulation results.

## MATLAB validation

The MATLAB implementation includes assertions for power conservation, individual PU/WU protection, per-C-UAV band budgets, actual-rate acceptance constraints, and the configured power-SCA solver-call budget. At the default four joint SCA iterations, at most five CVX calls are made in each interference-affected power-reallocation invocation, including the optional rate refinement of the independent reduction-only reference. A diagnostic reports the slot seed, drop, and MC index if an unexpected error occurs.

Use the following commands with MATLAB, CVX 2.2, and MOSEK 11.2.8 installed:

```matlab
clear functions;
addpath(genpath(pwd));
cvx_clear;
selftest_IAPR
run_fig05_flight_time('smoke')
```

The self-test includes constructed cases and a physical single-slot feasibility check. Start experiments with `resume=false` when using a different checkpoint namespace or configuration.

## Scope and limitations

The reduction-only reference uses a deterministic per-receiver fractional-knapsack solution for the scheduled leakage model, with a numerical margin on overloaded rows. A CVX rate-refinement candidate is accepted only after feasibility and actual-rate checks; otherwise the analytic reference is retained.

The independent mathematical checks do not establish MATLAB/CVX/MOSEK execution on physical-channel instances, elapsed-time performance, transfer frequency, final trajectories, or wireless simulation gains. These quantities require actual MATLAB simulations. Greedy pair matching and bounded fallback may miss beneficial feasible transfers; complete power reuse and global sum-rate optimality are not guaranteed. The repository does not include fabricated numerical performance results.
