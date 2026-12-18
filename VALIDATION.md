# V5 verification scope

## Completed in preparation environment

- Inspected the supplied V4 MRT ZIP and replaced its Block 6 exhaustive direction-permutation and candidate-by-candidate search with case-directed numerical pair selection, greedy nonoverlapping matching and a bounded joint SCA solve.
- Verified by source comparison that the other six optimization blocks and all eleven individual figure scripts are unchanged. Version/checkpoint directory and the self-test/documentation are updated.
- Independently reproduced the direction rules and joint LP minorants with SciPy HiGHS (`validation/check_reuse_independent.py`). All 16 ordered case-rule checks passed. Constructed fixtures with one, two and three simultaneous reciprocal pairs satisfied power accounting, interference/budget limits, raw aggregate rate floors and a higher sum rate than their reduction-only references; each took six LP calls. The blocked-reuse fixture returned the feasible reduction-only reference with no accepted transfer in five LP calls. These are mathematical test fixtures, not physical-channel simulation results.
- The MATLAB source asserts the default six-call upper bound (up to two comparator calls and four joint calls) and checks actual rate, leakage, budget and conservation constraints. `selftest_IAPR` retains the physical single-slot test and additionally checks the solver-call bound.

## Not verified

MATLAB/CVX/MOSEK are not installed in the preparation environment. The MATLAB code has not been executed here. Actual speed, physical-slot transfer frequency, sum-rate gains and final trajectories remain unverified. The independent LP tests are not a substitute for MATLAB execution. Run `cvx_clear`, `selftest_IAPR`, and `run_fig05_flight_time('smoke')` before full sweeps. The greedy matching and bounded fallback can miss beneficial feasible transfers; full power reuse and global sum-rate optimality are not guaranteed. No numerical wireless performance claims are made.

## V5.1 reduction-reference regression fix

- The V5 run reported `IAPR:ReductionReference` during a physical MC slot. The original assertion does not expose the solver status or residual, so the exact numerical trigger is not known.
- V5.1 replaces the first (retained-power) reference CVX LP with a deterministic per-receiver fractional-knapsack solution. In the actual scheduled model each stream has at most one nonzero leakage row; independent budgets remain satisfied when powers only decrease. This is the same retained-power optimization, up to the numerical margin on overloaded rows. A rate-refinement CVX LP is still attempted; its candidate is accepted only after the original feasibility and actual rate checks. Otherwise the analytic reference is retained. Unexpected CVX implementation exceptions are not suppressed.
- `python validation/check_reuse_independent.py` passed 500 randomized comparisons of this reference against independent HiGHS LP optima, fixed-safe-power and extreme-leakage tests, all 16 case direction tests, one/two/three reciprocal-pair fixtures, and the blocked-reuse fixture. The solver-call ceiling is now five (one reference refinement plus four joint calls). These are independent mathematical tests, not MATLAB or physical-channel results.
- Added MATLAB regression assertions to `iapr_core('test_pair_reuse',...)`, changed version/checkpoint namespace, and added slot seed/drop/MC diagnostic on unexpected errors. No figure driver, numerical default other than version, other AO block, or joint case-guided transfer rules changed. MATLAB/CVX/MOSEK is not installed here; the failing physical slot could not be reproduced because the original error did not print its seed. Start a new run and do not mix V5 and V5.1 checkpoints.
