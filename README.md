# IAPR V5.1 — case-guided joint power reuse with direct MRT

Based on the supplied V4 MRT project. Only the Block 6 reallocation search/optimization policy changes; the six other blocks, numerical defaults and eleven figure drivers are retained. All associated pairs are evaluated numerically, not with separate CVX problems. This is a bounded, heuristic case-guided selection algorithm, not an exhaustive or globally optimal pairing solver.

## Seven blocks

1. Dual-band normalized highest-channel-gain C-UAV–SU association.
2. Hungarian subchannel assignment in each band.
3. Direct unprotected MRT beamforming (both bands), using the normalized desired channel.
4. Original unprotected KKT water-filling with separate UAV/band budgets.
5. Four-case interference evaluation only; no power change.
6. Case-guided joint raw-KKT power reuse and simultaneous PU/WU protection (below).
7. Original joint horizontal trajectory SCA-CVX.

## New Block 6: case-driven direction selection

For each unordered pair of SUs associated with the same C-UAV, use the Step-5 licensed/unlicensed violation flags (I = high/safe, II = safe/high, III = high/high, IV = safe/safe). Examine each common scheduled band once:

- Exactly one offending stream: direction from that stream to the nonoffending peer.
- Both streams offending: choose from the higher normalized leakage-cost stream to the lower-cost stream. The cost weights leakage by the overload of the protected receivers; equal-cost ties use the marginal desired rate. An exact tie produces no direction.
- Neither stream offending: no primary transfer. If the other band has a primary transfer, an optional reverse direction in this safe band can compensate its source's rate loss. IV–IV has no interference-driven move.
- An unscheduled stream, zero source power, or no receiving power headroom rules out a direction.

Examples: I–II selects licensed k→ell and unlicensed ell→k; I–IV selects licensed k→ell and optionally unlicensed ell→k; III–IV selects both bands from the Case III user to the Case IV user. I–III first directs the unlicensed move from the Case III user to the Case I user; the common offending licensed band is decided by the leakage/rate rule. The remaining case combinations follow the same band-wise rule. Receiving power on a safe stream is not automatically feasible: all interference constraints must still pass.

For every directed move, the decrease in source power covers the increase at the target, with residual discard allowed only from an originally offending source. A safe source can contribute only in an opposite-band reciprocal move and its decrease equals the target increase. Power accounting always uses raw KKT values; power never moves across bands or C-UAVs.

The algorithm ranks the resulting one-plan-per-pair candidates using transferable power, target marginal rate and normalized leakage relief. Greedy nonoverlapping user matching selects compatible pairs (each SU participates in at most one selected pair per Block 6). It evaluates all pairs but does not solve a separate CVX problem for each. Selected pairs across all C-UAVs are optimized in a joint SCA-CVX model. All PU/WU limits, per-C-UAV band budgets, individual powers, direct transfer accounting and rate guarantees remain in the joint LP. Each receiver must retain its raw aggregate dual-band rate; all participating SUs must retain at least their reduction-only comparator rates. Both users in a reciprocal exchange retain their raw aggregate rates. A one-way affected source can still experience unavoidable raw-rate loss. The network sum rate and retained power must not decrease relative to the independent reduction-only reference.

First maximize retained power, then refine the unweighted sum rate on the same joint plan. Accept all transfers atomically only after joint refinement and exact checks; no later transfer can overwrite them during the same Block 6 invocation. If the first plan fails, a bounded retry at the reference expansion point may be used, followed by a batch without optional safe-band compensation and then the strongest primary direction if the budget permits. If these attempts fail, retain the independent feasible reduction-only comparator. This does not prove that no other pairing is feasible or optimal. A wholly nonviolating slot retains the original protected SCA without explicit transfers. Under imperfect CSI, protection is enforced on the estimated channels and actual leakage is evaluated separately.

### Solver workload

With `IAPR_POWER_SCA_ITERS=4`, at most **five** Step-6 CVX calls are made per invocation: one optional rate-refinement LP for the independent reduction-only comparator and up to four for the joint plan, retries, fallbacks and rate refinement combined. No CVX call occurs in pair selection. In a wholly nonviolating slot, at most four calls are needed. This is a code-level bound, not a measured elapsed-time improvement; repeated trajectory/communication AO still invokes Block 6 many times. The comparator is never applied as a protection stage before transfer accounting. The existing LP minorant construction and exact feasibility checks remain unchanged.

### V5.1 reference-solver fix

Each scheduled stream contributes leakage to a single PU/WU row. With the raw KKT power as an upper bound, the per-UAV/band budgets cannot increase. The reduction-only maximum retained-power reference is therefore computed directly by retaining powers in ascending normalized leakage-per-watt order within each overloaded row (fractional knapsack). Nonoffending powers are unchanged. A tiny margin on overloaded rows handles roundoff. A subsequent CVX rate refinement is accepted only if feasible and nondecreasing; if the solver reports failure or its candidate fails checks, retain the analytic reference. Unexpected implementation exceptions still stop execution. The joint case-guided transfer optimization continues to use raw KKT accounting and its original rate and protection constraints. The previous V5 checkpoint is not compatible; new results are isolated.

## Run in MATLAB

Requires MATLAB, CVX 2.2, MOSEK 11.2.8 (as in the original project). Extract to a clean directory. Set Current Folder to `IAPR_Final_Paper`.

```matlab
clear functions;
addpath(genpath(pwd));
selftest_IAPR
```

The self-test checks constructed LP cases, all 16 case combinations and the solver-call ceiling, a reciprocal exchange, a blocked transfer and a physical single-slot feasibility test. It prints actual rates, transferred watts, residual discard, the reduction-only reference and an audit table. A physical slot may legitimately find no transfer. Next:

```matlab
run_fig05_flight_time('smoke')
```

For a faster but multi-point run and a full run respectively:

```matlab
cfg = struct('MC',5,'NDrops',1,'resume',false);
run_fig05_flight_time(cfg)

% Full (set to desired paper settings; source ZIP default MC=20)
cfg = struct('MC',200,'NDrops',10,'resume',false);
% run_fig05_flight_time(cfg)
% Resume the same run after interruption:
% cfg.resume=true;
% run_fig05_flight_time(cfg)
% All eleven experiments: run_all_IAPR_figures(cfg)
```

The smoke run evaluates the first x-value and one trajectory AO round with one MC/drop; full sweeps still require repeated trajectory/slot optimization, but pair selection no longer calls CVX. Use `selftest_IAPR` first. Existing numerical settings and sweep grids of the supplied ZIP are unchanged (including MC=20 default, which can be overridden). Results, checkpoints and plots are isolated under `results/V51_CASE_GUIDED_MRT`; do not reuse V3 or V4 checkpoints or numerical results. Checkpoints are saved per completed drop/x-value, not every slot.

| Driver | Sweep from supplied ZIP |
|---|---|
| run_fig01_number_wus | M=2:8 |
| run_fig02_unlicensed_power | 1:7 W |
| run_fig03_pbs_power | 0.5:1:6.5 W |
| run_fig04_unlicensed_leakage | -110:10:-50 dBm |
| run_fig05_flight_time | 200:50:500 s |
| run_fig06_number_uavs | U=2:8 |
| run_fig07_ao_convergence | 0:AO_traj_iter |
| run_fig08_trajectories | U=3, one drop |
| run_fig09_imperfect_csi | 0:0.1:0.5 |
| run_fig10_number_pus | J=2:8 |
| run_fig11_uav_altitude | 60:20:200 m |

## Diagnostics

The sweep CSVs report average sum rate, violation fraction, eligible case pairs (legacy PairPatterns column), reallocated watts, accepted transfers, mutual pairs, recovered rate, discarded watts, reduction-only discarded watts and gain over the reduction-only comparator. The comparator/gain metrics are evaluated on the fixed resources and estimated channels of the accepted AO slot, not on an independently trajectory-optimized baseline; under imperfect CSI these gains are estimated-channel gains. The legacy internal `donorLossMbps` field now means raw aggregate rate loss among transfer sources, including unavoidable one-way protection loss; CSV name is `SourceRawRateLoss_Mbps_perSlot`. `pairCaseCounts` reports all ordered associated-user pairs; the number of numerically eligible case-directed pairs may differ.

`diag.caseStats.reuseAudit` columns:

1. C-UAV index
2. source SU
3. target SU
4. band (1 licensed, 2 unlicensed)
5. source raw watts
6. source final watts
7. target raw watts
8. target final watts
9. reused watts
10. residual discarded source watts
11. source raw aggregate Mbps
12. target raw aggregate Mbps
13. source final aggregate Mbps
14. target final aggregate Mbps
15. source originally offending flag
16. reciprocal exchange flag
17. target raw stream Mbps
18. target final stream Mbps

`donorAudit` is retained as a compatibility alias but its columns now have the same 18-column layout above. `transferLog` columns: UAV, source SU, target SU, source band, target band, reused W, recovered Mbps. Recovery is capped by actual opposite-band rate loss and receiving stream gain; it does not count unused watts. `reductionOnlyPower` is an independent reference, not a transfer starting point. `mutualPairCount` counts complete reciprocal pairs, not directed transfers. In wholly nonviolating slots there is no explicit transfer; ordinary sum-rate SCA can change total power, so discard metrics there describe raw-to-final net change only. Convergence and trajectory-only experiments do not collect slot transfer metrics.

See VALIDATION.md for what was independently checked and what requires MATLAB execution. The package contains no invented comparison curves or performance results.
