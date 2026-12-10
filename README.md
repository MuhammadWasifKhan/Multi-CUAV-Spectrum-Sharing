# IAPR V3 — explicit donor-to-affected-SU power reallocation

Complete modification of the supplied V2 dual-band HCG MATLAB project. The nine retained original proposed-IAPR experiment drivers, channel models, seeds, beamforming, association, scheduling, trajectory solver and physical settings are retained. This is a new algorithm; do not reuse previous results or checkpoints. MATLAB/CVX/MOSEK execution is required before using numerical results in a manuscript.

## Seven-block AO

1. Dual-band normalized highest-channel-gain C-UAV–SU association.
2. Hungarian subchannel allocation on both bands.
3. Unprotected coordinated MM beamforming.
4. Unprotected KKT initial power allocation, independent per-band budgets.
5. Four-case interference evaluation only.
6. Protected SCA and four-case-guided explicit donor transfer SCA (described below).
7. Original joint horizontal trajectory SCA-CVX; common altitude fixed for each run.

## New Block 6

- In a violating slot the first SCA solve obtains a feasible protected power point, initially fixing nonoffending powers and capping offending powers at KKT values. A numerical retry relaxes the fixed nonoffending powers but keeps raw caps. This is an explicit protected reference phase **within** Block 6, not a separate AO block.
- Case I: affected SU k has a licensed violation; seek its own scheduled unlicensed stream and a distinct same-UAV unlicensed donor ell. Case II reverses bands. Case III considers both directions. Case IV triggers no donation for that user; a fully nonviolating slot runs ordinary protected sum-rate SCA.
- For each attempted pair, on the same UAV and opposite band, `p_k_new - p_k_old = p_ell_old - p_ell_new = delta >= 0`. Other powers on that UAV/band are fixed. Powers in other groups may be jointly optimized, subject to the existing independent budgets, to preserve donor throughput (e.g., donor's other band or changed inter-UAV interference). Previously accepted transfer streams are fixed and their donor and recipient rate floors are carried forward.
- Donor throughput means **total licensed + unlicensed rate**, not the donor's individual donating-band rate. Its floor is the maximum of the original raw KKT total rate and its total rate immediately before the transfer. An inner SCA lower bound enforces the floor in CVX. Exact rates are checked afterward. This is intentionally stricter than using the protected reference alone.
- Every candidate enforces each PU and WU limit and the independent UAV/band budgets. Accept only positive equal-watt transfers with donor power reduced below KKT, affected source power reduced from KKT, actual recipient rate gain and nondecreasing actual network sum rate relative to the protected incumbent. A nonoffending recipient must also improve over raw KKT. In Case III a previously offending recipient can increase relative to its protected allocation while remaining below its raw KKT power. Such a transfer is counted only when rate actually improves.
- Each remaining SCA iteration attempts one ranked candidate (default: 4 total iterations including the first protected solve, excluding one possible numerical retry). This is a sequential, conservative local algorithm, not an exhaustive/global pairing optimizer. A feasible positive transfer is not guaranteed: the donor-rate floor, leakage limits, scheduling or power headroom can prevent it. When none succeeds, retain the protected incumbent. No cross-band or cross-UAV physical watt transfer.
- Under imperfect CSI the optimization constraints apply to estimated channels. Actual leakage is evaluated using the original true-channel procedure; robust true-channel guarantees are not claimed.

## New diagnostics

`diag.caseStats.donorAudit` columns: UAV, affected/recipient k, donor ell, violation band (1 licensed / 2 unlicensed), donation band, transferred W, raw donor W, pre-transfer donor W, post-transfer donor W, raw recipient W, pre-transfer recipient W, post-transfer recipient W, raw donor total Mbps, pre-transfer donor total Mbps, post-transfer donor total Mbps, recipient opposite-band gain Mbps. The audit records accepted events, not hypothetical candidates. Final accepted donor rate floors are rechecked. `transferLog` columns: UAV,k,ell,source band,target band,actual transferred W,recovered Mbps. Recovery is capped by source loss and measured recipient gain, not unrelated KKT power changes. `transferWatts` sums only accepted donor transfers. Sweep CSVs also report accepted transfers, donor loss and recovered rate per slot. A zero transfer count is a legitimate outcome, not evidence of successful compensation.

## Run in MATLAB

Requirements: MATLAB, CVX 2.2, MOSEK 11.2.8 (existing saved solver preference). Extract into a clean directory and set MATLAB Current Folder to `IAPR_Final_Paper`.

```matlab
clear functions;
addpath(genpath(pwd));
selftest_IAPR
run_fig01_number_wus('smoke')
```

The self-test first checks deterministic positive/negative donor-transfer LP cases and all four candidate directions, then checks a real model slot. The constructed tests are unit tests, not paper performance results. Run both commands on your MATLAB system before full sweeps. For full runs:

```matlab
cfg = struct('MC',20,'NDrops',10,'resume',false);
run_fig01_number_wus(cfg)
% Restart later with the same numerical settings:
cfg.resume = true;
run_fig01_number_wus(cfg)
% Or all studies (full, potentially expensive):
% run_all_IAPR_figures(cfg)
```

Results/checkpoints are isolated in `results/V3_DONOR_TRANSFER`. Resume flag is excluded from signature so switching false to true works. Do not import old V2 checkpoints. All sweep values below are **exactly those of the uploaded ZIP**, not later manuscript plotting arrays.

| Driver | Original sweep |
|---|---|
| run_fig01_number_wus | M=2:8 |
| run_fig02_unlicensed_power | 1:7 W |
| run_fig03_pbs_power | 0.5:1:6.5 W |
| run_fig04_unlicensed_leakage | -110:10:-50 dBm |
| run_fig05_flight_time | 200:50:500 s |
| run_fig06_number_uavs | U=2:8 |
| run_fig07_ao_convergence | 0:AO_traj_iter (default 5; one trajectory per drop) |
| run_fig09_imperfect_csi | 0:0.1:0.5 |
| run_fig11_uav_altitude | 60:20:200 m |

No baseline algorithms or comparison curves are invented; the supplied project contains only proposed-IAPR simulation drivers. Default parameters remain in `functions/iapr_defaults.m`. See `VALIDATION.md` for the scope of checks performed outside MATLAB. All paper curves must be regenerated after this change.
