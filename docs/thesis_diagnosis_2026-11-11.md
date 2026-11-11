# Diagnosis replays 2026-11-11: corridor (C), side gap (D), S4 (E)

Unattended run on 2026-11-11, with the owner asleep. All three parts are **replay-only**: existing drives, derived /scan only, and SLAM Toolbox replays as in the reports (`drift_replay.sh`, bag play `--clock 100`, `paired/slam_params_mu1.yaml` unless stated). No new sim drives. Node, YOLO, gate, pairing and thresholds are unchanged. Parts A and B (live node steps 3 and 4) are in `docs/thesis_live_node_2026-11-07.md`, section 2026-11-11.

## Summary

All 240 replays are valid (C2 80, C3 40, D 40, E 80): 0 quarantined, 0 skipped. All parts ran before the 10:00 limit.

| part | question | key number | verdict |
|---|---|---|---|
| C | Does the lead-car harm depend on the corridor's along-track constraint? | Posts: harm +0.321 → +0.031 m RMS (−90 %, 20 / 20). Along-track returns removed: +0.321 → +3.613 m (20 / 20). | **supported** |
| C1 | …because the SUV is the strongest along-track feature by return count? | End walls in range (median 32–35 returns vs 7 SUV). SUV share ≤ 0.5 in every processed scan. | **not supported** |
| D | Is the ego-0.8 YOLO shortfall the cameras' side gap? | Recovery kept 0.873 / 0.820 → 1.010 / 0.979 (S1 / S2). YOLO+gap − ORACLE-B ≈ 0 (W p 0.43 / 0.25). | **supported** |
| D | …because ego 0.8 has more side-gap exposure? | Processed scans with side-gap SUV returns: 11.9 % (ego 0.8) vs 11.0 % (0.5) vs 8.9 % (0.3) | **inconclusive** |
| E | Is S4 harmless because the SUV moves far (0.32 m) between processed scans? | E2 (S2 at 0.32 m): harm halves, +0.058 → +0.029 m, still 20 / 20 positive. E1 (S4 at 0.16 m) collapses SLAM without the SUV (NO-SUV 0.715 m). | **inconclusive** |

## Method and checks (all parts)

- **Scoring:** `loc_score.py` exactly as in the speed / lead-car reports (start-pose aligned, scored until ego stop + 5 s). Lead car uses `GHOST_LANE -1.1 -0.5`.
- **Statistics:** paired by seed, differences rounded to 1e-6. Reported per comparison: mean difference with 95 % t-CI, median, seeds higher / lower, paired t, and exact two-sided Wilcoxon (zero differences dropped). At n = 20 with no ties the smallest Wilcoxon p is 1.9e-06.
- **Recovery kept:** (RAW − X) / (RAW − ORACLE-B) of the means, with a 95 % range from 10 000 seed bootstraps (rng 0).
- **Replay validity (every replay):** scans received = /scan messages in the derived bag, and 0 SLAM warnings / errors.
  - Watchdog 360 s (3 × a 120 s replay); on timeout the process group is killed.
  - A failed replay is quarantined (`<run>/quarantine/`) and redone once; after 2 failures it is skipped.
- **Runner:** `scripts/diag_replay_batch.sh` (commit 6a16773) under `~/thesis_data/diagnosis_2026-11-11/run_CDE.sh`. Replays run strictly one after another (one ROS domain). No part starts after 10:00 Berlin.
- **Analysis:** `scripts/diag_analyze.py <c1|c2|c3|d|e>` (commit ce2c88d). Its output is saved as `~/thesis_data/diagnosis_2026-11-11/<part>_table.md`.
- **Data sets:**
  - Lead car (`~/thesis_data/leadcar/run`, SUV ahead in the same direction) and REF head-on (`~/thesis_data/cam2x120/run`), seeds 1–20 each, with paired NO-SUV drives.
  - Speed scenarios S1–S4 (`~/thesis_data/speed/run`; NO-SUV pairs `nosuv_e08` for S1 / S2 and `nosuv_e03` for S3 / S4).
- **Labels:** every finding is marked VERIFIED (the replays passed the checks and the number comes from the analysis output) or NOT VERIFIED (an interpretation the data does not test directly).

## Run log

| part | replays | valid | quarantined / redone | skipped | time (Berlin) |
|---|---|---|---|---|---|
| C1 | 0 (descriptive) | — | — | — | 01:48:00–01:48:20 |
| C2 | 80 | 80 | 0 | 0 | 01:48–03:31 |
| C3 | 40 | 40 | 0 | 0 | 03:31–04:21 |
| D | 40 | 40 | 0 | 0 | 04:21–05:06 |
| E | 80 | 80 | 0 | 0 | 05:06–06:44 |

Disk at the start: 42 GB free (no deletions needed).

## Part C — corridor test

**Hypothesis.** The lead-car harm (RAW − NO-SUV +0.32 m RMS, n = 20) comes from the corridor's weak along-track constraint. The side walls fix y and heading but not x. Along x the only static references are the end walls (inner faces at x = ±10.0) and the ±x faces of the four parked boxes (0.6 × 0.3 m). A SUV moving ahead in the same direction then wins the along-track match, and SLAM is pulled along with it.

### C1 — descriptive (no replays)

- **Scans counted:** every SLAM-processed scan (the /pose stamps of the RAW replay), seeds 1–20.
- **Returns counted:** within SLAM's 10 m range, placed in the world with the true pose, in three groups:
  - end walls (|x| ≥ 9.95)
  - box x-faces (within 0.05 m of x = cx ± 0.3, |y − cy| ≤ 0.15)
  - SUV returns (ORACLE-B truth)
- **SUV share** = SUV / (SUV + end walls + box x-faces), per scan.
- **Phases:**
  - cruise: before the first driver's stop trigger
  - closing: until both cars are at rest
  - parked: neither drive set has processed scans in a parked phase, because SLAM processes nothing while the ego stands still

| scenario | phase | processed scans | median returns: end walls | box x-faces | SUV | median SUV share | mean SUV share | scans with SUV share > 0.5 |
|---|---|---|---|---|---|---|---|---|
| LEAD | cruise | 1953 | 32 | 17 | 7 | 0.11 | 0.12 | 0 (0 %) |
| LEAD | closing | 297 | 53 | 21 | 7 | 0.10 | 0.10 | 0 (0 %) |
| LEAD | all | 2250 | 35 | 17 | 7 | 0.11 | 0.11 | 0 (0 %) |
| REF | cruise | 2277 | 39 | 17 | 2 | 0.03 | 0.06 | 0 (0 %) |
| REF | closing | 163 | 106 | 18 | 0 | 0.00 | 0.00 | 0 (0 %) |
| REF | all | 2440 | 41 | 18 | 2 | 0.03 | 0.05 | 0 (0 %) |

- VERIFIED: in a typical processed scan the end walls are within range and give more along-track returns than the SUV. The median is 32–35 end-wall returns against 7 SUV returns.
- VERIFIED: in the lead car the SUV's share of the along-track returns is about 3.5 × that in REF (median 0.11 vs 0.03). The SUV's share never exceeds 0.5 in any processed scan.
- So by return counts, the SUV is never the strongest along-track feature. "The end walls are out of range" is false.

### C2 — synthetic posts (80 replays)

- **Bag:** `scripts/diag_make_bag.py <run> posts <seed>` (commit 6a16773).
- **Posts:** 0.2 × 0.2 m, on the inner face of both side walls (y ∈ [1.45, 1.65] and [−1.65, −1.45]), centred every 2.0 m at x = −9, −7, …, 9 (20 posts).
- **Ray-cast:** from the true laser pose of every scan. A post hit gets range + N(0, 0.02) noise (rng seeded with the drive seed). New range = min(recorded range, post range), so the SUV, walls and boxes still occlude the posts.
- About 33 000–35 000 returns change per drive (e.g. lead car s1: 33 466 of 480 scans).
- Two posts stand inside parked boxes ((3, 1.5) and (7, −1.5)) and are mostly hidden. They were kept, so the positions stay regular (decision logged below).
- Replays: RAW (SUV drive) and NO-SUV for lead car and REF, seeds 1–20.

Harm = RAW − NO-SUV, paired by seed:

| comparison | metric | mean diff [95 % CI] | median | higher / lower | t p | Wilcoxon p |
|---|---|---|---|---|---|---|
| LEAD: harm without posts | SLAM RMS m | +0.3208 [+0.2385, +0.4031] | +0.2283 | 20 / 0 | 1.25e-07 | 1.91e-06 |
| LEAD: harm with posts | SLAM RMS m | +0.0308 [+0.0089, +0.0528] | +0.0178 | 13 / 7 | 0.0084 | 0.0296 |
| LEAD: harm posts − harm without | SLAM RMS m | −0.2900 [−0.3527, −0.2273] | −0.2192 | 0 / 20 | 8.83e-09 | 1.91e-06 |
| LEAD: harm without posts | along-track final m | −0.5405 [−0.6570, −0.4240] | −0.4152 | 0 / 20 | 8.43e-09 | 1.91e-06 |
| LEAD: harm with posts | along-track final m | −0.2339 [−0.2703, −0.1975] | −0.2053 | 0 / 20 | 3.68e-11 | 1.91e-06 |
| LEAD: harm posts − harm without | along-track final m | +0.3066 [+0.2216, +0.3915] | +0.2200 | 20 / 0 | 3.89e-07 | 1.91e-06 |
| REF: harm without posts | SLAM RMS m | +0.0345 [+0.0130, +0.0560] | +0.0456 | 16 / 4 | 0.0033 | 0.0094 |
| REF: harm with posts | SLAM RMS m | +0.0344 [+0.0257, +0.0431] | +0.0393 | 19 / 1 | 9.71e-08 | 3.62e-05 |
| REF: harm posts − harm without | SLAM RMS m | −0.0001 [−0.0194, +0.0191] | −0.0110 | 8 / 12 | 0.9890 | 0.6477 |
| REF: harm without posts | along-track final m | +0.1255 [+0.1054, +0.1457] | +0.1350 | 20 / 0 | 6.36e-11 | 1.91e-06 |
| REF: harm with posts | along-track final m | +0.0633 [+0.0522, +0.0744] | +0.0650 | 20 / 0 | 2.77e-10 | 1.91e-06 |
| REF: harm posts − harm without | along-track final m | −0.0622 [−0.0799, −0.0445] | −0.0601 | 1 / 19 | 5.50e-07 | 9.54e-06 |

Mean SLAM RMS (m):

| | RAW | NO-SUV |
|---|---|---|
| LEAD, without posts | 0.3842 | 0.0634 |
| LEAD, with posts | 0.1095 | 0.0786 |
| REF, without posts | 0.1061 | 0.0716 |
| REF, with posts | 0.1225 | 0.0882 |

Findings:

- VERIFIED: with the posts the lead-car harm shrinks by 90 % (+0.321 → +0.031 m RMS, lower on 20 / 20 seeds). The along-track push (SLAM behind the truth) halves (−0.54 → −0.23 m). A small harm remains (+0.031 m, CI excludes 0).
- VERIFIED: REF's RMS harm does not change (+0.035 → +0.034 m, Wilcoxon p 0.65). Its along-track push halves (+0.126 → +0.063 m).
- VERIFIED: the posts themselves raise the NO-SUV error. Lead car 0.063 → 0.079 m and REF 0.072 → 0.088 m.
  - NOT VERIFIED: the cause is probably the 2.0 m periodicity (a match ambiguous by one post spacing) and/or the 0.02 m noise.
- Lead-car harm with posts (+0.031 m) is now close to REF's (+0.034 m). The extra lead-car harm (+0.29 m) is gone once the scene has strong static along-track features.
- **Caveat:** the posts are synthetic, perfect geometry (exact positions, ideal ray-cast, Gaussian noise only, no intensity / mixed pixels). C2 shows what *would* happen with along-track features. It is not a model of a real corridor.

### C3 — along-track returns removed (lead car, 40 replays)

- **Bag:** `diag_make_bag.py <run> noaxial <seed>`. End-wall returns (|world x| ≥ 9.95) and the box ±x-face returns are set to inf (about 36 000 returns per drive).
- Replays: RAW and NO-SUV, seeds 1–20.

| comparison | metric | mean diff [95 % CI] | median | higher / lower | t p | Wilcoxon p |
|---|---|---|---|---|---|---|
| LEAD: harm with along-track returns | SLAM RMS m | +0.3208 [+0.2385, +0.4031] | +0.2283 | 20 / 0 | 1.25e-07 | 1.91e-06 |
| LEAD: harm without along-track returns | SLAM RMS m | +3.6134 [+2.6851, +4.5416] | +2.6258 | 20 / 0 | 1.28e-07 | 1.91e-06 |
| LEAD: harm noaxial − harm with | SLAM RMS m | +3.2926 [+2.4417, +4.1434] | +2.3812 | 20 / 0 | 1.39e-07 | 1.91e-06 |
| LEAD: harm with along-track returns | along-track final m | −0.5405 [−0.6570, −0.4240] | −0.4152 | 0 / 20 | 8.43e-09 | 1.91e-06 |
| LEAD: harm without along-track returns | along-track final m | −5.4786 [−6.8873, −4.0699] | −4.0227 | 0 / 20 | 1.29e-07 | 1.91e-06 |
| LEAD: harm noaxial − harm with | along-track final m | −4.9381 [−6.2388, −3.6375] | −3.6273 | 0 / 20 | 1.85e-07 | 1.91e-06 |

Mean SLAM RMS (m):

| | RAW | NO-SUV |
|---|---|---|
| with along-track returns | 0.3842 | 0.0634 |
| without along-track returns | 4.0561 | 0.4428 |

Findings:

- VERIFIED: without the static along-track references the lead-car harm grows about 11-fold (+0.32 → +3.61 m RMS, 20 / 20). The final along-track error RAW − NO-SUV reaches −5.5 m: SLAM is carried along with the SUV.
- VERIFIED: without the SUV, removing these returns already raises the RMS from 0.063 to 0.443 m. The corridor is then degenerate along x, and only odometry and the remaining returns constrain it.
- **Caveat:** C3 removes the static anchors entirely, which is an extreme. The 4 m scale is not a prediction for any real scene.

### Verdict, Part C

| hypothesis | evidence | verdict |
|---|---|---|
| The lead-car harm depends on how strongly the static scene constrains the along-track direction | C2: strong static along-track features remove 90 % of the harm. C3: removing them multiplies it about 11-fold. Both as predicted, 20 / 20 seeds. | **supported** |
| The stronger form: static along-track features are missing or out of range, so the SUV is the strongest along-track feature by return count | C1: end walls in range with about 5 × the SUV's returns. SUV share ≤ 0.5 in every processed scan. | **not supported** |

- Taken together, the matcher's along-track lock depends on more than return counts. The end-wall returns are many, but they sit on one flat face far ahead or behind (NOT VERIFIED interpretation). The SUV's box returns are fewer but nearer and with corners.
- Mechanism tested here: scene along-track constraint, VERIFIED by manipulation. The weighting inside the matcher was not examined.

## Part D — side gap at ego 0.8

**Hypothesis.** At ego 0.8 m/s (S1, S2), YOLO-2x120 keeps only 82–87 % of ORACLE-B's recovery. At ego ≤ 0.5 the speed report 2026-11-02 found YOLO − ORACLE-B not separable from 0 (S3, S4, REF). The hypothesis is that the shortfall comes from SUV returns in the side gap: the 2 × 60° of azimuth on each side that neither 120° camera sees (front yaw 0, rear yaw π, each ±60°). While the SUV passes alongside, those returns reach SLAM unmasked.

**Setup.**

- **Mask:** `scripts/diag_gap_masks.py <drive>` (commit 7c89743) writes `extract/masks_yolo_gap.npz`:
  - yolo_gap = YOLO-2x120 mask OR (ORACLE-B truth AND outside both cameras' views)
  - "in view" means x_c > 0 and |atan2(y_c, x_c)| ≤ 60°, with the camera extrinsics as in `cam_yolo_masks.py`
  - so the side gap gets perfect removal, and everything inside the views keeps the real YOLO mask
- **Bag:** `drift_make_bags.py --masks … yolo_gap`. Replays S1 and S2, seeds 1–20, thesis SLAM configuration.
- RAW, YOLO-2x120 and ORACLE-B are the existing replays of the speed report.

| comparison | metric | mean diff [95 % CI] | median | higher / lower | t p | Wilcoxon p |
|---|---|---|---|---|---|---|
| S1: YOLO+gap − ORACLE-B | SLAM RMS m | −0.0005 [−0.0029, +0.0018] | −0.0003 | 6 / 10 | 0.6323 | 0.4332 |
| S1: YOLO − ORACLE-B | SLAM RMS m | +0.0067 [+0.0038, +0.0097] | +0.0061 | 19 / 1 | 1.39e-04 | 9.54e-06 |
| S1: YOLO+gap − YOLO | SLAM RMS m | −0.0073 [−0.0102, −0.0044] | −0.0075 | 2 / 18 | 5.02e-05 | 1.68e-04 |
| S2: YOLO+gap − ORACLE-B | SLAM RMS m | +0.0012 [−0.0006, +0.0031] | +0.0000 | 6 / 2 | 0.1774 | 0.2500 |
| S2: YOLO − ORACLE-B | SLAM RMS m | +0.0109 [+0.0063, +0.0154] | +0.0116 | 19 / 1 | 8.33e-05 | 3.62e-05 |
| S2: YOLO+gap − YOLO | SLAM RMS m | −0.0096 [−0.0143, −0.0049] | −0.0108 | 3 / 17 | 4.16e-04 | 5.86e-04 |

(S1: 4 seeds with zero difference; S2: 12 seeds with zero difference, i.e. identical SLAM RMS to 1e-6.)

| setting | mean RMS RAW | YOLO-2x120 | YOLO+gap | ORACLE-B | recovery kept YOLO [95 %] | recovery kept YOLO+gap [95 %] |
|---|---|---|---|---|---|---|
| S1 (ego 0.8, SUV 0.3) | 0.1456 | 0.0992 | 0.0919 | 0.0925 | 0.873 [0.824, 0.916] | 1.010 [0.971, 1.056] |
| S2 (ego 0.8, SUV 0.8) | 0.1553 | 0.1059 | 0.0963 | 0.0951 | 0.820 [0.761, 0.882] | 0.979 [0.951, 1.007] |

SUV returns (ORACLE-B truth) over seeds 1–20. "Processed" = scans SLAM processed in the RAW replay (/pose stamps).

| setting | ego m/s | SUV returns | masked YOLO % | masked YOLO+gap % | SUV returns in the side gap | processed scans with SUV returns | of them with side-gap SUV returns | per drive |
|---|---|---|---|---|---|---|---|---|
| S1 | 0.8 | 24487 | 72.03 | 93.99 | 5378 (22.0 %) | 1833 | 236 (12.9 %) | 11.8 |
| S2 | 0.8 | 14408 | 70.58 | 96.37 | 3716 (25.8 %) | 1514 | 162 (10.7 %) | 8.1 |
| S3 | 0.3 | 38348 | 70.48 | 96.36 | 9924 (25.9 %) | 1555 | 162 (10.4 %) | 8.1 |
| S4 | 0.3 | 25534 | 72.08 | 93.28 | 5414 (21.2 %) | 1267 | 90 (7.1 %) | 4.5 |
| REF | 0.5 | 23008 | 70.54 | 96.33 | 5933 (25.8 %) | 1650 | 181 (11.0 %) | 9.1 |

(S3, S4 and REF: counts only, no gap replays; the gap mask is computed the same way.) Pooled over the processed scans with SUV returns, the share that also have side-gap SUV returns is:

- ego 0.8: 11.9 % (398 / 3347)
- ego 0.5: 11.0 %
- ego 0.3: 8.9 % (252 / 2822)

Findings:

- VERIFIED: filling only the side gap closes the YOLO shortfall at ego 0.8.
  - YOLO+gap − ORACLE-B is −0.0005 m (S1) and +0.0012 m (S2). Neither is separable from 0, and both CIs lie within ±0.003 m.
  - Recovery kept rises from 0.873 / 0.820 to 1.010 / 0.979.
  - The YOLO values reproduce the speed report exactly (0.873, 0.820), which cross-checks the analysis.
- VERIFIED: about 22–26 % of all SUV returns lie in the side gap, in every setting. YOLO+gap masks 93–96 % of the SUV returns, against about 71 % for YOLO alone. The remaining 4–6 % are in-view returns that YOLO misses.
- VERIFIED: the gap exposure of processed scans is only a little higher at ego 0.8 than at 0.5 (11.9 % vs 11.0 %). At ego 0.3 it is 8.9 %, mainly from S4 (7.1 %).

### Verdict, Part D

| hypothesis | evidence | verdict |
|---|---|---|
| The YOLO-2x120 shortfall at ego 0.8 is caused by SUV returns in the cameras' side gap | Perfect gap removal, with YOLO unchanged inside the views, reaches ORACLE-B in S1 and S2 (paired difference ≈ 0, recovery ≈ 1.0) | **supported** |
| The side gap matters at ego 0.8 because more processed scans contain side-gap SUV returns there | 11.9 % at ego 0.8 vs 11.0 % at ego 0.5 (REF) and 8.9 % at ego 0.3 | **inconclusive** (only a small difference in exposure; why the same exposure costs more at ego 0.8 is not tested) |

- Practical reading (NOT VERIFIED beyond this sim): a sensor that covers the two side sectors would close the ego-0.8 gap. Examples are two more cameras at ±90°, the 4 × 90 layout, or a wider HFOV.
- This is an upper bound: perfect masking in the gap.

## Part E — why S4 shows no harm

**Hypothesis.** S4 (ego 0.3, SUV 0.8) is the only setting without a RAW harm. Speed report: +0.0068 m RMS, Wilcoxon p 0.23. The hypothesis is that the SUV moves so far between two SLAM-processed scans that the scan matcher cannot lock onto it. Processing is gated by SLAM's minimum_travel_distance, so at low ego speed the SUV covers a long distance between processed scans. Predictions:

- E1: S4 with the SUV moving less between processed scans → harm appears.
- E2: S2 with the SUV moving more → the harm shrinks.

**Setup.** Only SLAM's processing rate is changed, as a diagnosis variant, not the thesis configuration (`~/thesis_data/diagnosis_2026-11-11/params/`):

- E1, `slam_params_mu1_diagE1.yaml`: minimum_time_interval 0.2 → 0.1 and minimum_travel_distance 0.1 → 0.04. At ego 0.3 SLAM then processes about every 2nd scan.
- E2, `slam_params_mu1_diagE2.yaml`: minimum_time_interval 0.2 → 0.35, so SLAM processes every 4th scan.
- Everything else is as `paired/slam_params_mu1.yaml`.
- RAW (the SUV drive) and NO-SUV replays, seeds 1–20 each: S4 with `nosuv_e03`, S2 with `nosuv_e08`. 80 replays.
- The displacement targets in the task (0.12 m, 0.27 m) are not reachable at a 10 Hz scan rate. The measured counterparts were used instead (decision 4 below).
- The thesis-configuration numbers are the existing replays of the speed report.

The SUV and ego displacements are taken from the true tracks between consecutive SLAM-processed scans (/pose stamps), counting only steps where both cars move and the SUV is within 12 m.

| variant | SUV displacement between processed scans, median [IQR] m | ego displacement median m | processed scans per drive | of them with the SUV within 12 m |
|---|---|---|---|---|
| S4 thesis config | 0.320 [0.260, 0.480] | 0.180 | 115.1 | 62.8 |
| S4 E1: every 2nd scan | 0.160 [0.108, 0.160] | 0.060 | 300.3 | 163.0 |
| S2 thesis config | 0.160 [0.160, 0.160] | 0.160 | 118.5 | 74.5 |
| S2 E2: every 4th scan | 0.320 [0.320, 0.320] | 0.320 | 67.4 | 37.0 |

VERIFIED: the achieved displacements swap the two settings. E1 gives S4 the S2 value (0.16 m), and E2 gives S2 the S4 value (0.32 m).

Mean SLAM RMS (m) and mean along-track final error (m), n = 20 each:

| variant | RAW RMS | NO-SUV RMS | RAW along | NO-SUV along |
|---|---|---|---|---|
| S4 thesis config | 0.0559 | 0.0491 | +0.0530 | +0.0147 |
| S4 E1 | 0.5774 | **0.7150** | −0.8341 | **−1.0102** |
| S2 thesis config | 0.1553 | 0.0971 | +0.1985 | +0.1030 |
| S2 E2 | 0.0855 | 0.0566 | +0.1082 | +0.0681 |

Harm = RAW − NO-SUV, paired by seed:

| comparison | metric | mean diff [95 % CI] | median | higher / lower | t p | Wilcoxon p |
|---|---|---|---|---|---|---|
| S4 thesis config: harm | SLAM RMS m | +0.0068 [−0.0043, +0.0180] | +0.0057 | 13 / 7 | 0.2155 | 0.2305 |
| S4 thesis config: harm | along-track final m | +0.0384 [+0.0213, +0.0555] | +0.0417 | 15 / 5 | 1.58e-04 | 5.86e-04 |
| S4 E1: harm | SLAM RMS m | −0.1376 [−0.1652, −0.1100] | −0.1491 | 0 / 20 | 2.66e-09 | 1.91e-06 |
| S4 E1: harm | along-track final m | +0.1760 [+0.1373, +0.2148] | +0.1982 | 20 / 0 | 1.19e-08 | 1.91e-06 |
| S2 thesis config: harm | SLAM RMS m | +0.0583 [+0.0495, +0.0671] | +0.0563 | 20 / 0 | 2.17e-11 | 1.91e-06 |
| S2 thesis config: harm | along-track final m | +0.0955 [+0.0799, +0.1110] | +0.0977 | 20 / 0 | 8.00e-11 | 1.91e-06 |
| S2 E2: harm | SLAM RMS m | +0.0288 [+0.0215, +0.0362] | +0.0302 | 20 / 0 | 1.17e-07 | 1.91e-06 |
| S2 E2: harm | along-track final m | +0.0401 [+0.0294, +0.0507] | +0.0400 | 20 / 0 | 2.12e-07 | 1.91e-06 |
| S4: harm E1 − harm thesis config | SLAM RMS m | −0.1445 [−0.1746, −0.1143] | −0.1543 | 0 / 20 | 5.05e-09 | 1.91e-06 |
| S4: harm E1 − harm thesis config | along-track final m | +0.1377 [+0.0980, +0.1774] | +0.1681 | 18 / 2 | 6.90e-07 | 9.54e-06 |
| S2: harm E2 − harm thesis config | SLAM RMS m | −0.0294 [−0.0385, −0.0204] | −0.0299 | 2 / 18 | 1.66e-06 | 9.54e-06 |
| S2: harm E2 − harm thesis config | along-track final m | −0.0554 [−0.0703, −0.0405] | −0.0500 | 0 / 20 | 2.49e-07 | 1.91e-06 |

Findings:

- VERIFIED: E1 breaks SLAM even without the SUV.
  - NO-SUV RMS rises from 0.049 to 0.715 m, and SLAM ends 1.0 m behind the truth along x. All 80 E replays passed the validity checks (scans complete, 0 SLAM warnings).
  - With 0.06 m ego steps the matcher underestimates the motion along the corridor. This is NOT VERIFIED as the mechanism; it fits the degenerate along-track direction of Part C.
  - Under E1 the SUV drive is *better* than NO-SUV (−0.138 m RMS, 20 / 20). Its along-track error is 0.18 m less negative, i.e. the SUV partly counteracts the lag.
  - E1 therefore does not isolate the SUV effect: the baseline has collapsed.
- VERIFIED: E2 halves the S2 harm, +0.058 → +0.029 m RMS (18 / 20 seeds lower), and the along-track push from +0.096 to +0.040 m. The harm stays clearly positive (20 / 20, W p 1.9e-06). It does not fall to S4's level (+0.007 m, not separable from 0).
- VERIFIED: E2 also improves the NO-SUV baseline at ego 0.8 (0.097 → 0.057 m RMS).
- **Confound:** in both variants the SUV displacement, the ego displacement and the number of processed scans change together. Changing only SLAM's rate cannot separate them; the replays cannot move the SUV faster or slower relative to the ego.

### Verdict, Part E

| hypothesis | evidence | verdict |
|---|---|---|
| Large SUV displacement between processed scans removes the harm (S4) | E2 (S2 at S4's 0.32 m) halves the harm but leaves +0.029 m (20 / 20). E1 (S4 at S2's 0.16 m) collapses SLAM without the SUV, so the S4 test is not interpretable. Displacement is confounded with ego step and scan count. | **inconclusive**: partly consistent (E2 reduces the harm), and the displacement alone does not explain S4's missing harm |

Also not explained by exposure: S4 has 62.8 processed scans per drive with the SUV within 12 m, against 74.5 in S2 (VERIFIED). That is a similar exposure for no harm against +0.058 m.

## Decisions made unattended

1. **C2: posts inside parked boxes.** The regular grid x = −9…9 puts two posts inside parked boxes ((3, 1.5), (7, −1.5)). They were kept, not moved or deleted: this is the conservative choice that keeps the specified positions. The ray-cast hides them behind the box faces anyway.
2. **C2: post noise.** The noise is one N × M array per drive (numpy `default_rng(seed)`, the drive's seed). A seed's SUV and NO-SUV bags therefore get the same draw for the same (scan index, beam). The scan index is not the same instant in the two drives, so this is not a common-random-numbers design; it is only reproducible.
3. **C1 phase limits.** Cruise ends at the first driver's stop trigger. Closing lasts until both cars are at rest. A parked phase has no processed scans, so it is reported as absent rather than as zero.
4. **E: displacement targets.** Before choosing the parameters, the SUV displacement between processed scans was measured with the SUV moving and within 12 m (thesis configuration): S4 0.32 m (IQR 0.26–0.48), S2 0.16, S1 0.06, S3 0.18. The task's targets (S4 about 0.12 m, S2 about 0.27 m) are not reachable at a 10 Hz scan rate. At SUV 0.8 m/s, one scan moves the SUV 0.08 m, so only multiples of 0.08 occur. The conservative choice was to swap the two settings' measured values:
   - E1: S4 at about 0.16 m (every 2nd scan; minimum_time_interval 0.1, minimum_travel_distance 0.04)
   - E2: S2 at about 0.32 m (every 4th scan; minimum_time_interval 0.35)
   - Achieved: 0.160 m and 0.320 m (VERIFIED, table above). Only SLAM's processing parameters were changed, and only as a diagnosis variant.
5. **E1: no re-tuning after the baseline collapsed.** E1's NO-SUV baseline collapses (0.715 m RMS). No other E1 parameters were tried. That would be tuning to get a usable result, and E1 already used the smallest change that reaches the displacement. The result is reported as inconclusive.
6. **Commit identity.** The shell had no git identity configured. The commits use the identity of the earlier commits in this repository (`-c user.name/user.email` per command); the git config was not changed.

## Limitations

- Replay-only. The derived bags change only /scan ranges. Odometry, TF and timing are the recorded ones.
- C2 / C3 manipulations are synthetic (perfect geometry, true pose). They test the mechanism, not a realistic scene.
- One SLAM configuration (SLAM Toolbox async, mu1 parameters). Part E changes only the processing rate, and that only as a diagnosis variant.
- n = 20 seeds per cell; the speed and lead-car data sets are the re-recorded 2026-11-06 ones.

## Paths

- Runner, jobs, tables and logs: `~/thesis_data/diagnosis_2026-11-11/` (`run_CDE.sh`, `run_CDE.log`, `jobs_C2.txt`, `jobs_C3.txt`, `jobs_D.txt`, `jobs_E.txt`, `C1_table.md`, `C2_table.md`, `C3_table.md`, `D_table.md`, `E_table.md`, `params/`).
- Derived bags: `<drive>/derived/{posts,noaxial,yolo_gap}`.
- Replays: `<drive>/replay_{posts,noaxial,yolo_gap,raw_diagE1,raw_diagE2}_mu1/`.
- Side-gap masks: `<drive>/extract/masks_yolo_gap.npz`.
- Scripts in `~/ros2_ws/scripts`: `diag_make_bag.py`, `diag_replay_batch.sh` (6a16773), `diag_analyze.py` (ce2c88d), `diag_gap_masks.py` (7c89743).
- Status log: `docs/thesis_live_node_status_2026-11-11.txt`.
