# ACC v2 – Radar model (Stage 11b)

Model: `simulink/radar_model.slx` (built by `simulink/build_radar.m`, parameters in
`simulink/radar_params.m`). Used as the `RADAR` choice of the harness sensor variant
(`SENSOR_MODEL = 2`, `simulink/slb_add_sensor_variant.m`); the ideal sensor of Stages 9/10
stays available as `IDEAL` (`SENSOR_MODEL = 1`) so that earlier results remain reproducible.
Requirements: ACC-S-001 (output rate), ACC-S-002 (range), ACC-S-003 (noise, latency,
dropouts, near zone), ACC-F-004 (closest in-path target), ACC-S-004 (target loss), SG-06.

**One radar is shared by ACC and AEB** (project decision, Stage 11b). This is realistic but a
dependent failure: a radar fault or blindness affects both functions. It is analysed in the
dependent-failure analysis of `docs/safety_concept.md` (Stage 11c), with the mitigations
sensor self-diagnosis, blindness detection and the AEB-009 failure warning. AEB still never
uses ACC outputs (HARA A-04).

## 1. Structure

```
truth (object 1 = lead, object 2)
   │  d (longitudinal gap), y (lateral offset to the ego), v, present
   ▼
Radar_Sensor ──► detections (≤ 2 per scan) ──► Tracker ──► tracks (4 slots) ──► Target_Selection ──► ACC / AEB
 scan every 72 ms, coverage, noise,               association, filters,          closest confirmed track with
 detection probability, resolution,               3-of-5 confirmation,           |y| < 1.5 m; target loss:
 output after 72 ms latency                       deletion after misses          valid = 0, values held;
                                                                                 "fresh" (alive) supervision
Ego_Speed_Sensor: wheel-speed signal with noise (ESC), ≥ 0
```

- **Radar_Sensor** (`radar_sensor.m`): a scan is taken at the first 20 ms step at or after
  each nominal scan time (cycle 72 ms), from the truth at that step. A target is detected if
  it is inside the far coverage (≤ 250 m, ±9°) or the near coverage (≤ 70 m within ±45°,
  ≤ 20 m within ±60°), beyond the 0.20 m near zone, with probability PD. Noise: range,
  azimuth (converted to x / y) and relative speed, Gaussian. Near-scan accuracy is used inside
  the near coverage, far-scan accuracy beyond it. Two objects that are not separated in range,
  azimuth **and** speed (resolution cells) give one merged detection at their mean position.
  The detections of a scan are released after the latency.
- **Tracker** (`radar_tracker.m`): prediction with the relative speed, nearest-neighbour
  association inside a gate (3 m longitudinal, 1.5 m lateral), alpha filters on x and y; the
  relative speed is the measured Doppler of the last associated detection (no filter), hit
  history over the last 5 scans. Confirmed after 3 hits in 5 scans;
  confirmed tracks are deleted after 5 consecutive misses (360 ms), tentative ones after 2.
  **Warm start:** the detections of the first scan open confirmed tracks (the radar has been
  tracking before t = 0; otherwise each scenario would start with a 0.3 s blind phase, an
  artefact like the one found in Stage 11a).
- **Target_Selection** (`radar_select.m`): closest confirmed track with |y| < 1.5 m (straight
  road, 3.5 m lane; curves are Stage 12). Output d, v_target, y, valid, track id.
  **Time-aligned target speed (Stage 11b fix):** v_target = measured ego speed **at the scan
  timestamp** + Doppler relative speed of that scan. (The first version used the *current*
  ego speed + the *filtered, 80 ms old* relative speed; during hard braking this lagged by
  ≈ −0.15 s × a, so a stationary target showed −0.5 … −1.4 m/s and SM-01 / AEB-009 declared
  false faults — see OI-04.) On target loss, valid = 0 and the last values are held (no step on the
  signals; ACC-S-004 behaviour of ACC itself is tested in L1). `fresh` = 1 while the last scan
  is younger than 2 cycles + 20 ms (CAN alive supervision). The closest other confirmed track
  is also output (diagnostics, "swapped target" fault injection).
- **Noise generator** (`radar_rng.m`, `radar_seed_state.m`): own xorshift32 + Box–Muller,
  seeded by `radar_seed`, independent of the MATLAB `rng` (same sequence in MIL and in a later
  SIL run).

## 2. Parameters (ACC-V-003 style)

Source **DS** = Continental ARS 408-21 data sheet, Print ID 091018_FS_ARS_408_21_EN_HS
(`docs/standards/README.md`, ref. D1). The data sheet gives accuracies as "±" for point
targets without tracking, with no confidence level; they are used as **1 σ** (assumption,
conservative).

| Parameter | Value | Source |
|---|---|---|
| Cycle time | 72 ms | DS "Cycle time: app. 72 ms near and far measurement" (page 1 text says "17 / sec" ≈ 59 ms; the slower table value is used) |
| Latency scan → output | 72 ms | **Assumption** (one cycle for processing + CAN; not in DS) |
| Near zone | < 0.20 m | DS distance range "0.20 … 250 m" |
| Far coverage | 0.20–250 m, ±9° | DS distance range far, azimuth FoV far |
| Near coverage | 0.20–70 m within ±45°, 0.20–20 m within ±60° | DS "0.20…70m/100m@0…±45° near range and 0.20…20m@±60° near range" (70 m used, conservative) |
| Range accuracy | 0.40 m far, 0.10 m near | DS |
| Azimuth accuracy | 0.1° far; near 0.3° at 0°, 1° at ±45°, 5° at ±60° (linear in between) | DS |
| Relative-speed accuracy | 0.1 km/h | DS |
| Range resolution | 1.79 m far, 0.39 m near | DS |
| Azimuth resolution | 1.6° far, 3.2° near (value at 0° used for the whole near range) | DS |
| Speed resolution | 0.37 km/h far, 0.43 km/h near | DS |
| Detection probability | 0.95 per scan | **Assumption** (not in DS) |
| Tracker: confirmation / deletion | 3 of 5; 5 misses (confirmed), 2 (tentative) | **Assumption** (design) |
| Tracker gates, filter gains | 3 m / 1.5 m; α 0.5 (x), 0.3 (y); relative speed = measured Doppler (no filter) | **Assumption** (design) |
| In-path width | \|y\| < 1.5 m | Same as the Stage 10 harness (3.5 m lane, straight road) |
| Ego-speed noise | 0.05 m/s (1 σ) per 20 ms sample | **Assumption** (wheel speeds via ESC; not a radar value) |
| Azimuth-noise stress factor | ×3 (0.3° far, ≈ 0.8 m lateral at 150 m) | Project decision (Stage 11b review), test case only |

Output rate: **ACC-S-001** was changed to ≥ 13 Hz (requirements v1.3, project owner
decision) so that the data-sheet cycle time (72 ms = 13.9 Hz) can be used; checked in U6.

## 3. Verification (Stage 11b, `tests/stage11b_run.m`)

| ID | Check | Criterion |
|---|---|---|
| U1–U4 | Noise statistics (150 m far, 30 m near, stress ×3) | 1 σ of range, lateral position and relative speed within 10 % of the parameter |
| U2 | Detection probability | within ±0.015 of PD |
| U5 | Cycle time, age of the data | mean cycle 72 ± 2 ms; mean age between 72 ms and 72 + 20 ms (+10 ms tolerance) |
| U6 | ACC-S-001 output rate | ≥ 13 Hz |
| U7 | Coverage | detected / not detected at 249 / 251 m (0°), 100 m (10°), 60 m (30°), 15 / 25 m (55°), 0.1 m |
| U8 | Resolution | merged only when not separated in range, azimuth and speed |
| U9 | Tracker | confirmed at the 3rd hit, deleted after 5 misses (confirmed) / 2 (tentative) |
| U10 | Selection, target loss | closest in-path track (not the closer adjacent car); values held on loss |
| U11 | Seeds | same seed → identical; other seed → different |
| M1 | Adjacent car at 40 m, in-lane lead at 60 m (ACC-F-004) | no wrong selection, in-lane target valid > 95 % of the time, no AEB, no collision |
| M2 / M2_az3 | Adjacent car 150 → 120 m, no in-lane target; azimuth noise ×1 / ×3 | no selection at all, no ACC braking (request > −0.5 m/s²), no AEB |
| M3 / M3_az3 | Same with an in-lane lead at 200 m | the lead is always the selected target |
| L1 | Radar blanked 1 s while following a slower lead (ACC-S-004) | target loss detected, re-acquired ≤ 0.5 s after the blank, ACC jerk within the ISO limit, no AEB, no collision |
| X3 / X4 / X5 | Target data frozen / +20 m / swapped (SG-06) | **Open issues OI-01 … OI-03 (§4), closed in Stage 11c**: detection (ACC fault or TOR) and safe outcome; reported separately, not a gate of 11b |
| Regression | stage9_run + stage10_run with the IDEAL sensor (harness change) and with the radar for every seed | all pass except the informational C1_jump (SOTIF TC-04) and F1 with the radar (finding F-01, SOTIF TC-05), `docs/sotif.md` §2.2; C1 (Euro NCAP lane-change shape) and C1_jump worst seed reported |

Seeds: 5 during development, **20 for the final validation run** before committing 11b.
Any wrong target selection in M1–M3 is reported as SOTIF evidence (TC-03 … TC-06,
`docs/sotif.md`) before anything is changed.

## 4. Open issues (to be closed in Stage 11c)

Target-data faults on the shared radar interface (SG-06) are characterised in Stage 11b but do
not block it. Each one is closed in Stage 11c by the dependent-failure analysis (shared radar
ACC / AEB) and new sensor-interface checks (alive counter / scan timestamp, SM-05) in
`docs/safety_concept.md`.

| ID | Fault (test) | Stage 11b result | To close in 11c |
|---|---|---|---|
| OI-01 | Target data frozen while the sensor stays alive (X3) | **Not detected** by ACC (SM-01) nor AEB (same frozen data: shared radar); collision 56.5–56.7 km/h on all 20 seeds, AEB never brakes | Scan timestamp / alive-counter check on the sensor interface (SM-05); DFA |
| OI-02 | Distance corrupted by +20 m (X4). **AEB has no distance-jump plausibility check** (only ACC SM-01 has a distance-rate check) | ACC detects it (SM-01 distance rate, ACC OFF + takeover request 0.16 s after the injection = 3 bad scans); AEB keeps using the corrupted distance and brakes late: collision 8.4–32.6 km/h on all 20 seeds | Range consistency check (distance change vs. relative speed over the scan time, SM-05) also on the AEB side; DFA |
| OI-03 | Swapped target: other track reported as the in-path target (X5) | Detected by SM-01 (distance rate, 0.16 s) only because the swapped car was 20 m closer; no collision (20 / 20). A swap to a car at a similar distance would not be detected | Target-identity check (track id / position continuity, SM-05); DFA |
| OI-04 | **AEB FAULT during emergency braking aborts the braking at once** (state FAULT → request 0). Hazardous: a short sensor fault in the last second before impact removes the braking. **Evidence (Stage 11b):** (1) first 5-seed run, before the input-check fix: FAULT ↔ OPERATIONAL toggling on stationary targets aborted FCW / braking in all R152 tests (impacts 7–55 km/h); (2) second 5-seed run (input checks per scan, −0.5 m/s tolerance): the lagging radar target-speed estimate during hard braking (≈ −0.15 s × a) caused FAULT **after braking had started** in R152, R_8, H1, I3 / I4, T6 / T7 and C1 on every seed; AEB stopped braking → R152 impacts 3–45 km/h (limit 0–35), T7 impacts 40–71 km/h, C1 34–39 km/h (limit 30). The sensor-model cause was fixed (time-aligned target speed); the fault reaction itself stays open | Fault reaction to be designed in the safety concept, e.g. continue braking on the last valid data for a bounded time, then ramp out with the failure warning | Safety concept (Stage 11c): fault reaction of AEB in BRAKING; requirement + test |
| OI-05 | **SM-01 distance-rate check has no target identity:** a legitimate change of the selected target while a target stays valid (e.g. cut-in in front of an existing lead, or a target switch) is a distance jump → bad scans; the reference is held, so all following scans fail → ACC OFF + takeover request (false fault). Found in the F-02 replay (`tests/stage11b_f02_replay.m`): target switch 149.8 m → 200.0 m at 0.16 s → SM-01 fault at 0.30 s, takeover request for 2.4 s. Not in the gating scenarios (no cut-in ahead of an existing lead before Stage 12) | Pass the radar track id (or a target-change flag) to ACC / AEB; reset the rate reference on a target change; test with a cut-in ahead of an existing lead (Stage 11c, then the Euro NCAP cut-in scenarios of Stage 12) |

## 5. Results (Stage 11b final validation, 20 seeds, 2026-11-18)

Run: `stage11b_run(20)`, DYNAMIC vehicle model, `results/stage11b/` (summary
`stage11b_summary.csv`, scenarios `stage11b_scenarios.csv`, regression `stage11b_regression.csv`,
per-seed regression folders `seed01` … `seed20`, figures). The 5-seed development run is kept as
`stage11b_summary_5seeds.csv`.

| Check | Result |
|---|---|
| U1–U4 noise | far: range 0.398 m (0.40), lateral at 150 m 0.260 m (0.262), rel. speed 0.0274 m/s (0.0278); near (30 m): 0.099 m, 0.158 m; stress ×3: 0.782 m (0.785) |
| U2 detection probability | 0.950 (2999 scans) |
| U5 / U6 timing | cycle 72.1 ms, data age 80.8 ms; output rate 13.9 Hz (ACC-S-001 ≥ 13 Hz) |
| U7–U11 | coverage, resolution, tracker 3-of-5 / deletion, selection + target loss, seeds: all pass |
| U12 time-aligned target speed | stationary target while braking at 9 m/s²: mean +0.004 m/s, min −0.054 m/s |
| M1, M2, M3 (data-sheet noise) | 60 / 60 runs, no wrong selection; closest adjacent track 2.73 m (limit 1.5 m) |
| M2_az3, M3_az3 (×3 stress, informational) | 38 / 40; seed 20: wrong selection on the first scan (finding F-02, `docs/sotif.md` §2.2) |
| L1 target loss | 20 / 20: loss after 0.36 s (5 missed scans), re-acquired 0.24 s after the blank, max jerk ratio 1.000 at the measured speed (1.010 at the true speed, information) |
| X3 / X4 / X5 | OI-01 / OI-02 / OI-03, see §4 |
| Regression IDEAL | Stage 9 16 / 16, Stage 10 44 / 44 |
| Regression with the radar | **every seed: Stage 9 16 / 16, Stage 10 43 / 43** (informational: C1_jump 34.0–40.3 km/h on all seeds, SOTIF TC-04; F1 false FCW on seed 5, finding F-01) |
| C1 (Euro NCAP lane-change shape) | no collision on any seed (limit 30 km/h) |
| False SM-01 / AEB faults in the regressions | 0 (fault samples only after the expected Stage 9 T7 collision: measured distance < 0, correct detection) |
| Traceability | acc_controller_v2 51, aeb_controller 28, radar_model 9, vehicle_model 7 links: PASS |

Design changes made during Stage 11b because of radar findings (project owner approvals):
input checks of SM-01 / AEB-009 per new radar scan with a −0.5 m/s target-speed tolerance and the
distance / ego-speed rates over the elapsed time (requirements v1.4 / v1.5); time-aligned target
speed in the radar model; test oracles evaluated with the values the controllers receive.
