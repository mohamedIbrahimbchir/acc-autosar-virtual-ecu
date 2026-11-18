# ACC v2 – SOTIF analysis (ISO 21448): triggering conditions and scenarios

| Field | Value |
|---|---|
| Document ID | ACC-SOTIF-001 |
| Version | 0.1 |
| Status | **DRAFT – not validated** |
| Item | ACC function (see `docs/requirements_v2.md` §2) |
| Method | ISO 21448:2022 aligned (paid standard, not available locally): identification of functional insufficiencies and triggering conditions, coverage by scenarios, qualitative residual risk |
| Prepared by | Claude (AI assistant), on request of the project owner, 2026-11-05 |
| Reviewed by | |
| Review date | |
| Approved (final) | No |

## 1. Scope and relation to the HARA

The HARA (`docs/hara.md`, ISO 26262) covers hazards caused by **faults**. This document covers
hazards that occur **without any fault**, because the intended function or its perception has
limits (functional insufficiencies). Split agreed in the HARA review v0.2:

| HARA hazard | Malfunction part (HARA, ISO 26262) | Functional-insufficiency part (this document, ISO 21448) |
|---|---|---|
| H-03 Insufficient deceleration | Unexpected loss / interruption of the ACC deceleration request because of a fault (SG-05) | Needed deceleration exceeds the ACC authority by design; takeover request comes too late (TC-01, TC-02) |
| H-05 Wrong target selection | Wrong target because of a fault in data or selection logic (SG-06) | Wrong target because of perception or prediction limits: curves, cut-in, cut-out, offset or adjacent targets (TC-03 to TC-06) |

Also covered here (not caused by faults): sensor noise and dropouts (TC-07), stationary
objects outside the ISO 15622 scope (TC-08), and the radar near zone (TC-09).

## 2. Triggering conditions and scenarios

Scenario IDs refer to `docs/requirements_v2.md` §7 (NCAP-…, ISO-T-…) and to the v1 regression
scenarios S1–S7 (`tests/stage6_scenarios.m`). "Planned" = scenario defined, not yet runnable
(stage given).

| ID | Triggering condition | Functional insufficiency | Possible hazardous behaviour | Related requirements | Scenarios (coverage) | Acceptance criterion (proposal) |
|---|---|---|---|---|---|---|
| TC-01 | Lead brakes harder than the ACC authority (> 3.5–5 m/s²), or ego approaches a much slower / stopped vehicle at high speed | ACC deceleration limited by design (ACC-F-020) | Clearance not kept; collision if the driver does not take over | ACC-F-020, ACC-F-023, AEB-001..005 | S2 (lead −5 m/s²), NCAP-CCRb, NCAP-CCRs, NCAP-CCRm-20/60, S7 | No collision without driver action in scenarios where the needed deceleration ≤ ACC authority; otherwise takeover request (TC-02) and AEB intervention |
| TC-02 | Needed deceleration rises quickly above the ACC authority | Takeover request issued too late for the driver to react | Driver reacts too late; collision | ACC-F-023, AEB-002 | S2, NCAP-CCRb, NCAP-CUTIN-1/2, S7 | Takeover request at least [TBD, e.g. 1.0 s] before the needed deceleration exceeds the authority (value to be defined in Stage 9) |
| TC-03 | Curve (entry, exit, S-bend) | Path prediction selects a vehicle in the adjacent lane or loses the in-lane vehicle | Unjustified braking or missing braking | ACC-F-004, ISO-T-04 | NCAP-CCRs-C, ISO-T-04 (planned, Stage 12) | Correct target in all curve scenarios; no deceleration > [TBD] for adjacent-lane vehicles |
| TC-04 | Cut-in at short distance | Late detection / late assignment of the cutting-in vehicle as target | Late braking; transient clearance below minimum | ACC-F-014, ACC-F-004 | S7 (instantaneous cut-in), NCAP-CUTIN-1/2 (planned, Stage 12) | Recovery to desired clearance without emergency manoeuvre by ACC (ACC-F-014); AEB covers the rest |
| TC-05 | Cut-out revealing a stationary or slow vehicle | Late detection of the revealed vehicle; stationary target not classified as relevant | Missing braking | ACC-F-040, ACC-F-041, AEB-005 | NCAP-CUTOUT-1/2 (planned, Stage 12) | Takeover request + AEB intervention; ACC result scored per Euro NCAP §2.1 |
| TC-06 | Offset target, narrow vehicle (motorcycle), truck in adjacent lane, overhead structures | Lateral position / classification error | Unjustified braking or missing braking | ACC-F-004, ACC-S-003, AEB-007 | ISO-T-03 (planned, Stage 12), AEB-007 false-reaction scenarios | No braking for adjacent-lane / overhead objects; correct in-lane target |
| TC-07 | Radar noise, latency, dropouts | Distance / relative speed errors, temporary target loss | Acceleration step after target loss, oscillating command | ACC-S-001, ACC-S-003, ACC-S-004, SM-01 | All regression scenarios with the radar model (Stage 11) | No acceleration step at target loss (jerk ≤ ACC-F-022); no command oscillation |
| TC-08 | Stationary object or very slow object not tracked as moving before | Outside the ISO 15622 scope (ACC-F-040) | Missing braking | ACC-F-040, ACC-F-041 | NCAP-CCRs, NCAP-CUTOUT-1/2 | Driver informed of the limit (owner's manual / report); AEB covers the hazard |
| TC-09 | Target closer than the radar near zone d0 (e.g. stop-and-go, cut-in at very short distance) | No measurement in the near zone | Missing braking or wrong restart | ACC-S-003, ACC-F-006 | Stop & go, ISO-T-01 (planned, Stage 11+) | No automatic restart without a confirmed target state; HOLD kept |

### 2.1 TC-01 observed in Stage 10 (MIL): S2, lead braking above the ACC authority

Scenario S2 (lead at 25 m/s brakes at −5 m/s² to 5 m/s, ACC v2 following at 1.8 s): the lead
deceleration (5 m/s²) exceeds the ACC authority at that speed (3.5 m/s²). AEB predicts the
worst case "lead brakes to a standstill"; with that prediction the deceleration applied by ACC
is not enough (about 77 m of stopping distance needed for about 71 m available at t ≈ 21.7 s),
so AEB issues the FCW and applies **partial braking (−5 m/s²)** at a TTC of about 6.5 s. The
lead actually stops braking at 5 m/s; ACC alone would have avoided the collision in this run
(Stage 9: minimum distance 11.6 m), but AEB cannot know the lead's final speed.

Decision (project owner, Stage 10): this is the intended behaviour for TC-01 — **AEB covers the
insufficiency of the ACC authority** when the lead brakes harder than ACC can. Accepted in S2:
FCW and partial braking, no full braking, no collision. AEB uses no ACC signal to suppress this
(independence from ACC, HARA A-04: an ACC fault must not be able to suppress AEB). Why it is not
a false activation: see AEB-007 in `docs/requirements_v2.md` §6.

### 2.2 TC-04 / TC-05 observed in Stage 11b (MIL, radar model)

With the radar model (`docs/radar_model.md`; 72 ms cycle, 3-of-5 confirmation, lateral
filter gain 0.3) two perception insufficiencies were observed. Both are kept as
**informational** evidence (project owner decision, Stage 11b); the lateral filter
noise / lag trade-off is studied in Stage 12 with the Euro NCAP cut-in / cut-out and curve
scenarios.

- **TC-04, C1_jump (instant cut-in):** a car at 10 m/s appears in the ego lane 15 m ahead of
  the ego at 25 m/s without lateral motion. With the radar, FCW and AEB braking start 0.24–0.32 s
  later than with the ideal sensor (lateral filter + data age before the car counts as in path);
  impact 34–39 km/h vs 30 km/h (R152 table at 54 km/h relative), 17.8 km/h with the ideal sensor
  (5-seed run, Stage 11b). The gating test C1 now uses the Euro NCAP v1.2 lane-change shape
  (§2.1.4: 3.5 m, constant lateral acceleration 1.5 m/s²), which a radar can track during the
  lane change.
- **TC-05, finding F-01 (cut-out, false FCW):** F1 (slower car leaves the lane), radar seed 5:
  FCW at 2.0 s, no braking. The lateral filter lag keeps the leaving car in path too long.
  Nuisance warning, no false braking (AEB-007 not violated); informational.
- **TC-06, finding F-02 (adjacent car at long range, lateral error):** stress case M3_az3
  (azimuth noise ×3 = 0.3°, ≈ 0.8 m lateral at 150 m, beyond the data sheet), radar seed 20 of
  the 20-seed validation (M2_az3 seed 20 shows the same scan). The adjacent-lane car at 149.8 m
  is reported at |y| = 1.22 m on the **first** radar scan and selected as target for one scan
  (0.08–0.14 s). Cause: the tracker warm start opens confirmed tracks from a single, unfiltered
  detection. **Measured response** (replay `tests/stage11b_f02_replay.m`,
  `results/stage11b/F-02_M3_az3_seed20.csv` / `.png`): ACC request min −0.028 m/s², ESC command
  min −0.028 m/s², achieved −0.005 m/s², ego speed change 0.002 m/s; no FCW, no AEB, no
  collision. **But** the switch back to the real lead (149.8 m → 200.0 m at 0.16 s) is a
  distance jump for SM-01, which has no target identity → false SM-01 fault at 0.30 s, ACC OFF
  and takeover request for 2.4 s (open issue **OI-05**, `docs/radar_model.md` §4, Stage 11c).
  With data-sheet noise: no wrong selection in 60 runs (M1–M3 × 20 seeds). Candidate fix for the
  Stage 12 study: in-path confirmation over 2 consecutive scans (and no confirmed-at-once warm
  start without filter history); informational until then.

## 3. Residual risk (qualitative, to be completed)

| ID | Residual risk after measures | Measures | Assessment (proposal) |
|---|---|---|---|
| TC-01 / TC-02 | Collision if the driver ignores the takeover request and AEB cannot fully avoid | Takeover request, separate AEB (partial braking also when ACC is braking but its authority is insufficient, §2.1) | Acceptable for an SAE level 1 function if the takeover timing criterion of TC-02 is met (to be shown in Stage 12). Stage 10 MIL: S2 and T7 without collision |
| TC-03 to TC-06 | Wrong target in rare geometries not covered by the scenario catalogue | Scenario catalogue §7, target discrimination test | To be assessed after Stage 12 results |
| TC-07 | Degraded comfort, possible short loss of target | Plausibility checks (SM-01), hold-and-ramp (ACC-S-004) | To be assessed after Stage 11 results |
| TC-08 / TC-09 | Missing reaction to stationary objects / near objects | Driver information, AEB | Acceptable if documented to the driver (ACC-F-040) |

## 4. Open points for the review

1. Validate the list of triggering conditions (complete for the ODD of `requirements_v2.md` §2?).
2. Define the takeover-timing criterion of TC-02 (Stage 9).
3. Fill the [TBD] acceptance values (TC-02, TC-03) and the residual-risk assessments after
   Stages 10–12.
