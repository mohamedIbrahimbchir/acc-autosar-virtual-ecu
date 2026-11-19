# ACC v2 – Functional safety concept (FSC)

| Field | Value |
|---|---|
| Document ID | ACC-FSC-001 |
| Version | 0.1 |
| Status | **DRAFT – not reviewed** |
| Item | ACC function (item definition: `docs/requirements_v2.md` §2) |
| Input | HARA `docs/hara.md` v1.2 (reviewed, conditionally approved), safety goals SG-01..SG-06 |
| Method | ISO 26262-3:2018 clause 7 (functional safety concept), aligned process only (`requirements_v2.md` §0). "Designed against", never "compliant" or "certified" |
| Prepared by | Claude (AI assistant), on request of the project owner, 2026-11-18 |
| Reviewed by | |
| Review date | |
| Approved (final) | No |

| Version | Date | Change |
|---|---|---|
| 0.1 | 2026-11-18 | First draft (Stage 11c, phase 1): scope limitations, architecture and allocation, FTTI method and assumptions, functional safety requirements per safety goal, dependent-failure analysis of the shared radar, design proposals for OI-01..OI-05, test-only fault-injection input. FTTI values: to be filled from the phase-1 runs (`tests/stage11c_ftti.m`) |

> **Status.** Proposal for review. The FTTI values of §3.4 are measured in MIL simulation
> (dynamic vehicle model + radar model, assumptions of §3.2); they are not vehicle data. Nothing
> in this document is a certified safety analysis.

---

## 1. Scope and limitations

1. **ACC only has a HARA.** The HARA (`docs/hara.md`) covers the ACC item. **The AEB item has no
   HARA of its own in this project (scope limitation).** AEB (`requirements_v2.md` §6) is a
   separate item designed against UN R152; its safety requirements here come from R152 (AEB-009
   failure warning, AEB-006 driver override), from the dependent-failure analysis (§6) and from
   the open issues OI-02 / OI-04. No ASIL is assigned to AEB requirements in this document; an
   AEB HARA would be needed for that (listed in §9).
2. **AEB is not credited** as a risk-reducing measure for the ACC safety goals (HARA A-04). AEB
   results in the FTTI runs are shown as information only.
3. **Radar ASIL is an assumption on the supplier (§5).** SG-05 and SG-06 are ASIL C and the
   radar is the only source of target data for ACC and AEB.
4. Malfunctions only (ISO 26262). Functional insufficiencies stay in `docs/sotif.md`.
5. Hardware metrics (SPFM, LFM, PMHF) and the technical safety concept are out of scope of
   Stage 11c (technical safety concept: Stage 13, AUTOSAR architecture).

## 2. Architecture and elements

```
                 +-------------------- shared radar (sensor + tracker + selection) ---+
  traffic  --->  |  ARS 408 class, 72 ms cycle; outputs d, v, y, valid, fresh,         |
                 |  scan flag (meas_new), track id (sel_id)                            |
                 +---------------+-----------------------------+----------------------+
                                 |                             |
  ego speed (ESC) ----+--------->|                             |
  driver pedals/HMI --+-->  ACC SWC (acc_controller_v2)   AEB SWC (aeb_controller)  <-- own input check,
                          SM-01..SM-04, takeover request    FCW, PB / FB, AEB-009     never uses ACC signals (A-04)
                                 |  a_acc                      |  a_aeb
                                 v                             v
                          ESC / brake control unit (separate item): ACC >= -5 m/s^2 (A-07), AEB unlimited,
                          driver brake has priority -> powertrain / brakes
                                 |
                          HMI: ACC state, set speed, gap, target, takeover request, FCW, AEB failure warning
```

| Element | Owner in this project | Notes |
|---|---|---|
| Radar (sensor, tracker, target selection) | `simulink/radar_model.slx` (Stage 11b) | Shared by ACC and AEB (project-owner decision 11b: one radar, realistic) |
| ACC SWC | `simulink/acc_controller_v2.slx` | The item of the HARA |
| AEB SWC | `simulink/aeb_controller.slx` | Separate item, no HARA here (§1) |
| ESC / brake control unit | Model only (`esc_arbitration.m`, `vehicle_model.slx`) | Separate item, not developed; requirements on it are assumptions (A-07) |
| HMI | Signals only (ACC outputs, AEB outputs) | No HMI model; the driver model reacts to the takeover request |
| Driver | `driver_model` in `acc_aeb_harness` | Reaction time = assumption (§3.2) |

## 3. Fault tolerant time intervals (closes C-03)

### 3.1 Method

- **FTTI** (ISO 26262-1): minimum time from the occurrence of a fault to the possible occurrence
  of a hazardous event if the safety mechanisms are not activated.
- **Measured** on `acc_aeb_harness` with PLANT_MODEL = 2 (DYNAMIC) and SENSOR_MODEL = 2 (RADAR),
  by `tests/stage11c_ftti.m`: the fault is injected at t_f in the worst-case operational situation
  of the HARA, with **no driver reaction** and **AEB not credited** (AEB request blocked in the
  harness, A-04); FTTI = t_hazard − t_f. The minimum over the speeds and fault variants is the
  FTTI of the safety goal.
- **Injection points (phase 1, harness level; controllers unchanged):** block `harness_faults`
  (ACC → ESC request: replaced / frozen / scaled; takeover request to the driver blocked;
  brake-pedal signal to ACC blocked; AEB request blocked) and the sensor fault modes of
  `sensor_and_faults` (stale, frozen, +20 m, swapped). Faults *inside* the controllers that
  SM-02 / SM-03 / SM-04 must catch need the test-only injection input of §8 (phase 3).
- **Check:** for each mechanism, fault detection time + fault reaction time (time from t_f to
  the takeover request / safe state) < FTTI; where the safe state relies on the driver, also no
  collision with the driver reaction times of §3.2.

### 3.2 Assumptions (project-owner decision, Stage 11c; ASSUMPTIONS, not data)

| ID | Assumption | Used for |
|---|---|---|
| FT-A1 | Worst-case following gap 1.0 s (shortest selectable gap, HARA A-06); speeds 80 / 100 / 130 km/h | SG-01, SG-02, SG-05, SG-06 |
| FT-A2 | **Follower behind the ego (SG-02):** same speed, **1.0 s gap**, starts braking **1.0 s** after the ego brake lights (ESC command ≤ −0.5 m/s²) at **−6 m/s²**, no build-up time. Sensitivity: reaction 1.5 / 2.0 s. Information (worst credible case, project-owner request): follower braking −4 m/s² (1.0 s gap, 1.0 / 1.5 / 2.0 s), and a **tailgater at 0.5 s gap with 1.5 s reaction** at −6 and −4 m/s². All impact speeds reported; H-02 decided by the project owner with both results | SG-02 |
| FT-A3 | **Driver reaction to a warning:** **1.5 s** from the first takeover request to braking at −8 m/s². Sensitivity **1.0 / 1.5 / 2.0 s** | SG-04, SG-05, SG-06 mechanism checks |
| FT-A4 | **Hazardous event:** collision with the in-path vehicle (truth oracle, any speed); for SG-02 a **follower impact above 20 km/h** (S2 band of the HARA) | All |
| FT-A5 | Lead braking in the SG-05 / SG-06 situation: −3 m/s² (within the ACC authority) by 50 km/h, not below 30 km/h | SG-05, SG-06 |
| FT-A6 | Approach situation for SG-04: ego 130 km/h, lead 80 km/h at 200 m; fault at the onset of ACC braking (latest fault time before the deceleration phase) | SG-04 |

### 3.3 Fault cases

| SG | Injected fault (phase 1) | Situation | Hazardous event |
|---|---|---|---|
| SG-01 | ACC request stuck at +3 m/s² (powertrain maximum, HARA H-01) | Following at 1.0 s, 80 / 100 / 130 km/h | Collision with the lead |
| SG-02 | ACC request −9 m/s² (ESC limits to −5, A-07) | Following at 1.0 s, 80 / 100 / 130 km/h | Follower impact > 20 km/h (FT-A2) |
| SG-03 | Brake-pedal signal to ACC lost; driver brakes −3 m/s² for 1.5 s and releases | Following at 1.0 s, 100 km/h | See §3.4 note: with the ESC brake priority the ACC request has no effect while the pedal is pressed; after release ACC stays ACTIVE (H-04 → SG-01 type event) |
| SG-04 | Sensor stale at the onset of ACC braking → ACC OFF; takeover request / failure display not delivered (HMI fault) | Approach 130 → 80 km/h (FT-A6) | Collision with the lead |
| SG-05 | ACC request lost (0) or halved at peak braking, or frozen at the braking onset; no takeover request | Lead brakes (FT-A5) | Collision with the lead |
| SG-06 | Target data frozen, sensor alive (X3), 0.5 s before the lead brakes | Lead brakes (FT-A5) | Collision with the lead |
| SG-06 (phase 3) | Distance +20 m (X4) and swapped target (X5) with SM-01 bypassed | Lead brakes / adjacent car | Collision / unjustified braking |

### 3.4 Results

*To be filled from `results/stage11c/ftti_summary.csv` and `sm_summary.csv` after the phase-1 run
(not yet run).*

| SG | ASIL | FTTI (measured, min) | Worst case | Mechanism | Detection + reaction | < FTTI? |
|---|---|---|---|---|---|---|
| SG-01 | C | TBD | TBD | SM-02 / SM-03 (phase 3); E2E on the ACC → ESC request (FSR-01.4) | TBD | TBD |
| SG-02 | B | TBD | TBD | SM-02, ESC limit (A-07) | TBD | TBD |
| SG-03 | C | TBD | TBD | SM-04 (phase 3), pedal-signal plausibility (FSR-03.2) | TBD | TBD |
| SG-04 | B | TBD | TBD | SM-03 takeover request + HMI check (FSR-04.1) | TBD | TBD |
| SG-05 | C | TBD | TBD | SM-01 + SM-03 | TBD | TBD |
| SG-06 | C | TBD | TBD | SM-01 (X4 / X5), SM-05 / SM-06 (OI-01, phase 2) | TBD | TBD |

## 4. Functional safety requirements (FSR) and allocation

ASIL inherited from the safety goal (no decomposition, §5). "Phase" = Stage 11c step in which
the requirement is implemented / verified (1 harness runs, 2 controller design changes, 3 FTTI
runs with SM bypass); "—" = requirement on another item, verified by analysis or model only.

### SG-01 (ASIL C) – no unintended acceleration

| ID | Requirement | Allocated to | Safe state / timing | Verification | Phase |
|---|---|---|---|---|---|
| FSR-01.1 | Limit the acceleration request to ACC-F-021 (2.0 m/s²) and the jerk to ACC-F-022, independent of the control law (SM-02) | ACC SWC | Within one cycle | Unit tests SM-02 + injection behind the control law | 3 |
| FSR-01.2 | No positive request outside ACTIVE (SM-03 / SM-04) | ACC SWC | Within one cycle | Injection: positive request in STANDBY / OFF | 3 |
| FSR-01.3 | Detect implausible inputs (SM-01) and reach ACC OFF with the request ramped to 0 within the SG-01 FTTI | ACC SWC | FTTI SG-01 | Sensor fault injection (stage9 / stage10 / stage11c) | 1 |
| FSR-01.4 | Protect the ACC → ESC request end to end (alive counter + CRC, SM-05 extended to the output); the ESC rejects a lost, repeated or corrupted ACC request and treats it as 0 within the SG-01 FTTI. *Reason: a fault behind the ACC SWC (phase-1 injection point) cannot be seen by ACC* | ESC (receiver), ACC SWC (sender) | FTTI SG-01 | Analysis + Stage 13 (AUTOSAR E2E) | — / 13 |
| FSR-01.5 | Inform the driver of ACC OFF (see SG-04) | HMI | | SG-04 | 1 |

### SG-02 (ASIL B) – no excessive / unjustified deceleration

| ID | Requirement | Allocated to | Safe state / timing | Verification | Phase |
|---|---|---|---|---|---|
| FSR-02.1 | Limit deceleration to ACC-F-020 and jerk to ACC-F-022 (SM-02) | ACC SWC | Within one cycle | Limit monitor in all scenarios; injection | 1 / 3 |
| FSR-02.2 | Limit every ACC deceleration request to 5 m/s² (ACC-V-004, A-07) | ESC | Always | C-01 test (closed, Stage 11a) | done |
| FSR-02.3 | Report no in-path target that does not exist (ghost target) with ASIL B integrity | Radar | | Supplier assumption (§5) | — |
| FSR-02.4 | Brake only on a valid, plausible in-path target (SM-01 target checks, target identity OI-05) | ACC SWC | | X4 / X5, OI-05 test | 1 / 2 |

### SG-03 (ASIL C) – brake pedal always deactivates ACC

| ID | Requirement | Allocated to | Safe state / timing | Verification | Phase |
|---|---|---|---|---|---|
| FSR-03.1 | Brake pedal → STANDBY in the next cycle and positive request removed at once (SM-04) | ACC SWC | One cycle | Override test T3 (stage9); injection of an illegal transition | 1 / 3 |
| FSR-03.2 | Provide the brake-pedal state with ASIL C integrity (two independent sources, e.g. brake switch + brake pressure); ACC detects a mismatch → ACC OFF + warning | Vehicle (pedal sensors), ACC SWC | FTTI SG-03 | Analysis; injection "pedal signal lost to ACC" (phase 1 shows the effect) | 1 / 13 |
| FSR-03.3 | The driver brake demand has priority over any ACC acceleration request (brake override) | ESC | Always | Phase-1 SG-03 run (measured ESC command while braking) | 1 |

### SG-04 (ASIL B) – correct driver information

| ID | Requirement | Allocated to | Safe state / timing | Verification | Phase |
|---|---|---|---|---|---|
| FSR-04.1 | The displayed ACC state, set speed, time gap and target status equal the ACC outputs; the HMI detects a lost or frozen ACC status message (E2E) and shows a failure warning | HMI | ≤ FTTI SG-04 − driver reaction (FT-A3) | Analysis + Stage 13 | — / 13 |
| FSR-04.2 | Every failure-caused transition to OFF gives an audible + visual takeover request (SM-03) | ACC SWC | Detection + 1 cycle | Phase-1 SM runs | 1 |
| FSR-04.3 | The failure indication stays visible while ACC is OFF because of a fault (the audible part may end) | ACC SWC + HMI | | To be designed (current SM-03 request lasts 2 s) | 2 |

### SG-05 (ASIL C) – no unexpected loss of deceleration

| ID | Requirement | Allocated to | Safe state / timing | Verification | Phase |
|---|---|---|---|---|---|
| FSR-05.1 | On a detected fault during an ACC deceleration: takeover request within the SG-05 FTTI minus the driver reaction time (FT-A3) | ACC SWC | FTTI SG-05 | Phase-1 SM runs (stale data at peak braking) | 1 |
| FSR-05.2 | Safe state of SG-05: the deceleration request is **held**, then ramped out only after the driver has taken over or after a bounded time. *Current SM-03 ramps a negative request to 0 at once at the jerk limit; phase-1 runs measure the effect (`acc_req_1s_after_detect`); a change of SM-03 would be part of the phase-2 design report* | ACC SWC | Bounded hold time TBD | Phase-1 measurement; phase-2 design | 1 / 2 |
| FSR-05.3 | The ESC detects a lost ACC request (E2E, FSR-01.4) and holds the last valid ACC deceleration for a bounded time with a warning instead of releasing the brakes | ESC | FTTI SG-05 | Analysis (other item) | — |

### SG-06 (ASIL C) – no wrong target because of a fault

| ID | Requirement | Allocated to | Safe state / timing | Verification | Phase |
|---|---|---|---|---|---|
| FSR-06.1 | The radar outputs a scan counter and a scan timestamp with each target list; ACC and AEB each detect a frozen, repeated or missing scan (SM-05 on the sensor interface, OI-01) | Radar (sender), ACC SWC, AEB SWC (each its own check) | FTTI SG-06 | X3 frozen data, counter stuck / repeated | 2 |
| FSR-06.2 | Per new scan, the distance change must agree with the measured relative speed × scan time within a tolerance (SM-06); frozen data fail it as soon as the relative speed is not zero; a distance jump fails it at once (OI-01, OI-02, OI-03) | ACC SWC, AEB SWC (each its own copy) | FTTI SG-06 | X3, X4, X5, swap at a similar distance | 2 |
| FSR-06.3 | The radar outputs the track id of the selected target; a change of id = new target: rate / consistency references restart, no fault (OI-05); a jump without an id change = fault | Radar, ACC SWC, AEB SWC | | Cut-in ahead of an existing lead (new test), F-02 replay | 2 |
| FSR-06.4 | The radar runs self-diagnosis and blindness / misalignment detection and sets `sensor_fault` (data sheet: "self monitoring (fail-safe designed)"); ACC → OFF + takeover request, AEB → failure warning (AEB-009) | Radar, ACC SWC, AEB SWC | FTTI SG-06 | Injection of `sensor_fault` (stage10 failure-warning test) | 1 |
| FSR-06.5 | On a target-data fault: takeover request and fall back to speed control without acceleration step (ACC-S-004) | ACC SWC | FTTI SG-06 | X4 / X5, L1 | 1 |

### AEB requirements from this concept (no ASIL, see §1)

| ID | Requirement | Source | Verification | Phase |
|---|---|---|---|---|
| AEB-FS-01 | AEB uses no ACC signal or output (independence) | HARA A-04, DFA §6 | Architecture review, trace check | done |
| AEB-FS-02 | AEB has its own input checks, including the scan counter / timestamp check and the distance–speed consistency check (FSR-06.1 / 06.2), independent of ACC | DFA §6, OI-01 / OI-02 | X3 / X4 with AEB | 2 |
| AEB-FS-03 | **Fault reaction during FULL braking (OI-04, project-owner decision):** if a fault is detected while in FULL braking, AEB continues braking on the **last valid command until standstill, bounded at 3 s**, then ramps out within the jerk limit with the failure warning (AEB-009); the driver override (kick-down, AEB-006) stays possible at all times; **no new braking can start while in FAULT** | OI-04 | T7, R152 points, injected false fault during FULL braking (braking stays bounded ≤ 3 s, then ramp) | 2 |
| AEB-FS-04 | Fault during PARTIAL braking / FCW: **open point for the review** (proposal in the phase-2 design report) | OI-04 | — | 2 |

### Development requirement: test-only fault injection (phase 2)

| ID | Requirement | Verification |
|---|---|---|
| DEV-FI-01 | `acc_controller_v2` and `aeb_controller` get one test-only fault-injection input each (bypass / override of SM-02, SM-03, SM-04 for the FTTI runs of phase 3). Default value 0 = no effect | Unit tests: with 0, all Stage 9 / 10 / 11b results unchanged |
| DEV-FI-02 | The injection input shall be **inactive in production**: in the production configuration it is tied to the constant 0 (no external port) | Model review |
| DEV-FI-03 | **Stage 13 check:** in the generated code the injection input is either absent (removed by constant folding) or a constant 0 with no reachable effect; checked by Simulink Code Inspector / code review of the generated C files and recorded in the Stage 13 report | Stage 13 |

## 5. Radar ASIL need

- SG-05 and SG-06 are **ASIL C**; SG-01 also depends on target data (a too-large distance can
  cause unintended acceleration, ASIL C). The radar is the **only** source of target distance,
  speed and lateral position for ACC and AEB.
- ASIL decomposition (ISO 26262-9) would need a second, **independent** source of target data
  (e.g. a camera); the project rules exclude vision. So the radar target-data requirements
  (FSR-02.3, FSR-06.1, FSR-06.3, FSR-06.4) are **ASIL C** (FSR-02.3: B).
- **Assumption on the supplier (A-R1):** a production radar for this item must be developed as
  an ASIL C element (or SEooC with an ASIL C assumption of use) for target existence, distance,
  relative speed, lateral position, scan counter / timestamp and self-diagnosis. The modelled
  ARS 408-21 data sheet (D1) states "self monitoring (fail-safe designed)" and **no ASIL
  capability**; it is an industrial sensor. The model uses its performance values, not a
  safety claim. Documented limitation; to be checked with a supplier safety manual.
- The software checks of FSR-06.1 / 06.2 / 06.3 in ACC and AEB reduce, but do not replace, this
  need: they cannot detect a plausible but wrong target (e.g. a ghost target moving
  consistently).

## 6. Dependent-failure analysis: shared radar (ACC + AEB)

ACC and AEB use the same radar, the same tracker and the same target selection (project-owner
decision 11b). A single fault there can defeat both functions at the same time; the AEB is then
not an independent backup for the ACC safety goals (one more reason why it is not credited, A-04).

| # | Dependent failure (root cause) | Coupling | Effect on ACC | Effect on AEB | Evidence (MIL) | Mitigation | Remaining risk |
|---|---|---|---|---|---|---|---|
| D-01 | Frozen target data, sensor alive (software hang in tracker / output stage) | Same data | Follows a frozen target → SG-05 / SG-06 | No braking on the frozen data | X3: not detected, collision 56.5–56.7 km/h, AEB never brakes (20 seeds, Stage 11b) | Scan counter + timestamp (FSR-06.1), distance–speed consistency (FSR-06.2), each in ACC **and** AEB | Frozen counter detected; data frozen with a live counter only by FSR-06.2 when relative speed ≠ 0 |
| D-02 | Corrupted distance (offset / jump) | Same data | Rate check detects (0.16 s) | Not detected (OI-02): late braking | X4: collision 8.4–32.6 km/h with AEB late | FSR-06.2 in AEB (OI-02) | Slowly drifting offset not detected by rate checks |
| D-03 | Wrong / swapped target in selection logic | Same selection | SG-06 | Wrong or missing braking | X5 detected only through the distance jump | Track id + consistency (FSR-06.3) | Consistent ghost target |
| D-04 | Sensor blindness (snow, mud), misalignment | Same sensor, same environment | Loss of target / wrong lateral position | Same | (Stage 12) | Self-diagnosis + blindness detection (FSR-06.4) → ACC OFF + takeover request; AEB-009 failure warning | Partial blindness not detected; supplier (A-R1) |
| D-05 | Radar power supply or CAN failure | Same supply / bus | Stale data | Stale data | Stage 9 / 10 stale tests (SM-01, AEB-009) | Freshness checks in both (existing) | — |
| D-06 | Timing fault (latency growth, scan jitter) | Same sensor | Late reaction | Late braking | — | Timestamp check (FSR-06.1): data age bound | Data age within the bound but still late |
| D-07 | Ego-speed source (ESC wheel speeds) | ACC and AEB use the same ego speed | SM-01 range / rate | AEB-009 range / rate | Stage 9 / 10 range / rate tests | Independent checks in both (existing) | Plausible wrong speed |
| D-08 | Shared code / systematic error in the radar tracker | Same software | Any of the above | Same | — | Development of the radar to ASIL C (A-R1) | Systematic, supplier |

Independence that is kept: AEB never uses ACC signals or outputs (A-04), has its own input check,
its own state machine, and its own unlimited brake path in the ESC (A-07).

## 7. Open issues from Stage 11b: proposed design (phase 2, controller changes)

These change `acc_controller_v2`, `aeb_controller` and the radar model. **One design report for
all of them will be presented for approval before any change** (project-owner decision, 11c).

| Issue | Proposed design | FSR |
|---|---|---|
| OI-01 frozen data | Radar outputs scan counter + timestamp; ACC and AEB: counter must increase by 1 per new scan, timestamp age ≤ bound; plus SM-06 consistency check | FSR-06.1, 06.2 |
| OI-02 distance jump not seen by AEB | SM-06 consistency check in AEB (own copy) | FSR-06.2, AEB-FS-02 |
| OI-03 swap at a similar distance | Track id passed with the target; id change = new target; jump without id change = fault | FSR-06.3 |
| OI-04 AEB FAULT aborts braking | AEB-FS-03 (decided), AEB-FS-04 (open) | AEB-FS-03 |
| OI-05 target change seen as a jump | Reset of the rate / consistency references on an id change; new test: cut-in ahead of an existing lead | FSR-06.3 |
| SG-05 safe state (from phase 1) | Depends on the phase-1 measurement of FSR-05.2 | FSR-05.2 |
| Test-only injection input | DEV-FI-01..03 | DEV-FI |

## 8. Verification plan (Stage 11c)

1. **Phase 1 (harness only):** `tests/stage11c_ftti.m` – FTTI per SG (§3), mechanisms on
   harness-level faults with driver reaction 1.0 / 1.5 / 2.0 s; regression of Stage 10 to show
   that the new harness block is transparent.
2. **Phase 2:** design report → approval → controller and radar changes (§7) → unit tests,
   X3 / X4 / X5 as gating tests, cut-in ahead of an existing lead, OI-04 tests (T7, R152, false
   fault during FULL braking).
3. **Phase 3:** FTTI runs with SM bypass through the injection input (SG-01, SG-03, SG-06 X4 /
   X5); full regression 5 seeds, then 20 seeds; close C-03 in `docs/hara.md` (v1.3).

## 9. Open points for the review

1. FT-A1..FT-A6 are assumptions (§3.2); the sensitivity runs show how much the conclusions
   depend on them.
2. AEB has no HARA (§1). Needed before any ASIL can be given to the AEB requirements.
3. Radar ASIL C (A-R1) cannot be shown in this project.
4. AEB-FS-04 (fault during partial braking / FCW).
5. FSR-01.4, FSR-03.2, FSR-04.1, FSR-05.3 are requirements on other items or on the
   communication (Stage 13); verified here by analysis only.
