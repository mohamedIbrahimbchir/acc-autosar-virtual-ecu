# ACC v2 – Standards Baseline and System Requirements

Project: Adaptive Cruise Control (Webots + ROS 2 + MATLAB/Simulink)
Document ID: ACC-REQ-002 · Version 0.2 (draft) · Status: baseline for Stages 8–14

| Version | Date | Change |
|---|---|---|
| 0.1 | 2026-10 | Initial baseline (student) |
| 0.2 | 2026-11-05 | Stage 8: §6 and §7 checked against the official UN R152 and Euro NCAP v1.2 texts (exact clauses, [VERIFY] resolved where possible); verification method added to every requirement; Euro NCAP reference moved to v1.2 |
| 1.5 | 2026-11-18 | SM-01 and AEB-009: ego-speed rate check over the elapsed time since the last plausible sample (Stage 11b finding: latching false faults during hard braking with a noisy speed signal) |
| 1.4 | 2026-11-18 | SM-01 and AEB-009 input checks: target-speed tolerance ≥ −0.5 m/s, target checks and debounce per new radar scan, distance rate over the scan time (Stage 11b finding: false faults on stationary targets) |
| 1.3 | 2026-11-18 | ACC-S-001: output rate ≥ 13 Hz (was ≥ 20 Hz), data-sheet radar class ARS 408-21 (72 ms cycle) |
| 1.2 | 2026-11-17 | Stage 11b: ACC-S-003 radar parameters from the ARS 408-21 data sheet; ACC-F-004 verification (M1–M3) |
| 1.1 | 2026-11-17 | AEB-004: activation 8 km/h rising / 6 km/h falling as a documented design choice (margin to the R152 10 km/h bound, hysteresis) |
| 1.0 | 2026-11-17 | Stage 11a: C-01 closed (§8.2, SG-02 no longer conditional), aligned with HARA v1.2 |
| 0.9 | 2026-11-17 | ACC-V-002: assumption of a 20 ms CAN transmission ACC / AEB ECU → ESC (dynamic vehicle model variant) |
| 0.8 | 2026-11-17 | ACC-V-004: achieved-deceleration pass criterion (≤ 5.0 m/s² over 0.5 s, ≤ 5.2 m/s² instantaneous) with justification; §12 Stages 13–14 on the full MATLAB stack (AUTOSAR architecture with ACC/AEB/ESC/Dem, CAN/DBC, Design Verifier proofs of SG-01/03/05, MC/DC, Code Inspector); §8.4 aligned; Polyspace and IEC Certification Kit noted as not available |
| 0.7 | 2026-11-05 | Stage 10: AEB-007 argument for the S2 activation (not a false activation), C1 robustness risk flagged for Stage 11, C-01 status "partly verified (MIL)" |
| 0.6 | 2026-11-05 | AEB-011 added (close-following FCW criterion, project decision derived from AEB-010) |
| 0.5 | 2026-11-05 | AEB-010 added: Stage 10 acceptance criterion on the S7 cut-in (FCW before time gap < 0.5 s, no collision, no AEB false activation) |
| 0.4 | 2026-11-05 | §8.2 aligned with the reviewed HARA v1.0 (conditionally approved): SG ASILs final, approval conditions C-01..C-03 referenced, C-01 linked to ACC-V-004 |
| 0.3 | 2026-11-05 | HARA v0.2 review: hazard list §8.1 split into malfunction (HARA) and functional insufficiency (`docs/sotif.md`); safety goals §8.2 updated (SG-04 ASIL, SG-05 / SG-06 rewritten); ACC-V-004 added (brake arbitration limit, external measure of H-02); cut-in / cut-out layout confirmed |

---

## 0. Scope and honesty statement (read first)

**Goal of v2:** turn the validated v1 prototype into a *production-oriented* ACC that is
designed against every publicly documented requirement that applies to an ACC function,
developed with an ISO 26262-aligned V-cycle, and delivered as AUTOSAR-ready C code.

**What "compliant" means in this project:**

| Claim we CAN make | Claim we CANNOT make |
|---|---|
| Designed against the requirements of ISO 15622, UN R152 and the Euro NCAP ACC protocol as far as their content is publicly available | "Certified" or "homologated" — that requires an accredited body, an organisation with a certified process, qualified tools and a real vehicle |
| Developed following an ISO 26262-aligned process (HARA, safety goals, traceability, coverage) | ISO 26262 compliance (needs independent confirmation reviews, safety case, tool qualification) |
| Verified in MIL / SIL simulation against the standard test scenarios | Proven safe on a real road — never test this software in a real vehicle |

**Source access status.** Some standards are paywalled and cannot be downloaded legally
for free. Every requirement below is tagged with its source. Requirements taken from a
public preview or a secondary source are tagged **[VERIFY]**: their value must be checked
against the official text before any claim of compliance.

---

## 1. Source register

| ID | Document | Access | What we use it for |
|---|---|---|---|
| S1 | ISO 15622:2018 – Adaptive cruise control systems, performance requirements and test procedures | Paid (ISO / AFNOR). Public preview covers clauses 1 to 6.2.3.1 | ACC states, control strategy, time gap, operational limits, tests |
| S2 | Secondary sources on ISO 15622 operational limits (published papers, patents) | Free | Acceleration, deceleration and jerk limits [VERIFY] |
| S3 | UN Regulation No 152 – AEBS for M1/N1, EU OJ L 2024/2497 of 27.9.2024: consolidated text up to Supplement 3 to the 02 series of amendments (entry into force 24.9.2023). Documentation copy: only the UNECE original texts have legal effect | **Free** on EUR-Lex; local copy `docs/standards/` (see README) | Separate emergency braking function (AEB) and warning |
| S4 | Euro NCAP Safe Driving – Vehicle Assistance protocol **v1.2 (July 2026, implementation January 2026)**. Replaces v1.1 (Oct 2025), which is no longer published. Note: the cover also prints "Version 1.1.0 — July 2026"; every page footer says "Version 1.2 — July 2026" | **Free**, sharing allowed for non-commercial educational use; local copy `docs/standards/` | ACC Car-to-Car test scenarios and scoring |
| S5 | ISO 26262:2018 parts 3, 4, 6, 8 – Functional safety | Paid | Process: HARA, ASIL, safety requirements, verification |
| S6 | ISO 21448:2022 (SOTIF) | Paid | Triggering conditions, scenario-based validation |
| S7 | ISO/SAE 21434:2021 – Cybersecurity | Paid | Out of scope for the simulation (see §9) |
| S8 | AUTOSAR Classic Platform specifications | **Free** on autosar.org | SWC structure, ports, runnables, ARXML |
| S9 | MISRA C:2012 / MISRA C:2023 | Low cost (≈ £15 PDF) | Coding rules for generated / hand-written C |
| S10 | MathWorks Model Advisor (MAB guidelines, ISO 26262 checks) | Included in Simulink Check | Model guideline checks |

> Action for the student: ask the university library (BU) whether AFNOR / ISO standards
> are accessible on campus; this would remove most [VERIFY] tags.

---

## 2. Item definition (ISO 26262-3 style)

- **Item:** ACC function of a passenger car (M1), longitudinal control only.
- **Type (S1, cl. 5):** target = **FSRA** (full speed range, follows down to standstill).
  Implementation is phased: Phase A = LSRA type 2 behaviour (automatic transmission,
  minimum operating speed v_low), Phase B = FSRA extension (stop, hold, go).
- **Operational design domain:** motorways and expressways, free-flowing and congested
  traffic, dry road, straight road first, curves in a later stage.
- **Inputs:** ego speed, lead vehicle distance and relative speed (from radar model),
  driver controls (ON/OFF, SET, RESUME, CANCEL, set speed, time gap), brake pedal,
  accelerator pedal, system health.
- **Outputs:** acceleration request (to powertrain/brake arbitration), brake light request,
  driver display (state, set speed, time gap, target detected), takeover request.
- **Separate function:** emergency braking is NOT part of ACC. It is handled by a
  separate AEB function (§6), as in production vehicles.

---

## 3. ACC functional requirements (from ISO 15622 – S1)

Wording is paraphrased; clause numbers refer to ISO 15622:2018.

### 3.1 States and control strategy

| ID | Requirement | Source | Verification |
|---|---|---|---|
| ACC-F-001 | The system shall implement the states OFF, STANDBY and ACTIVE; ACTIVE has the sub-states SPEED CONTROL and FOLLOWING CONTROL (plus HOLD for FSRA). | S1 §3.12, §6.1 | State machine review + transition tests |
| ACC-F-002 | When ACTIVE, the system shall control the speed to whichever is lower: the speed that keeps the desired clearance to the forward vehicle, or the set speed. | S1 §6.1 | Scenarios S1, S3, S4 |
| ACC-F-003 | Switching between speed control and following control shall be automatic. | S1 §6.2.1 | Scenarios S3, S4 |
| ACC-F-004 | If several forward vehicles exist, the target to follow shall be selected automatically (closest in-path vehicle). | S1 §6.1, §6.2.3.3 | Target discrimination test; Stage 11b: M1 (adjacent car closer than the lead), M2 / M3 (adjacent car at 120–150 m, azimuth noise ×1 / ×3), 5 / 20 seeds |
| ACC-F-005 | (LSRA) Activation from STANDBY shall be inhibited below v_low; if speed drops below v_low while ACTIVE, automatic acceleration shall be inhibited (optionally fall back to STANDBY). | S1 §6.1 | Low-speed tests |
| ACC-F-006 | (FSRA) After the vehicle has come to a stop, the system shall enter HOLD within 3 s and keep the vehicle stationary by automatic braking. | S1 §6.1 | Stop & hold test |
| ACC-F-007 | Failure reactions may force an automatic switch to OFF; the driver shall be informed. | S1 Fig. 3, §6.6 [VERIFY] | Fault injection tests |

### 3.2 Time gap and clearance

| ID | Requirement | Source | Verification |
|---|---|---|---|
| ACC-F-010 | Time gap τ = clearance / ego speed (clearance = bumper to bumper). | S1 §3.8 | Design |
| ACC-F-011 | The minimum selectable steady-state time gap τ_min shall be ≥ 0.8 s for all speeds. | S1 §6.2.3.1 | Parameter check + steady-state test |
| ACC-F-012 | At least one selectable time gap shall lie between 1.5 s and 2.2 s for speeds above 8 m/s. | S1 §6.2.3.1 | Parameter check |
| ACC-F-013 | In steady state the clearance shall be at least MAX(c_min, τ_min · v). | S1 §6.2.3.1 | Steady-state tests at several speeds |
| ACC-F-014 | In transients (e.g. cut-in) the clearance may temporarily drop below the minimum; the system shall then recover the desired clearance. Recovery shall be gradual ("fall back"), not an emergency manoeuvre. | S1 §6.2.3.1 | Cut-in scenarios |
| ACC-F-015 | (FSRA) Starting from steady-state following, the system shall be able to stop behind a gradually stopping vehicle (test with v_stopping = 10 m/s and deceleration a_stopping). | S1 §6.2.3.1, §7.3 – a_stopping value [VERIFY] | Stop capability test |

**Design choice (v2):** selectable time gaps = {1.0 s, 1.5 s, 1.8 s (default), 2.2 s};
c_min = 5 m. This satisfies ACC-F-011 and ACC-F-012.

### 3.3 Operational limits (comfort and authority)

| ID | Requirement | Source | Verification |
|---|---|---|---|
| ACC-F-020 | Automatic deceleration shall not exceed 3.5 m/s² at speeds above 20 m/s and 5 m/s² at speeds below 5 m/s (linear interpolation in between). | S2 → S1 §6.4 [VERIFY averaging window] | Max-decel monitor in all tests |
| ACC-F-021 | Automatic acceleration shall not exceed 2.0 m/s² (averaged over a short window). | S2 → S1 §6.4 [VERIFY] | Max-accel monitor in all tests |
| ACC-F-022 | Rate of change of deceleration (jerk) shall not exceed 2.5 m/s³ above 20 m/s and 5 m/s³ below 5 m/s. | S2 → S1 §6.4 [VERIFY] | Jerk monitor in all tests |
| ACC-F-023 | If the deceleration needed to keep a safe clearance exceeds the ACC authority, the system shall request the driver to take over (audible + visual). It shall not exceed its authority to compensate. | S1 §6.3 / §6.4 [VERIFY] | Hard-braking lead scenarios |
| ACC-F-024 | The ACC deceleration capability shall be stated in the owner's manual (here: in the report). | S1 §5.1 | Document review |
| ACC-F-025 | Brake lights shall be activated when ACC applies the brakes. | S1 §6.5 [VERIFY details] | Signal check |

### 3.4 Driver interface and override

| ID | Requirement | Source | Verification |
|---|---|---|---|
| ACC-F-030 | Pressing the brake pedal shall deactivate ACC (to STANDBY), at least when the driver brake demand exceeds the ACC brake demand. | S1 §6.3.1 (as cited by published papers) [VERIFY] | Override test |
| ACC-F-031 | Pressing the accelerator shall override ACC acceleration; ACC shall not brake while the driver accelerates; control resumes when the pedal is released. | S1 §6.3.1 [VERIFY] | Override test |
| ACC-F-032 | The driver shall be able to set/adjust the set speed and the time gap; the selected time gap shall be shown at least at activation. | S1 §6.3 [VERIFY] | HMI signal test |
| ACC-F-033 | The display shall show: ACC state, set speed, selected time gap, target detected. | S1 §6.3.2 [VERIFY] | HMI signal test |

### 3.5 Stationary and slow objects

| ID | Requirement | Source | Verification |
|---|---|---|---|
| ACC-F-040 | Reaction to stationary or slow-moving objects (slower than max(1 m/s, 10 % of ego speed)) is not required by ISO 15622; if not supported, this shall be stated to the driver. | S1 §3.15, §6.2.2 | Document review |
| ACC-F-041 | **Design choice v2:** support stationary targets already tracked as moving (FSRA stop behind a stopping vehicle) and score the Euro NCAP CCRs scenarios (§7). | S4 | CCRs scenarios |

---

## 4. Sensor and perception requirements

ISO 15622 defines detection zones (d0, d1, d2, d_max) and target tests (§7.4, §7.5);
the formulas are not in the public preview [VERIFY].

Verification methods in this table were added in v0.2 (proposal, to be reviewed).

| ID | Requirement | Source / rationale | Verification |
|---|---|---|---|
| ACC-S-001 | The radar model shall provide distance, relative speed and a "target valid" flag at **13 Hz or faster** (data-sheet radar class: ARS 408-21, cycle time ≈ 72 ms = 13.9 Hz). *Changed in v1.3 from ≥ 20 Hz:* this is a project requirement, not a standard's; the radar model uses the published cycle time of a real long-range radar instead of an assumed faster one (project owner decision, Stage 11b). The controllers still run at 50 Hz and see the last radar output in between. | Design; data sheet D1 (`docs/standards/README.md`) | Interface review + logged message rate check (≥ 20 Hz) in every scenario |
| ACC-S-002 | Detection range shall be large enough to stop or match speed within the ACC authority: d_max ≥ τ_max · v_set_max + (Δv²)/(2·3.5) + margin. At 130 km/h with a stationary target, this means **≥ 200 m**. | Derived from ACC-F-020 and S4 CCRs 130 km/h | Analysis (calculation note) + target acquisition range test ISO-T-02 |
| ACC-S-003 | The radar model shall include noise, latency, dropouts, and an inactive near zone (below d0). **Stage 11b:** parameters from the Continental ARS 408-21 data sheet where available (range, accuracy, resolution, cycle time, FoV), the rest marked as assumptions (`docs/radar_model.md` §2). | ISO 21448 triggering conditions; data sheet D1 (`docs/standards/README.md`) | Radar model unit tests (noise statistics, latency, dropout rate, near zone) + model review |
| ACC-S-004 | Target loss shall not cause an acceleration step: hold the last command, then ramp toward speed control. | Safety (§8) | Fault injection test: forced target loss during following, check acceleration rate ≤ jerk limit (ACC-F-022) |

---

## 5. Vehicle model requirements (simulation realism)

Verification methods in this table were added in v0.2 (proposal, to be reviewed).

| ID | Requirement | Source | Verification |
|---|---|---|---|
| ACC-V-001 | Replace the kinematic first-order model by a longitudinal dynamics model: mass, aerodynamic drag, rolling resistance, road slope, powertrain torque limits and lag, brake torque limits and lag (Vehicle Dynamics / Powertrain Blockset, or an equivalent Simulink model). | Design (simulation realism) | Model review + open-loop plausibility tests (coast-down, full-throttle acceleration, full braking vs. expected values) |
| ACC-V-002 | The ACC output becomes an acceleration request; a separate arbitration block converts it into engine torque or brake pressure. **Assumption (Stage 11a):** the ACC and AEB requests are sent over the vehicle network (CAN) to the separate ESC ECU and arrive **one bus cycle (20 ms) later**; modelled as a 20 ms delay on these two requests in the dynamic vehicle model variant (`docs/vehicle_model.md`). | Design | Architecture review + step-response test of the arbitration block (requested vs. achieved acceleration) |
| ACC-V-003 | Model parameters shall be documented (mass, Cd·A, Crr, max torque, max brake decel ≈ 9 m/s² on dry road). | Design | Document review (parameter table with sources) |
| ACC-V-004 | The brake arbitration (ESC / brake control unit, separate item, modelled in the vehicle model) shall limit every deceleration request coming from ACC to the ACC authority, ≤ 5 m/s², whatever value ACC requests. AEB brake requests shall use a separate path that is not subject to this limit. **Pass criterion for the achieved vehicle deceleration** while ACC requests −9 m/s²: **≤ 5.0 m/s² averaged over 0.5 s** and **≤ 5.2 m/s² instantaneous**. Justification: the ESC converts the limited request into a brake force using an *estimate* of the road load (aerodynamic drag + rolling resistance, about 0.4 m/s² at 130 km/h for the parameters of ACC-V-003); the 0.2 m/s² instantaneous tolerance covers an estimate error of about 50 % at 130 km/h; the 0.5 s average is the window Euro NCAP uses to assess the ACC deceleration (S4 v1.2 §2). | HARA v1.0 assumption A-07 (external measure for H-02); closes approval condition **C-01** (`docs/hara.md` §6.2). If it fails: H-02 and SG-02 → ASIL C | Stage 11a: fault injection on the ACC output (request −9 m/s²) at 50, 90 and 130 km/h with the dynamic vehicle model → achieved deceleration (from v(t)) against the pass criterion; AEB request of −9 m/s² passes through unlimited; arbitration model review |

---

## 6. AEB – separate emergency function (UN R152 – S3)

ACC must stay within its comfort authority (§3.3). Collisions that need harder braking
are handled by a separate AEB function, which replaces the "CRITICAL = −6 m/s²" mode of v1.

All clause numbers refer to S3 (UN R152, consolidated up to Supplement 3 to the 02 series,
OJ L 2024/2497). Scope of v2: **Car-to-car scenario (§5.2.1) for an M1 vehicle only**; the
car-to-pedestrian (§5.2.2) and car-to-bicycle (§5.2.3) scenarios are out of scope (no VRU
targets in the simulation).

| ID | Requirement | Source | Verification |
|---|---|---|---|
| AEB-001 | AEB shall be a separate function from ACC, active by default at every vehicle start (reinstated automatically at each new engine start / run cycle), and also active when ACC is OFF. If a manual deactivation is provided, it shall need at least two deliberate actions, shall not be possible above 10 km/h, and shall be indicated by a constant optical warning. | S3 §5.4.1.1, §5.4.1.2, §5.4.1.4, §5.4.3 (separation from ACC and "active when ACC OFF": design) | Architecture review + start-up / deactivation tests (S3 §6.9) |
| AEB-002 | When an imminent collision with a preceding M1 vehicle in the same lane is detected, a collision warning (FCW) shall be triggered at the latest 0.8 s before emergency braking starts; if the collision cannot be anticipated that early, at the latest at the start of emergency braking. The warning shall use at least two modes out of acoustic, haptic and optical. | S3 §5.2.1.1, §5.5.1 | Timing check in the warning and activation tests (S3 §6.4, §6.5) |
| AEB-003 | Emergency braking shall apply a braking demand of at least 5.0 m/s² to the service brake system. Higher demand is allowed for short durations during the warning (e.g. haptic brake jerk). Braking may be aborted or reduced when the collision risk has disappeared or decreased. | S3 §5.2.1.2 | Logged braking demand in AEB scenarios |
| AEB-004 | The AEB shall be active at least between 10 km/h and 60 km/h, at all load conditions, unless deactivated as per AEB-001. Operation above 60 km/h is not required by R152; v2 design choice: AEB stays active up to the maximum vehicle speed (mitigation only, needed for the high-speed Euro NCAP scenarios of §7.1). **Design choice (lower end, Stage 11a):** AEB can start FCW / braking from **8 km/h** (rising speed) and stays able to until the speed drops to **6 km/h** (falling), i.e. 2 km/h of hysteresis; braking already started continues to standstill. Rationale: R152 requires operation *from* 10 km/h and allows earlier activation; an activation exactly at 10 km/h made the R152 10 km/h point fragile (a 0.1 km/h dip disabled AEB, Stage 11a finding) and would be random with speed noise; 2 km/h ≈ 5σ of an assumed ego-speed noise of σ ≈ 0.1 m/s (to be confirmed with the Stage 11b sensor values). Not lower than 6 km/h to keep AEB out of creeping / parking manoeuvres (AEB-007). | S3 §5.2.1.3 (above 60 km/h and the 8 / 6 km/h thresholds: design) | Speed sweep 10–60 km/h + Euro NCAP high-speed scenarios; Stage 11a: R_8 (target at 8 km/h), H1 (hysteresis: armed at 12 km/h, slowed to 7 km/h), F4 (stop-and-go 5–15 km/h, no false braking), relay-threshold unit test; on both plant variants |
| AEB-005 | Car-to-car, M1 vehicle, stationary or moving target, conditions of S3 §5.2.1.4 (a)–(d): no impact up to a relative speed of 40 km/h at maximum mass and 42 km/h at mass in running order; above that, maximum relative impact speed 15 km/h at 45, 25 km/h at 50, 30 km/h at 55 and 35 km/h at 60 km/h relative speed (at 42 km/h and maximum mass: 10 km/h). Between listed values the next higher relative speed applies. Test points: stationary target with subject speed 20, 40 (max. mass) / 42 (running order) and 60 km/h; moving target at 20 km/h with subject speed 30 and 60 km/h; start at TTC ≥ 4 s, lateral offset ≤ 0.2 m. | S3 §5.2.1.4 (table for M1), §6.4, §6.5 | AEB scenarios with the S3 §6.4 / §6.5 test points |
| AEB-006 | The driver shall be able to interrupt the collision warning and the emergency braking by a positive action that shows awareness of the situation (e.g. kick-down, operating the direction indicator); the list of these actions shall be documented. | S3 §5.3.1, §5.3.2 | Override test |
| AEB-007 | False reactions shall be minimised: collision warnings minimised and no emergency braking where there is no risk of an imminent collision. Assessment scenarios: (1) left/right turn at an intersection, (2) left/right turn of a forward vehicle, (3) curved road with guard pipes and a stationary object, (4) lane change due to road construction. | S3 §5.1.6, Annex 3 Appendix 2 (scenarios 1–4) | Cut-out / adjacent-lane scenarios + the Annex 3 App. 2 scenarios that can be built in Webots (3, 4) |
| AEB-008 | Arbitration: when AEB requests braking, its request overrides the ACC request (minimum of the two accelerations). | Design | Combined scenarios |
| AEB-009 | A failure warning (constant yellow optical signal) shall be given when a failure prevents the AEB requirements from being met, including non-electrical failures such as sensor blindness or misalignment. **Design (Stage 11b):** the input check uses the same scheme as SM-01 — sensor flag, freshness and ego speed per 20 ms step (ego-speed rate over the elapsed time since the last plausible sample); target data (distance range, target speed ≥ −0.5 m/s) per new radar scan, debounced over 3 bad scans. Open issues for Stage 11c: no distance-jump plausibility check (OI-02) and the fault reaction during emergency braking (OI-04), `docs/radar_model.md` §4. | S3 §5.1.4.1, §5.1.4.1.2, §5.5.4 | Fault injection test (S3 §6.8) |
| AEB-011 | Close-following FCW criterion: in addition to the time-to-collision criterion of AEB-002, the FCW shall be issued when the time gap d / v_ego drops below 0.6 s while the ego is closing in on the in-path target (closing speed > 0.5 m/s), at ego speeds of 10 km/h or more. No FCW shall be issued in steady following at a time gap of 1.0 s (the shortest selectable ACC gap) or more. | Project decision derived from AEB-010 | Stage 10: S7 (FCW before time gap < 0.5 s), steady following at 1.0 s gap with ACC on and off (no FCW), S6 with t_gap 1.0 s (no FCW) |
| AEB-010 | **Stage 10 acceptance criterion, S7 cut-in** (lead at 20 m/s appears 15 m ahead of the ego at 25 m/s, ACC v2 + FCW/AEB active): (a) the FCW is issued before the time gap d / v_ego drops below 0.5 s; (b) no collision; (c) AEB emergency braking does not trigger if ACC alone avoids the collision (no false activation). Context: in Stage 9 ACC v2 alone avoids the collision in S7 with a minimum distance of 5.6 m (time gap below 0.5 s), without takeover request. | Project decision (Stage 9 review); SOTIF TC-04 (`docs/sotif.md`); S3 §5.2.1.1 (FCW before braking), §5.1.6 (false reaction avoidance) | Stage 10: S7 run with ACC v2 + FCW/AEB, logged FCW time vs. time-gap trace, collision check, AEB braking flag = 0 if the ACC-only run of S7 has no collision |

**AEB-007 and the S2 activation (Stage 10 decision).** In S2 (lead braking at −5 m/s², above
the 3.5 m/s² ACC authority) AEB issues the FCW and partial braking although ACC alone avoids the
collision in that run. This is **not a false activation** under AEB-007:
1. AEB-007 / R152 §5.1.6 require avoiding braking "where there is no risk of an imminent
   collision". At the trigger point the risk is real: under the worst-case prediction used by
   AEB (the braking lead continues to a standstill), the deceleration already applied is not
   enough to stop behind it. AEB cannot know that the lead will stop braking at 5 m/s.
2. The R152 false-reaction scenarios (Annex 3 Appendix 2: turning at an intersection, a forward
   vehicle turning, curve with guard pipes and a stationary object, lane change at road
   works) are all **no-risk situations** — targets that leave or are not in the ego path. Their
   counterparts in Stage 10 (F1 target leaves the lane, F2 adjacent-lane car, F3 steady
   following at 1.0 s) give no FCW and no braking.
3. AEB stays independent of ACC: it does not use the ACC request to hold back (HARA A-04,
   common-cause argument: an ACC fault must not also suppress AEB). See `docs/sotif.md` §2.1 (TC-01).

**Robustness risk (re-check in Stage 11).** C1 (car at 10 m/s cuts in 15 m ahead of the ego at
25 m/s, unanticipated, FULL braking at once) is mitigated to a relative impact speed of
29.3 km/h against the 30 km/h value of the R152 table at the next listed relative speed
(55 km/h): only **0.7 km/h margin**. With the Stage 11 brake model (build-up time, real
deceleration below 9 m/s²) this case may exceed the value; re-run C1 in Stage 11 and adjust the
full-braking demand / trigger if needed. (C1 is outside the R152 test conditions, which start at
TTC ≥ 4 s; it is kept as a robustness check.)

Out of the R152 car-to-car requirements, the following are **not modelled** in the simulation and
are listed for completeness: electromagnetic compatibility (§5.1.2, UN R10), electronic
control system safety documentation (§5.1.3, Annex 3), braking system / ABS conformity
(§5.1.7, UN R13-H), initialisation information after 15 s above 10 km/h (§5.1.4.2) and
periodic technical inspection (§5.6).

---

## 7. Validation scenario catalogue

### 7.1 Euro NCAP ACC Car-to-Car (S4, v1.2, July 2026)

All values below are taken from **S4 v1.2**; section numbers and pages refer to that version.
v1.1 is no longer published and is not used. The Car-to-Motorcyclist (§2.2), Car-to-VRU,
Road Features and Auto-Resume parts of the ACC chapter are out of scope for v2.

General rules (S4 §2, pp. 13–15):
- ACC set to the **closest following distance**; indicated ACC set speed = test speed.
- ACC active before the lower of TTC = 10 s or 250 m relative longitudinal distance.
- Only the ACC capability is assessed, where **deceleration ≤ 5 m/s², with a +10 % tolerance
  over a 500 ms running average**. (v0.1 of this document said "acceleration ≥ −5 m/s²"
  without the tolerance and averaging window.)
- Test selection: the manufacturer predicts a colour per test speed; the laboratory tests the
  highest "Green" speed, the highest "Orange" speed and one random speed (CCRs, CCRm); all
  speeds are tested for Cut-in and Cut-out. Impact-speed tolerance ±2 km/h for the colour check.

Scoring (S4 §2 and §2.1, pp. 13–17):
- Colour bands, Car-to-Car: Green = full avoidance, Orange = speed reduction > 15 km/h,
  Grey = speed reduction ≤ 15 km/h.
- Per scenario and test speed: full avoidance by ACC = 1 point; impact-speed reduction
  > 15 km/h by ACC before AEB intervenes = 0.5 point; otherwise 0.
- Car-to-Car total 6 points: longitudinal 4 (CCRs straight 1, CCRs curve 1, CCRm 1, CCRb 1),
  Cut-in 1, Cut-out 1. (ACC Performance total: 15 points.)

| ID | Scenario | Ego (VUT) speed | Target speed | Notes | Source (S4 v1.2) | Verification |
|---|---|---|---|---|---|---|
| NCAP-CCRs | Stationary target, straight road, 50 % impact location | 60–130 km/h, 10 km/h steps | 0 | Needs stationary-target handling (ACC-F-041) | §2.1, §2.1.1, p. 16–17 | Automated scenario run (Stage 12), score per §2.1 |
| NCAP-CCRs-C | Stationary target, **curved road** (first turn of the S-bend), GVT central in lane | 60–130 km/h, 10 km/h steps | 0 | **New in this catalogue** (present in v1.2). Needs curved road (ISO-T-04); automatic speed reduction before the bend allowed if always active | §2.1, §2.1.1, p. 16–17 | Automated scenario run (Stage 12), score per §2.1 |
| NCAP-CCRm-20 | Moving target, straight, 50 % impact location | 60–130 km/h, 10 km/h steps | 20 km/h | | §2.1, §2.1.2, p. 16–17 | Automated scenario run (Stage 12), score per §2.1 |
| NCAP-CCRm-60 | Moving target, straight, 50 % impact location | 70–130 km/h, 10 km/h steps | 60 km/h | | §2.1, §2.1.2, p. 16–17 | Automated scenario run (Stage 12), score per §2.1 |
| NCAP-CCRb | Braking target, straight, 50 % impact location | 55 km/h | 50 km/h, then −4 m/s² | ACC at closest gap | §2.1, §2.1.3, p. 16–17 | Automated scenario run (Stage 12), score per §2.1 |
| NCAP-CUTIN-1 | Cut-in, lane change ends at TTC = 0.00 s (GVT rear centre in the middle of the VUT lane) | 50 km/h | 10 km/h | Full lane change 3.5 m; lateral acceleration 0.5 m/s², change length 14.5 m, turning radius 15 m | §2.1.4, p. 18 | Automated scenario run (Stage 12), score per §2.1 |
| NCAP-CUTIN-2 | Cut-in, lane change ends at TTC = 1.50 s | 120 km/h | 70 km/h | Full lane change 3.5 m; lateral acceleration 1.5 m/s², change length 60.0 m, turning radius 250 m | §2.1.4, p. 18 | Automated scenario run (Stage 12), score per §2.1 |
| NCAP-CUTOUT-1 | Cut-out: lead (SOV) starts its lane change at TTC = 3.00 s to a stationary GVT, which is revealed | 70 km/h | lead 50 km/h, GVT 0 | SOV lane change 3.5 m: lateral acceleration 1.5 m/s², change length 44.0 m, radius 130 m; no indicator; path deviation ±0.2 m | §2.1.5, p. 18 | Automated scenario run (Stage 12), score per §2.1 |
| NCAP-CUTOUT-2 | Cut-out at TTC = 3.00 s, stationary GVT revealed | 90 km/h | lead 70 km/h, GVT 0 | SOV lane change 3.5 m: lateral acceleration 1.5 m/s², change length 60.0 m, radius 250 m | §2.1.5, p. 18 | Automated scenario run (Stage 12), score per §2.1 |

Note: the lane-change parameters were confirmed by the project owner against the S4 v1.2
tables on p. 18 (2026-11-05): cut-in TTC 0.00 s → 0.5 m/s², 14.5 m, R 15 m; cut-in
TTC 1.50 s → 1.5 m/s², 60.0 m, R 250 m; cut-out 70 km/h → 44.0 m, R 130 m; cut-out
90 km/h → 60.0 m, R 250 m (lateral acceleration 1.5 m/s² for both cut-outs).

Note: with a 3.5 m/s² ACC limit, high-speed CCRs cannot all be avoided by ACC alone;
that is exactly where AEB (§6) takes over. The report shall show which scenarios ACC
avoids alone and which need AEB.

### 7.2 ISO 15622 test procedures (S1 §7)

The ISO 15622 test procedures are in the paid part of the standard; the two free texts
(S3, S4) do not resolve the open values below.

| ID | Test | Status | Source | Verification |
|---|---|---|---|---|
| ISO-T-01 | Automatic "stop" capability (FSRA) | Phase B; a_stopping value [VERIFY] | S1 §7.3 | Automated scenario run (Stage 11+), pass/fail per S1 §7.3 |
| ISO-T-02 | Target acquisition range | Needs radar model (§4) | S1 §7.4 [VERIFY clause] | Automated scenario run with radar model (Stage 11+) |
| ISO-T-03 | Target discrimination (two vehicles, correct one followed) | Needs multi-lane world + radar model | S1 §7.5 [VERIFY clause], §6.2.3.3 | Automated scenario run in multi-lane world (Stage 12) |
| ISO-T-04 | Curve capability | Needs a curved road in Webots; also needed by NCAP-CCRs-C | S1 §7 [VERIFY clause] | Automated scenario run on curved road (Stage 12) |

### 7.3 v1 scenarios kept as regression tests

S1–S7 from Stage 6 remain as regression tests, re-run with the v2 controller.
Expected changes: lower peak decelerations (≤ 3.5 m/s²), longer transients, and in S7
(cut-in) the FCW plus AEB take over instead of "CRITICAL".

---

## 8. Functional safety (ISO 26262-aligned – S5)

### 8.1 Hazard list (rated in `docs/hara.md` v1.0, reviewed, conditionally approved)

| ID | Malfunction | Example hazardous event |
|---|---|---|
| H-01 | Unintended acceleration | Ego accelerates into the lead vehicle |
| H-02 | Unintended or excessive deceleration | Rear-end collision by the following vehicle |
| H-03 | Unexpected loss / interruption of ACC deceleration due to a fault (nominal authority limit and late takeover → `docs/sotif.md` TC-01, TC-02) | Collision with the lead vehicle |
| H-04 | Unintended activation / failure to deactivate (brake override ignored) | Driver loses control authority |
| H-05 | Wrong target selection due to a fault (perception limits → `docs/sotif.md` TC-03 to TC-06) | Brakes for an adjacent-lane car, or ignores the in-lane car |
| H-06 | Loss of driver information (wrong state shown) – indirect contributor | Driver over-relies on ACC |

Only malfunctions (E/E faults) are rated in the HARA (ISO 26262). Functional insufficiencies
(hazards without a fault) are analysed in `docs/sotif.md` (ISO 21448).

**ASIL:** each hazardous event is rated by Severity (S0–S3), Exposure (E0–E4) and
Controllability (C0–C3); the ASIL comes from the table in ISO 26262-3. The ratings must be
argued in the HARA document. Do **not** copy an ASIL from another project.

### 8.2 Candidate safety goals (to be confirmed by the HARA)

Matches the **reviewed HARA v1.2** (`docs/hara.md`, reviewed 2026-11-05, conditionally
approved). ASILs are final, subject to the approval conditions of `docs/hara.md` §6.2:
**C-01 CLOSED** (Stage 11a, 2026-11-17): A-07 brake-arbitration limit confirmed with the dynamic
vehicle model — ACC request forced to −9 m/s² → achieved deceleration 5.00 / 4.99 / 4.99 m/s² at
50 / 90 / 130 km/h (ACC-V-004 criterion ≤ 5.0 over 0.5 s, ≤ 5.2 instantaneous), AEB −9 m/s²
unlimited; SG-02 stays ASIL B. Still open: **C-02** severity thresholds checked against
ISO 26262-3 Annex B, **C-03** FTTI defined per safety goal (Stage 11c, `docs/safety_concept.md`).

| ID | Safety goal | Safe state | Source | Verification |
|---|---|---|---|---|
| SG-01 | Avoid an acceleration request higher than the requested acceleration plus tolerance, and any acceleration request when no acceleration is required. (H-01, H-04; **ASIL C**) | ACC OFF, acceleration request ramped to 0, driver informed | HARA v1.0 (docs/hara.md) | Fault injection on the controller output + review of SM-02 / SM-03 |
| SG-02 | Avoid a deceleration request beyond the ACC authority (ACC-F-020), and any deceleration request without a valid in-path target, unless AEB requests braking. (H-02, H-05a; **ASIL B** — relies on A-07 / ACC-V-004, C-01 closed in Stage 11a) | ACC OFF with takeover request, deceleration ramped to 0 within the jerk limit | HARA v1.0 (docs/hara.md), condition C-01 | Max-decel monitor in all scenarios + fault injection (false target) |
| SG-03 | Ensure that a brake-pedal action always deactivates ACC (to STANDBY) and removes any ACC acceleration request. (H-04; **ASIL C**) | ACC STANDBY | HARA v1.0 (docs/hara.md) | Override tests in every ACC state + state-machine coverage |
| SG-04 | Avoid displaying an ACC state, set speed, time gap or target status that differs from the actual one; inform the driver of every state change and failure. (H-06, indirect contributor; **ASIL B**) | Warning shown, ACC OFF | HARA v1.0 (docs/hara.md) | HMI signal consistency check (display vs. internal state) in all scenarios + fault injection |
| SG-05 | Avoid an unexpected loss or reduction of the ACC deceleration request while deceleration is still required; if ACC can no longer decelerate because of a fault, issue a takeover request. (H-03; **ASIL C**) | Takeover request; deceleration request held, then ramped out only after driver takeover or ACC OFF | HARA v1.0 (docs/hara.md) | Fault injection during deceleration phases (S2, NCAP-CCRb): interrupted / frozen / reduced deceleration request → detection, takeover request, no unexpected loss of deceleration |
| SG-06 | Avoid selecting a target other than the closest in-path vehicle as a consequence of a fault (corrupted, stale or swapped target data, fault in the selection logic). (H-05; **ASIL C**) | Takeover request, fall back to speed control without acceleration step | HARA v1.0 (docs/hara.md) | Fault injection on target data (corrupted, stale, swapped IDs) in multi-target scenarios (ISO-T-03, cut-in / cut-out) → detection and safe reaction |

### 8.3 Safety mechanisms (software level)

Verification methods added in v0.2 (proposal, to be reviewed).

| ID | Mechanism | Source | Verification |
|---|---|---|---|
| SM-01 | Input plausibility: range, rate and freshness checks on every input (timeout already exists in v1 at 0.5 s). **Stage 11b design (radar cycle 72 ms):** ego-speed range and freshness are checked every 20 ms step, the ego-speed rate over the elapsed time since the last plausible sample (\|v − v_ref\| ≤ 15 m/s² × (t − t_ref); a single noisy step during hard braking no longer latches a fault); target data (distance range, target speed ≥ −0.5 m/s, distance rate over the real time between scans) are checked only on a new radar measurement (scan flag `meas_new`) and debounced over 3 consecutive bad **scans**. The −0.5 m/s tolerance (≈ 8 σ of the target-speed measurement: ego 0.05 + relative ≈ 0.03 m/s) lets a stationary target pass; without it the radar noise around 0 m/s gave false faults (Stage 11b finding). | Design (SG-01..SG-05) | Fault injection: out-of-range, rate-violating and stale inputs; check detection and reaction |
| SM-02 | Output limiter independent of the control law: acceleration, deceleration and jerk limits from §3.3. | Design (SG-01, SG-02) | Unit tests of the limiter with requests beyond the limits + limit monitor in all scenarios |
| SM-03 | Degradation: on any failure → takeover request, ramp the request to 0 (no step), then ACC OFF. | Design (all SGs) | Fault injection: check takeover request, ramp (jerk ≤ limit) and final OFF state |
| SM-04 | State-machine monitor: illegal transitions are impossible by design and tested. | Design (SG-03, SG-04) | Stateflow design review + transition coverage + negative tests (illegal transition requests) |
| SM-05 | Alive counter / sequence check on the command interface (ROS 2 test bench, then AUTOSAR E2E in production). | Design (SG-01..SG-05) | Fault injection on the interface: frozen counter, skipped and repeated messages |

### 8.4 Software process artefacts

| Artefact | Tool (already installed) |
|---|---|
| Requirements with IDs and links to model elements and tests | Requirements Toolbox |
| Model guideline checks (MAB, ISO 26262 checks) | Simulink Check (Model Advisor) |
| Requirements-based test cases and test reports | Simulink Test |
| Structural coverage at model and code level (MC/DC target, see §12 Stage 14) | Simulink Coverage [VERIFY targets per ASIL in ISO 26262-6] |
| Code generation | Embedded Coder |
| Back-to-back testing model vs generated code (SIL) | Simulink Test + Embedded Coder |
| Traceability matrix requirement → design → test → result | Requirements Toolbox report |
| AUTOSAR architecture model, ARXML | System Composer + AUTOSAR Blockset |
| CAN interface, DBC | Vehicle Network Toolbox |
| Formal proof of safety properties | Simulink Design Verifier |
| Source code vs. model review | Simulink Code Inspector |
| **Not available:** static code analysis / run-time error proof (Polyspace), tool qualification kit (IEC Certification Kit) | — (limitations, see §11) |

---

## 9. SOTIF and cybersecurity

- **SOTIF (ISO 21448):** list the triggering conditions (sensor noise, dropout, cut-in,
  cut-out, adjacent-lane target, curve, heavy braking lead) and cover each one with at
  least one scenario in §7. Report residual risk qualitatively. → `docs/sotif.md` (DRAFT,
  TC-01 to TC-09), which also takes the functional-insufficiency part of H-03 and H-05.
- **Cybersecurity (ISO/SAE 21434):** out of scope for the simulation. The ROS 2 test bench
  is not a vehicle network. Document this as a limitation; mention SROS2 (ROS 2 security)
  for the test bench and AUTOSAR SecOC for production.

---

## 10. Software architecture and AUTOSAR (S8, S9)

Verification methods added in v0.2 (proposal, to be reviewed).

| ID | Requirement | Source | Verification |
|---|---|---|---|
| SW-001 | `acc_controller` shall be an AUTOSAR Classic Software Component with sender-receiver ports for every input and output of §2. | S8 | ARXML review (ports vs. §2 interface list) |
| SW-002 | One periodic runnable at 20 ms (current controller rate). | S8, design | ARXML review + generated code inspection (runnable period) |
| SW-003 | Generated C code: fixed-point or single precision justified; no dynamic memory; MISRA C:2012 checked (Embedded Coder MISRA settings + Model Advisor). | S9, S10 | Model Advisor report + MISRA check report + code inspection (no malloc) |
| SW-004 | ARXML exported and versioned in Git. | S8 | Git review (ARXML committed and tagged with the release) |
| SW-005 | The ROS 2 test bench calls the same model (MIL) and the same generated code (SIL), so results can be compared back-to-back. | Design | SIL back-to-back test report (MIL vs. SIL within tolerance) |

---

## 11. Not achievable in this project (documented limitations)

- Certification / homologation by an accredited body.
- ISO 26262 confirmation measures (independent reviews, audit, assessment) and safety case approval.
- Tool qualification (ISO 26262-8).
- Hardware: real ECU, real radar, HIL bench, vehicle and track tests.
- Field validation (large-scale road driving) and production-line testing.

---

## 12. Roadmap and exit criteria

| Stage | Content | Exit criterion |
|---|---|---|
| 8 | Requirements in Requirements Toolbox (this document), HARA, safety goals | Every requirement has an ID, a source and a verification method |
| 9 | ACC v2 controller: state machine (Stateflow), driver inputs, ISO limits, jerk limiter, takeover request | All §3 requirements linked to model elements; v1 scenarios re-run; limits never exceeded |
| 10 | AEB/FCW function and arbitration | AEB-001…008 verified in scenarios |
| 11 | Radar model + longitudinal dynamics model | §4 and §5 implemented; regression scenarios still pass |
| 12 | Euro NCAP ACC scenario catalogue (lane change / cut-in / cut-out in Webots) | §7.1 run automatically; results table produced |
| 13 | **AUTOSAR architecture and code.** AUTOSAR architecture model (System Composer + AUTOSAR Blockset) with the software components ACC, AEB and ESC and the BSW Diagnostic Event Manager (Dem) blocks for fault reporting (SM-01..SM-04, AEB-009); CAN interface defined in a DBC file and simulated with Vehicle Network Toolbox; code generation (Embedded Coder, AUTOSAR Classic), MISRA C:2012 and guideline checks (Simulink Check / Model Advisor); source-to-model review with Simulink Code Inspector | Architecture model with ACC, AEB, ESC and Dem; ARXML + C code + DBC in Git; clean Model Advisor report (MAB + ISO 26262 checks); Code Inspector report with no open findings (or each justified) |
| 14 | **Verification.** Requirements-based tests (Simulink Test), formal proofs of SG-01, SG-03 and SG-05 properties with Simulink Design Verifier, structural coverage including MC/DC (Simulink Coverage, model and code), SIL back-to-back, traceability report (Requirements Toolbox) | 100 % requirements covered by tests; Design Verifier: SG-01 / SG-03 / SG-05 properties proven valid (or counterexamples analysed and fixed); MC/DC coverage report with every gap justified; MIL = SIL within tolerance; traceability report |

**Tool limitations for Stages 13–14:** Polyspace (static analysis / proof of absence of
run-time errors) and the IEC Certification Kit (ISO 26262 tool qualification) are **not
available**. Consequences: no Polyspace evidence for the generated code (MISRA is checked at
model level and by the Embedded Coder settings only), and no qualified tool chain (§11, tool
qualification already listed as not achievable).
