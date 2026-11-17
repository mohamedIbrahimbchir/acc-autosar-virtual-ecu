# ACC v2 – Hazard Analysis and Risk Assessment (HARA)

| Field | Value |
|---|---|
| Document ID | ACC-HARA-001 |
| Version | 1.2 |
| Status | **REVIEWED – conditionally approved** (open conditions C-02, C-03 in §6; C-01 closed in v1.2) |
| Item | ACC function of a passenger car (M1), longitudinal control only (item definition: `docs/requirements_v2.md` §2) |
| Method | ISO 26262-3:2018 clause 6 (hazard analysis and risk assessment), aligned process only (see `requirements_v2.md` §0) |
| Prepared by | Claude (AI assistant), on request of the project owner |
| Reviewed by | Mohamed Ibrahim Bchir (project owner) |
| Review date | 2026-11-05 |
| Approved (final) | Yes, conditional on C-02 and C-03 (§6); C-01 closed in v1.2 |

| Version | Date | Change |
|---|---|---|
| 0.1 | 2026-11-05 | First draft, ratings proposed |
| 0.2 | 2026-11-05 | Review comments of the project owner: malfunctions (ISO 26262) separated from functional insufficiencies (ISO 21448, moved to `docs/sotif.md`) for H-03 and H-05; H-06 re-rated as an indirect contributor; external-measure assumption A-07 added for H-02 (with ACC-V-004); SG-05 / SG-06 rewritten |
| 1.2 | 2026-11-17 | **C-01 closed:** ACC-V-004 verified with the dynamic vehicle model (Stage 11a, `tests/stage11a_run.m`): ACC request forced to −9 m/s² at 50 / 90 / 130 km/h → achieved deceleration 5.00 / 4.99 / 4.99 m/s² (instantaneous and over 0.5 s, criterion ≤ 5.2 / ≤ 5.0); AEB request of −9 m/s² passes unlimited (9.00 m/s² achieved). A-07 confirmed; H-02 and SG-02 stay ASIL B (no longer conditional). No rating changed |
| 1.1 | 2026-11-17 | Note on A-07 / H-02 (project owner decision): the C-01 pass criterion of ACC-V-004 allows an achieved deceleration of up to 5.2 m/s² instantaneous (≤ 5.0 m/s² over 0.5 s); the H-02 S2 argument is checked at 5.2 m/s² and still holds. No rating changed |
| 1.0 | 2026-11-05 | Review closed: all S/E/C ratings accepted with the conservative options (H-05 E4, H-06 C2, H-03 C2); A-07 accepted as a conditional assumption; AEB not credited; remaining open items turned into approval conditions C-01 to C-03 |

> **Status of this document.** The ratings below were proposed with their justification,
> then reviewed and accepted by the project owner. Where the review had a choice between two
> defensible ratings, the more conservative one was kept. Ratings are argued for this project
> only and are not copied from another project (`requirements_v2.md` §8.1). This is an
> ISO 26262-aligned analysis for an educational project, not a certified safety analysis.

---

## 1. Assumptions and scope

**Scope rule.** This HARA covers **malfunctioning behaviour** of the item, i.e. hazards
caused by E/E faults (hardware or software failures, corrupted or lost data). Hazards that
occur **without any fault**, because the intended function has limits (ACC authority, takeover
timing, perception limits), are functional insufficiencies and are handled in
`docs/sotif.md` (ISO 21448).

| ID | Assumption |
|---|---|
| A-01 | ACC is a driver-assistance function (SAE level 1). The driver is responsible for monitoring the traffic and can intervene at any time with brake pedal, accelerator pedal and steering. |
| A-02 | Operational design domain (`requirements_v2.md` §2): motorways and expressways, free-flowing and congested traffic, dry road. Speeds up to 130 km/h; ACC set speed up to 130 km/h. |
| A-03 | ACC authority after the v2 limits: deceleration ≤ 3.5–5 m/s² (speed-dependent), acceleration ≤ 2 m/s² (ACC-F-020, ACC-F-021). A malfunction of the ACC item can request values beyond these limits; what reaches the vehicle depends on A-07. Powertrain capability ≈ +3 m/s², brake capability ≈ −9 m/s² (ACC-V-003). |
| A-04 | AEB (`requirements_v2.md` §6) is a separate item. It is **not** credited as a risk-reducing measure in this HARA (review decision: conservative). It may be credited later as an external measure, with justification, in the functional safety concept. |
| A-05 | The HARA rates the item without its own safety mechanisms (SM-01..SM-05), as required by ISO 26262-3. |
| A-06 | Typical following gap in the ODD: selectable time gaps 1.0–2.2 s (`requirements_v2.md` §3.2). Worst case for the analysis: 1.0 s (worst credible case, because 1.0 s is a selectable setting). |
| A-07 | **External measure (H-02), accepted with condition C-01 — confirmed, C-01 closed in v1.2 (§6.2).** The brake arbitration of the vehicle (ESC / brake control unit, a separate item, not developed here) limits every deceleration request coming from ACC to the ACC authority, **≤ 5 m/s²**, whatever ACC requests. AEB has its own, separate brake request path that is not subject to this limit. This assumption is a requirement on the other item: **ACC-V-004** (`requirements_v2.md` §5), verified in Stage 11. If the verification fails, H-02 is re-rated to ASIL C (see sensitivity in §4). **Note (v1.1):** the verification criterion of ACC-V-004 is an *achieved* deceleration ≤ 5.0 m/s² averaged over 0.5 s and ≤ 5.2 m/s² instantaneous (tolerance of the ESC road-load estimate); see the H-02 note in §4 for why S2 still holds at 5.2 m/s². |

## 2. Rating scales used

Short form of the ISO 26262-3 scales (the full definitions and examples are in ISO 26262-3,
Tables 1–3 and Annex B, paid standard):

| Class | Severity S | Exposure E (here: time fraction or frequency of the operational situation) | Controllability C |
|---|---|---|---|
| 0 | No injuries | Incredible | Controllable in general |
| 1 | Light and moderate injuries | Very low probability | Simply controllable (≥ 99 % of drivers) |
| 2 | Severe and life-threatening injuries (survival probable) | Low probability (< 1 % of driving time) | Normally controllable (≥ 90 % of drivers) |
| 3 | Life-threatening injuries (survival uncertain), fatal injuries | Medium probability (1–10 % of driving time) | Difficult to control or uncontrollable (< 90 % of drivers) |
| 4 | – | High probability (> 10 % of driving time, or occurs during almost every drive) | – |

Severity reference used for collisions (engineering rule of thumb, see condition C-02):
car-to-car rear-end impact with relative speed below about 20 km/h → S1; about 20–40 km/h → S2;
above about 40 km/h → S3.

ASIL determination (ISO 26262-3, Table 4). For S1–S3, E1–E4, C1–C3 the table is equivalent to
the sum rule `S + E + C`: 10 → ASIL D, 9 → C, 8 → B, 7 → A, ≤ 6 → QM. Any S0, E0 or C0 → QM.
The table itself is used; the sum is only a cross-check.

## 3. Operational situations

| ID | Operational situation | Exposure argument |
|---|---|---|
| OS-01 | Motorway, ACC ACTIVE, FOLLOWING a lead vehicle at 80–130 km/h, gap 1.0–2.2 s | ACC is used for most of the motorway driving and following a vehicle is the normal case → > 10 % of driving time for an ACC user |
| OS-02 | Motorway, ACC ACTIVE and decelerating: lead vehicle decelerates or ego approaches a slower vehicle | ACC deceleration phases happen several times during almost every motorway drive |
| OS-03 | Congested traffic (stop and go), ACC ACTIVE (FSRA), 0–60 km/h | Frequent in daily commuting, but a smaller share of the total time than OS-01 |
| OS-04 | ACC ACTIVE, driver presses the brake pedal (to cancel ACC or because of a hazard) | Brake pedal use while ACC is active occurs during almost every drive with ACC |
| OS-05 | Motorway, ACC ACTIVE, at least one vehicle in an adjacent lane while the in-lane lead requires braking | Adjacent-lane traffic is almost always present on a motorway, and approach / braking phases occur on almost every drive |
| OS-06 | Motorway, ACC shown ACTIVE to the driver while it is not controlling (OFF, STANDBY or no target), and a slower vehicle ahead requires braking | Requires the coincidence of an approach situation (frequent) with a period in which the driver relies on the display instead of the road (see H-06) |

## 4. Hazardous events and ratings (validated)

| Hazard | Hazardous event (malfunction × situation) | S | Justification S | E | Justification E | C | Justification C | ASIL |
|---|---|---|---|---|---|---|---|---|
| H-01 Unintended acceleration | In OS-01 a fault makes ACC request acceleration that was not needed (up to the powertrain maximum, ~3 m/s²) while following at a 1.0 s gap; ego closes on the lead and hits it. | S3 | At 100 km/h with a 1.0 s gap (≈ 28 m), a constant +3 m/s² relative acceleration gives an impact after ≈ 4.3 s at a relative speed of ≈ 47 km/h, above the ≈ 40 km/h S3 threshold. | E4 | OS-01 is > 10 % of driving time for an ACC user. | C2 | The acceleration builds up over several seconds and is felt; most drivers brake (which also cancels ACC if SG-03 holds) or steer. Not "simply controllable" (C1) because at a 1.0 s gap the time to react is short and the driver may be relaxed by the assistance. | **C** |
| H-02 Unintended or excessive deceleration | In OS-01 a fault makes ACC request braking without reason, or harder than needed; with A-07 the deceleration that reaches the vehicle is limited to ≤ 5 m/s². The following vehicle hits the ego (rear-end). | S2 | **Relies on A-07 (external measure).** The ego decelerates at most 5 m/s², comparable to firm normal braking. A follower at a typical gap that brakes in reaction reaches a relative impact speed in the 20–40 km/h band in the worst case; rear impacts in this band mostly cause severe but survivable injuries (e.g. whiplash) → S2. S3 not chosen because both cars move in the same direction, the follower decelerates too, and the ego deceleration is bounded. | E4 | Driving with a follower behind during ACC use is > 10 % of driving time. | C2 | Controllability lies mainly with the follower (other traffic participant) and with the ego driver, who can press the accelerator to override (ACC-F-031). With typical following gaps ≥ 1 s and a bounded 5 m/s² deceleration most followers avoid the impact; an unexpected braking without visible reason is not controllable by all followers → C2, not C1. | **B** (C-01 closed in v1.2) |
| H-03 Unexpected loss / interruption of ACC deceleration | In OS-02 ACC is decelerating because the lead brakes or ego approaches a slower vehicle; a fault makes ACC stop or reduce its deceleration request while deceleration is still needed, **without a takeover request**; ego hits the lead. *(Nominal authority limits and late takeover requests are functional insufficiencies → `docs/sotif.md`, TC-01 / TC-02.)* | S3 | Relative speeds of 40 km/h or more are typical in deceleration phases on the motorway (e.g. 130 km/h towards an 80 km/h truck, or a braking lead). | E4 | ACC deceleration phases occur during almost every motorway drive (frequency-based E4). | C2 | The loss of deceleration is felt (the car stops slowing down) and the driver is monitoring (A-01), but the reaction is later than without ACC because the driver expected ACC to continue braking; with a 1.0 s gap and a braking lead more than 1 % of drivers may not avoid the impact → C2. **Review decision:** C1 (ASIL B) was considered and rejected; C2 kept as the conservative rating. | **C** |
| H-04 Unintended activation / failure to deactivate (brake override ignored) | In OS-04 the driver brakes, but because of a fault ACC stays active and keeps requesting acceleration (up to the powertrain maximum) or re-accelerates; the braking distance becomes longer and ego hits the vehicle or obstacle the driver braked for. Also covers ACC activating by itself and accelerating towards the set speed. | S3 | The driver typically brakes because of a hazard ahead; a longer stopping distance at motorway speed gives an impact well above 40 km/h in the worst case. | E4 | Pressing the brake pedal while ACC is active happens during almost every drive with ACC. | C2 | The service brake can overpower the engine torque, so a driver who brakes harder still stops the car; but the vehicle reaction is unexpected and the stopping distance longer → normally controllable (C2), not simply (C1). | **C** |
| H-05 Wrong target selection due to a fault | In OS-05 a fault (corrupted, stale or swapped target data, or a fault in the target-selection logic) makes ACC (a) follow a vehicle in the adjacent lane and brake without reason, or (b) ignore the in-lane vehicle that requires braking. *(Wrong target selection without a fault — perception limits at curves, cut-in, cut-out, offset targets — is a functional insufficiency → `docs/sotif.md`, TC-03 to TC-06.)* | S3 | Worst case is (b), same consequence as H-03 (impact ≥ 40 km/h). Case (a) alone would be S2 (like H-02, bounded by A-07). | E4 | For a fault, the relevant situation is "another vehicle is present in an adjacent lane while the in-lane lead requires braking" (OS-05), which occurs on almost every motorway drive. The v0.1 argument for E3 (ambiguous target situations are rarer) is a perception argument and belongs to SOTIF. **Review decision:** E4 accepted. | C2 | Same argument as H-03 for (b): the driver notices the missing deceleration, but late; for (a) same as H-02. | **C** |
| H-06 Loss of driver information (wrong state shown) – indirect contributor | In OS-06 a fault makes the display show ACC ACTIVE / target detected while ACC is OFF, STANDBY or has no target; the driver relies on ACC to brake and hits the slower vehicle. | S3 | Same consequence as H-03 if the collision happens. | E3 | A wrong display is not hazardous by itself: it only contributes to a hazard when it coincides with (1) an approach to a slower vehicle that requires braking and (2) a driver who relies on the display instead of watching the road. The display fault is persistent, but the combined situation in which the driver's behaviour depends on the shown state is a smaller share of the driving time than plain approach situations → E3 (1–10 %). | C2 | Arguments for C1: the display is secondary information; the primary cue — the vehicle does not decelerate while the gap closes — is the same as in manual driving, and the driver must monitor the road (A-01). Arguments for C2: drivers who trust the display may be distracted (complacency), so the reaction can come later than in manual driving; at a 1.0 s gap this can exceed the available time for more than 1 % of drivers. **Review decision:** C2 kept (conservative). | **B** |

**Cross-check (sum rule):** H-01 3+4+2 = 9 → C · H-02 2+4+2 = 8 → B · H-03 3+4+2 = 9 → C ·
H-04 3+4+2 = 9 → C · H-05 3+4+2 = 9 → C · H-06 3+3+2 = 8 → B. All consistent with Table 4.

**Note on H-02 at 5.2 m/s² (v1.1).** The C-01 criterion allows short peaks of 5.2 m/s² of
achieved deceleration (0.5 s average still ≤ 5.0 m/s²). The S2 argument holds: 5.2 m/s² is still
below emergency-level braking (≈ 9 m/s²) and only 4 % above the 5 m/s² used in the rating; for a
follower reacting after 1.0 s at a 1.0 s gap, the extra 0.2 m/s² during a peak changes the
relative impact speed by less than 1 km/h, which does not move the event out of the 20–40 km/h
band of S2. The rating S2 / E4 / C2 → ASIL B is unchanged.

**Sensitivity (kept for traceability):**
- **H-02 depends on A-07.** Without the brake-arbitration limit, a faulty ACC request can reach
  the full brake capability (≈ 9 m/s², emergency-level braking without reason). The follower
  then has much less time, relative impact speeds above 40 km/h become plausible → **S3**,
  and 3+4+2 = 9 → **ASIL C**. This was condition C-01, closed in v1.2 (A-07 verified).
- H-03: C1 instead of C2 would give ASIL B (rejected in the review).
- H-05: E3 instead of E4 would give ASIL B (rejected in the review).
- H-06: C1 would give ASIL A (rejected in the review).
- H-01: S2 instead of S3 (worst-case gap 1.5 s instead of 1.0 s) would give ASIL B (rejected:
  1.0 s is a selectable gap, so it is a credible worst case).

## 5. Safety goals (validated)

| ID | Safety goal | Hazards | ASIL | Safe state |
|---|---|---|---|---|
| SG-01 | Avoid an acceleration request higher than the requested acceleration plus tolerance, and any acceleration request when no acceleration is required. | H-01, H-04 (unintended activation part) | C | ACC OFF, acceleration request ramped to 0, driver informed |
| SG-02 | Avoid a deceleration request beyond the ACC authority (ACC-F-020), and any deceleration request without a valid in-path target, unless AEB requests braking. | H-02, H-05 (a) | B (C-01 closed in v1.2) | ACC OFF with takeover request, deceleration request ramped to 0 within the jerk limit |
| SG-03 | Ensure that a brake-pedal action always deactivates ACC (to STANDBY) and removes any ACC acceleration request. | H-04 | C | ACC STANDBY |
| SG-04 | Avoid displaying an ACC state, set speed, time gap or target status that differs from the actual one; inform the driver of every state change and failure. | H-06 | B | Warning shown, ACC OFF |
| SG-05 | Avoid an unexpected loss or reduction of the ACC deceleration request while deceleration is still required; if ACC can no longer decelerate because of a fault, issue a takeover request. | H-03 | C | Takeover request (audible + visual); deceleration request held, then ramped out only after the driver has taken over or the safe state ACC OFF is reached |
| SG-06 | Avoid selecting a target other than the closest in-path vehicle as a consequence of a fault (corrupted, stale or swapped target data, fault in the selection logic). | H-05 | C | Takeover request, fall back to speed control without acceleration step (ACC-S-004) |

The fault tolerant time interval (FTTI) of each safety goal is **not yet defined** (condition C-03).

## 6. Review decisions and approval conditions

### 6.1 Decisions taken in the review (2026-11-05)

| # | Open point (v0.2) | Decision |
|---|---|---|
| 1 | Validate every S, E, C rating | All ratings of §4 accepted as written |
| 2 | A-07 (brake arbitration limit) | Accepted as an assumption on another item; H-02 kept at ASIL B **conditionally** (C-01) |
| 3 | H-05 exposure, H-06 controllability | H-05 = E4 (ASIL C); H-06 = C2 (ASIL B). Conservative options kept |
| 4 | Credit AEB as an external measure | **No** in this HARA (A-04). To be reconsidered in the functional safety concept |
| 5 | Severity thresholds vs. ISO 26262-3 Annex B | Cannot be closed without the paid standard → condition C-02 |
| 6 | FTTI per safety goal | Needs the Stage 11 vehicle model → condition C-03 |

### 6.2 Approval conditions (open)

| ID | Condition | Closed when | If it fails |
|---|---|---|---|
| C-01 | A-07 is confirmed: the brake arbitration limits ACC deceleration requests to ≤ 5 m/s² while AEB requests pass unlimited | ACC-V-004 passes its Stage 11 fault-injection test | H-02 → S3 → ASIL C; SG-02 → ASIL C |
| C-02 | The collision severity thresholds of §2 (≈ 20 / 40 km/h) are checked against ISO 26262-3 Annex B | Access to ISO 26262-3 (university library) and comparison done | Re-rate the affected S values and re-derive the ASILs |
| C-03 | FTTI defined for SG-01 to SG-06 | Functional safety concept, after the Stage 11 vehicle model | — (needed before the technical safety concept) |

**Status of the conditions (v1.2):** **C-01 CLOSED** (2026-11-17, Stage 11a): with the dynamic
vehicle model the achieved deceleration is 5.00 / 4.99 / 4.99 m/s² at 50 / 90 / 130 km/h while
ACC requests −9 m/s² (ACC-V-004 criterion: ≤ 5.0 m/s² over 0.5 s, ≤ 5.2 m/s² instantaneous),
and AEB requests reach 9.00 m/s² (unlimited). Evidence: `results/stage11a/stage11a_summary.csv`,
`results/stage11a/c01_decel.png`. Limitation: verified in MIL simulation with an assumed ESC
model (`docs/vehicle_model.md`), not on a real ESC (`requirements_v2.md` §0 / §11).
**C-02** and **C-03** remain open.
