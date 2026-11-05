# ACC v2 – Hazard Analysis and Risk Assessment (HARA)

| Field | Value |
|---|---|
| Document ID | ACC-HARA-001 |
| Version | 0.2 |
| Status | **DRAFT – ratings proposed, not validated** |
| Item | ACC function of a passenger car (M1), longitudinal control only (item definition: `docs/requirements_v2.md` §2) |
| Method | ISO 26262-3:2018 clause 6 (hazard analysis and risk assessment), aligned process only (see `requirements_v2.md` §0) |
| Prepared by | Claude (AI assistant), on request of the project owner |
| Reviewed by | |
| Review date | |
| Approved (final) | No |

| Version | Date | Change |
|---|---|---|
| 0.1 | 2026-11-05 | First draft, ratings proposed |
| 0.2 | 2026-11-05 | Review comments of the project owner: malfunctions (ISO 26262) separated from functional insufficiencies (ISO 21448, moved to `docs/sotif.md`) for H-03 and H-05; H-06 re-rated as an indirect contributor; external-measure assumption A-07 added for H-02 (with ACC-V-004); SG-05 / SG-06 rewritten |

> **Status of this document.** Every Severity, Exposure and Controllability rating below is a
> *proposal* with its justification. Each rating must be reviewed, changed if needed and
> validated by the project owner before this HARA is marked final. Ratings are argued for this
> project only and are not copied from another project (`requirements_v2.md` §8.1).

---

## 1. Assumptions and scope

**Scope rule (v0.2).** This HARA covers **malfunctioning behaviour** of the item, i.e. hazards
caused by E/E faults (hardware or software failures, corrupted or lost data). Hazards that
occur **without any fault**, because the intended function has limits (ACC authority, takeover
timing, perception limits), are functional insufficiencies and are handled in
`docs/sotif.md` (ISO 21448).

| ID | Assumption |
|---|---|
| A-01 | ACC is a driver-assistance function (SAE level 1). The driver is responsible for monitoring the traffic and can intervene at any time with brake pedal, accelerator pedal and steering. |
| A-02 | Operational design domain (`requirements_v2.md` §2): motorways and expressways, free-flowing and congested traffic, dry road. Speeds up to 130 km/h; ACC set speed up to 130 km/h. |
| A-03 | ACC authority after the v2 limits: deceleration ≤ 3.5–5 m/s² (speed-dependent), acceleration ≤ 2 m/s² (ACC-F-020, ACC-F-021). A malfunction of the ACC item can request values beyond these limits; what reaches the vehicle depends on A-07. Powertrain capability ≈ +3 m/s², brake capability ≈ −9 m/s² (ACC-V-003). |
| A-04 | AEB (`requirements_v2.md` §6) is a separate item. It is **not** credited as a risk-reducing measure in this HARA (conservative); it may be credited later as an external measure, with justification, in the safety concept. |
| A-05 | The HARA rates the item without its own safety mechanisms (SM-01..SM-05), as required by ISO 26262-3. |
| A-06 | Typical following gap in the ODD: selectable time gaps 1.0–2.2 s (`requirements_v2.md` §3.2). Worst case for the analysis: 1.0 s. |
| A-07 | **External measure (H-02).** The brake arbitration of the vehicle (ESC / brake control unit, a separate item, not developed here) limits every deceleration request coming from ACC to the ACC authority, **≤ 5 m/s²**, whatever ACC requests. AEB has its own, separate brake request path that is not subject to this limit. This assumption is a requirement on the other item: **ACC-V-004** (`requirements_v2.md` §5), verified in Stage 11. If the assumption cannot be confirmed, H-02 must be re-rated (see sensitivity in §4). |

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

Severity reference used for collisions (rule of thumb, to be checked against ISO 26262-3 Annex B
during the review): car-to-car rear-end impact with relative speed below about 20 km/h → S1;
about 20–40 km/h → S2; above about 40 km/h → S3.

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

## 4. Hazardous events and ratings (proposal)

| Hazard | Hazardous event (malfunction × situation) | S | Justification S | E | Justification E | C | Justification C | ASIL (proposal) |
|---|---|---|---|---|---|---|---|---|
| H-01 Unintended acceleration | In OS-01 a fault makes ACC request acceleration that was not needed (up to the powertrain maximum, ~3 m/s²) while following at a 1.0 s gap; ego closes on the lead and hits it. | S3 | At 100 km/h with a 1.0 s gap (≈ 28 m), a constant +3 m/s² relative acceleration gives an impact after ≈ 4.3 s at a relative speed of ≈ 47 km/h, above the ≈ 40 km/h S3 threshold. | E4 | OS-01 is > 10 % of driving time for an ACC user. | C2 | The acceleration builds up over several seconds and is felt; most drivers brake (which also cancels ACC if SG-03 holds) or steer. Not "simply controllable" (C1) because at a 1.0 s gap the time to react is short and the driver may be relaxed by the assistance. | **C** |
| H-02 Unintended or excessive deceleration | In OS-01 a fault makes ACC request braking without reason, or harder than needed; with A-07 the deceleration that reaches the vehicle is limited to ≤ 5 m/s². The following vehicle hits the ego (rear-end). | S2 | **Relies on A-07 (external measure).** The ego decelerates at most 5 m/s², comparable to firm normal braking. A follower at a typical gap that brakes in reaction reaches a relative impact speed in the 20–40 km/h band in the worst case; rear impacts in this band mostly cause severe but survivable injuries (e.g. whiplash) → S2. S3 not chosen because both cars move in the same direction, the follower decelerates too, and the ego deceleration is bounded. | E4 | Driving with a follower behind during ACC use is > 10 % of driving time. | C2 | Controllability lies mainly with the follower (other traffic participant) and with the ego driver, who can press the accelerator to override (ACC-F-031). With typical following gaps ≥ 1 s and a bounded 5 m/s² deceleration most followers avoid the impact; an unexpected braking without visible reason is not controllable by all followers → C2, not C1. | **B** |
| H-03 Unexpected loss / interruption of ACC deceleration | In OS-02 ACC is decelerating because the lead brakes or ego approaches a slower vehicle; a fault makes ACC stop or reduce its deceleration request while deceleration is still needed, **without a takeover request**; ego hits the lead. *(Nominal authority limits and late takeover requests are functional insufficiencies → `docs/sotif.md`, TC-01 / TC-02.)* | S3 | Relative speeds of 40 km/h or more are typical in deceleration phases on the motorway (e.g. 130 km/h towards an 80 km/h truck, or a braking lead). | E4 | ACC deceleration phases occur during almost every motorway drive (frequency-based E4). | C2 | The loss of deceleration is felt (the car stops slowing down) and the driver is monitoring (A-01), but the reaction is later than without ACC because the driver expected ACC to continue braking; with a 1.0 s gap and a braking lead more than 1 % of drivers may not avoid the impact → C2. (C1 is a defensible alternative if the review credits the perceptible change in deceleration; this would give ASIL B.) | **C** |
| H-04 Unintended activation / failure to deactivate (brake override ignored) | In OS-04 the driver brakes, but because of a fault ACC stays active and keeps requesting acceleration (up to the powertrain maximum) or re-accelerates; the braking distance becomes longer and ego hits the vehicle or obstacle the driver braked for. Also covers ACC activating by itself and accelerating towards the set speed. | S3 | The driver typically brakes because of a hazard ahead; a longer stopping distance at motorway speed gives an impact well above 40 km/h in the worst case. | E4 | Pressing the brake pedal while ACC is active happens during almost every drive with ACC. | C2 | The service brake can overpower the engine torque, so a driver who brakes harder still stops the car; but the vehicle reaction is unexpected and the stopping distance longer → normally controllable (C2), not simply (C1). | **C** |
| H-05 Wrong target selection due to a fault | In OS-05 a fault (corrupted, stale or swapped target data, or a fault in the target-selection logic) makes ACC (a) follow a vehicle in the adjacent lane and brake without reason, or (b) ignore the in-lane vehicle that requires braking. *(Wrong target selection without a fault — perception limits at curves, cut-in, cut-out, offset targets — is a functional insufficiency → `docs/sotif.md`, TC-03 to TC-06.)* | S3 | Worst case is (b), same consequence as H-03 (impact ≥ 40 km/h). Case (a) alone would be S2 (like H-02, bounded by A-07). | E4 | **Changed from E3 in v0.1.** The v0.1 argument (ambiguous target situations are less frequent) was a perception argument and now belongs to SOTIF. For a fault, the relevant situation is "another vehicle is present in an adjacent lane while the in-lane lead requires braking" (OS-05), which occurs on almost every motorway drive. | C2 | Same argument as H-03 for (b): the driver notices the missing deceleration, but late; for (a) same as H-02. | **C** (was B in v0.1) |
| H-06 Loss of driver information (wrong state shown) – indirect contributor | In OS-06 a fault makes the display show ACC ACTIVE / target detected while ACC is OFF, STANDBY or has no target; the driver relies on ACC to brake and hits the slower vehicle. | S3 | Same consequence as H-03 if the collision happens. | E3 | **Re-rated (was E4).** A wrong display is not hazardous by itself: it only contributes to a hazard when it coincides with (1) an approach to a slower vehicle that requires braking and (2) a driver who relies on the display instead of watching the road. The display fault is persistent, but the combined situation in which the driver's behaviour depends on the shown state is a smaller share of the driving time than plain approach situations → E3 (1–10 %). | C2 | **Range C1–C2, C2 proposed (conservative).** Arguments for C1: the display is secondary information; the primary cue — the vehicle does not decelerate while the gap closes — is the same as in manual driving, which drivers handle routinely, and the driver must monitor the road (A-01). Arguments for C2: drivers who trust the display may be distracted (complacency), so the reaction can come later than in manual driving; at a 1.0 s gap this can exceed the available time for more than 1 % of drivers. | **B** (A if C1 is accepted) |

**Cross-check (sum rule):** H-01 3+4+2 = 9 → C · H-02 2+4+2 = 8 → B · H-03 3+4+2 = 9 → C ·
H-04 3+4+2 = 9 → C · H-05 3+4+2 = 9 → C · H-06 3+3+2 = 8 → B (3+3+1 = 7 → A).

**Sensitivity (for the review):**
- **H-02 depends on A-07.** Without the brake-arbitration limit, a faulty ACC request can reach
  the full brake capability (≈ 9 m/s², emergency-level braking without reason). The follower
  then has much less time, relative impact speeds above 40 km/h become plausible → **S3**,
  and 3+4+2 = 9 → **ASIL C**. A-07 must therefore be confirmed (ACC-V-004) before H-02 can be
  kept at ASIL B.
- H-03: C1 instead of C2 → ASIL B.
- H-05: E3 instead of E4 (if the review keeps the v0.1 argument) → ASIL B.
- H-06: C1 → ASIL A (range A–B).
- H-01: S2 instead of S3 (worst-case gap 1.5 s instead of 1.0 s) → ASIL B.

## 5. Safety goals (proposal: confirm or adjust the candidates of `requirements_v2.md` §8.2)

| ID | Safety goal | Hazards | ASIL (proposal) | Safe state | Change vs. v0.1 |
|---|---|---|---|---|---|
| SG-01 | Avoid an acceleration request higher than the requested acceleration plus tolerance, and any acceleration request when no acceleration is required. | H-01, H-04 (unintended activation part) | C | ACC OFF, acceleration request ramped to 0, driver informed | Unchanged |
| SG-02 | Avoid a deceleration request beyond the ACC authority (ACC-F-020), and any deceleration request without a valid in-path target, unless AEB requests braking. | H-02, H-05 (a) | B (relies on A-07 / ACC-V-004) | ACC OFF with takeover request, deceleration request ramped to 0 within the jerk limit | Dependency on A-07 added |
| SG-03 | Ensure that a brake-pedal action always deactivates ACC (to STANDBY) and removes any ACC acceleration request. | H-04 | C | ACC STANDBY | Unchanged |
| SG-04 | Avoid displaying an ACC state, set speed, time gap or target status that differs from the actual one; inform the driver of every state change and failure. | H-06 | B (A if C1 accepted) | Warning shown, ACC OFF | ASIL lowered from C (H-06 re-rated as indirect contributor) |
| SG-05 | Avoid an unexpected loss or reduction of the ACC deceleration request while deceleration is still required; if ACC can no longer decelerate because of a fault, issue a takeover request. | H-03 | C | Takeover request (audible + visual); deceleration request held, then ramped out only after the driver has taken over or the safe state ACC OFF is reached | **Rewritten**: covers only the fault case. The nominal authority limit and takeover timing moved to SOTIF (`docs/sotif.md`) |
| SG-06 | Avoid selecting a target other than the closest in-path vehicle as a consequence of a fault (corrupted, stale or swapped target data, fault in the selection logic). | H-05 | C | Takeover request, fall back to speed control without acceleration step (ACC-S-004) | **Rewritten**: fault case only; perception limits moved to SOTIF. ASIL raised from B (H-05 exposure re-rated) |

The fault tolerant time interval (FTTI) of each safety goal is **not yet defined**: it needs the
vehicle model of Stage 11 (time from fault to hazardous event). To be added in the functional
safety concept.

## 6. Open points for the review

1. Validate or change every S, E, C rating in §4 (the "Reviewed by" field stays empty until then).
2. Confirm A-07 (brake arbitration limit, ACC-V-004) or re-rate H-02 to ASIL C.
3. Decide H-05 exposure (E4 proposed in v0.2, E3 in v0.1) and H-06 controllability (C1 or C2).
4. Decide whether AEB may be credited as an external measure for H-03 / H-05 (A-04).
5. Check the severity thresholds of §2 against ISO 26262-3 Annex B (paid standard).
6. Define the FTTI per safety goal (Stage 11).
