# ACC v2 – Hazard Analysis and Risk Assessment (HARA)

| Field | Value |
|---|---|
| Document ID | ACC-HARA-001 |
| Version | 0.1 |
| Status | **DRAFT – ratings proposed, not validated** |
| Item | ACC function of a passenger car (M1), longitudinal control only (item definition: `docs/requirements_v2.md` §2) |
| Method | ISO 26262-3:2018 clause 6 (hazard analysis and risk assessment), aligned process only (see `requirements_v2.md` §0) |
| Prepared by | Claude (AI assistant), on request of the project owner, 2026-11-05 |
| Reviewed by | |
| Review date | |
| Approved (final) | No |

> **Status of this document.** Every Severity, Exposure and Controllability rating below is a
> *proposal* with its justification. Each rating must be reviewed, changed if needed and
> validated by the project owner before this HARA is marked final. Ratings are argued for this
> project only and are not copied from another project (`requirements_v2.md` §8.1).

---

## 1. Assumptions and scope

| ID | Assumption |
|---|---|
| A-01 | ACC is a driver-assistance function (SAE level 1). The driver is responsible for monitoring the traffic and can intervene at any time with brake pedal, accelerator pedal and steering. |
| A-02 | Operational design domain (`requirements_v2.md` §2): motorways and expressways, free-flowing and congested traffic, dry road. Speeds up to 130 km/h; ACC set speed up to 130 km/h. |
| A-03 | ACC authority after the v2 limits: deceleration ≤ 3.5–5 m/s² (speed-dependent), acceleration ≤ 2 m/s² (ACC-F-020, ACC-F-021). A **malfunction** can exceed these limits (that is what is analysed), up to the powertrain / brake capability (about +3 m/s² and −9 m/s², ACC-V-003). |
| A-04 | AEB (`requirements_v2.md` §6) is a separate item. It is **not** credited as a risk-reducing measure in this HARA (conservative); it is an external measure that may be credited later, with justification, when the safety concept is written. |
| A-05 | The HARA rates the item without its own safety mechanisms (SM-01..SM-05), as required by ISO 26262-3. |
| A-06 | Typical following gap in the ODD: selectable time gaps 1.0–2.2 s (`requirements_v2.md` §3.2). Worst case for the analysis: 1.0 s. |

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
| OS-02 | Motorway, ACC ACTIVE, lead vehicle decelerates or ego approaches a slower vehicle | Happens several times during almost every motorway drive |
| OS-03 | Congested traffic (stop and go), ACC ACTIVE (FSRA), 0–60 km/h | Frequent in daily commuting, but a smaller share of the total time than OS-01 |
| OS-04 | ACC ACTIVE, driver presses the brake pedal (to cancel ACC or because of a hazard) | Brake pedal use while ACC is active occurs during almost every drive with ACC |
| OS-05 | Motorway, ACC ACTIVE, vehicles in adjacent lanes, lane changes and cut-ins, curves | Adjacent-lane traffic is almost always present on a motorway; ambiguous target situations (curve entry, cut-in, lane change of the lead) are less frequent |
| OS-06 | Motorway, ACC believed ACTIVE by the driver, approach to a slower vehicle | Same frequency as OS-02 |

## 4. Hazardous events and ratings (proposal)

| Hazard | Hazardous event (malfunction × situation) | S | Justification S | E | Justification E | C | Justification C | ASIL (proposal) |
|---|---|---|---|---|---|---|---|---|
| H-01 Unintended acceleration | In OS-01 the ACC requests acceleration that was not needed (up to the powertrain maximum, ~3 m/s²) while following at a 1.0 s gap; ego closes on the lead and hits it. | S3 | At 100 km/h with a 1.0 s gap (≈ 28 m), a constant +3 m/s² relative acceleration gives an impact after ≈ 4.3 s at a relative speed of ≈ 47 km/h, above the ≈ 40 km/h S3 threshold. | E4 | OS-01 is > 10 % of driving time for an ACC user. | C2 | The acceleration builds up over several seconds and is felt; most drivers brake (which also cancels ACC if SG-03 holds) or steer. Not "simply controllable" (C1) because at a 1.0 s gap the time to react is short and the driver may be relaxed by the assistance. | **C** |
| H-02 Unintended or excessive deceleration | In OS-01 the ACC brakes without reason, or harder than needed, up to the brake capability (~9 m/s²); the following vehicle hits the ego (rear-end). | S2 | The ego is hit from behind by the follower; the follower brakes too, so the typical relative impact speed is in the 20–40 km/h band. Rear impacts mostly lead to severe but survivable injuries (whiplash, S2). S3 not chosen because both cars are moving in the same direction and the follower decelerates. | E4 | Driving with a follower behind during ACC use is > 10 % of driving time. | C2 | Controllability is mainly up to the follower (other traffic participant) and to the ego driver, who can press the accelerator to override (ACC-F-031). With typical following gaps ≥ 1 s most followers avoid the impact; full braking without reason is not controllable by all followers → C2, not C1. | **B** |
| H-03 Insufficient deceleration (missing or late braking) | In OS-02 the lead brakes or ego approaches a much slower vehicle; ACC does not brake, or brakes too late or too little, without a takeover request; ego hits the lead. | S3 | Relative speeds of 40 km/h or more are typical on the motorway (e.g. 130 km/h towards a 80 km/h truck or a braking lead). | E4 | Approaching a slower or braking vehicle happens during almost every motorway drive. | C2 | The driver is responsible for monitoring (A-01) and notices the missing deceleration, but reacts later because they expect ACC to brake; with a 1.0 s gap and a hard-braking lead, more than 1 % of drivers may not avoid the impact → C2. (C1 is a defensible alternative if the review credits driver monitoring more; this would give ASIL B.) | **C** |
| H-04 Unintended activation / failure to deactivate (brake override ignored) | In OS-04 the driver brakes, but ACC stays active and keeps requesting acceleration (up to the powertrain maximum) or re-accelerates; the braking distance becomes longer and ego hits the vehicle or obstacle the driver braked for. Also covers ACC activating by itself and accelerating towards the set speed. | S3 | The driver typically brakes because of a hazard ahead; a longer stopping distance at motorway speed gives an impact well above 40 km/h in the worst case. | E4 | Pressing the brake pedal while ACC is active happens during almost every drive with ACC. | C2 | The service brake can overpower the engine torque, so a driver who brakes harder still stops the car; but the vehicle reaction is unexpected and the stopping distance longer → normally controllable (C2), not simply (C1). | **C** |
| H-05 Wrong target selection | In OS-05 (a) ACC follows a vehicle in the adjacent lane and brakes without reason, or (b) ignores the in-lane vehicle (e.g. after a cut-in or at a curve entry) and does not brake. | S3 | Worst case is (b), same consequence as H-03 (impact ≥ 40 km/h). Case (a) alone would be S2 (like H-02). | E3 | Ambiguous target situations (curve entries, cut-ins, lane changes of the lead, trucks in adjacent lanes) are frequent but cover a smaller share of the driving time than plain following: 1–10 % → E3. | C2 | Same argument as H-03 for (b); for (a) same as H-02. | **B** |
| H-06 Loss of driver information (wrong state shown) | In OS-06 the display shows ACC ACTIVE / target detected while ACC is OFF, STANDBY or has lost the target; the driver relies on ACC to brake and hits the slower vehicle. | S3 | Same consequence as H-03. | E4 | The situation (approach to a slower vehicle) is the same as OS-02. Note: the review may lower E if it argues that the wrong display must coincide with an approach situation. | C2 | The driver notices that the vehicle does not decelerate, but later than with a correct display → C2. | **C** |

**Cross-check (sum rule):** H-01 3+4+2 = 9 → C · H-02 2+4+2 = 8 → B · H-03 3+4+2 = 9 → C ·
H-04 3+4+2 = 9 → C · H-05 3+3+2 = 8 → B · H-06 3+4+2 = 9 → C.

**Sensitivity (for the review):** the ASIL changes by one level for each class changed by one
step. The most debatable ratings are C for H-03 / H-06 (C1 would give ASIL B), E for H-06
(E3 would give ASIL B) and S for H-01 (S2 if the worst-case gap is 1.5 s instead of 1.0 s,
giving ASIL B).

## 5. Safety goals (proposal: confirm or adjust the candidates of `requirements_v2.md` §8.2)

| ID | Safety goal | Hazards | ASIL (proposal) | Safe state | Change vs. candidate |
|---|---|---|---|---|---|
| SG-01 | Avoid an acceleration request higher than the requested acceleration plus tolerance, and any acceleration request when no acceleration is required. | H-01, H-04 (unintended activation part) | C | ACC OFF, acceleration request ramped to 0, driver informed | **Confirmed**, wording extended to "acceleration when none is required" |
| SG-02 | Avoid a deceleration request beyond the ACC authority (ACC-F-020), and any deceleration request without a valid in-path target, unless AEB requests braking. | H-02, H-05 (a) | B | ACC OFF with takeover request, deceleration request ramped to 0 within the jerk limit | **Adjusted**: "without a valid in-path target" added (covers unjustified braking, not only excessive braking) |
| SG-03 | Ensure that a brake-pedal action always deactivates ACC (to STANDBY) and removes any ACC acceleration request. | H-04 | C | ACC STANDBY | **Confirmed**, "removes any acceleration request" added |
| SG-04 | Avoid displaying an ACC state, set speed, time gap or target status that differs from the actual one; inform the driver of every state change and failure. | H-06 | C | Warning shown, ACC OFF | **Adjusted**: the hazard is a *wrong* display, so the goal now covers display consistency, not only information on state changes |
| SG-05 | Ensure that ACC requests the deceleration needed to keep the desired clearance within its authority; when the needed deceleration exceeds the authority, issue a takeover request in time. | H-03, H-05 (b) | C | Takeover request (audible + visual), ACC keeps braking at its maximum authority until the driver takes over | **New**: H-03 had no safety goal in the candidate list |
| SG-06 | Ensure that the followed target is the closest in-path vehicle. | H-05 | B | Takeover request, ACC falls back to speed control without acceleration step (ACC-S-004) | **New** (could also be merged into SG-02 / SG-05 during the review) |

The fault tolerant time interval (FTTI) of each safety goal is **not yet defined**: it needs the
vehicle model of Stage 11 (time from fault to hazardous event). To be added in the functional
safety concept.

## 6. Open points for the review

1. Validate or change every S, E, C rating in §4 (the "Reviewed by" field stays empty until then).
2. Decide whether AEB may be credited as an external measure for H-03 / H-05 (A-04).
3. Decide whether SG-06 stays separate or is merged into SG-02 / SG-05.
4. Check the severity thresholds of §2 against ISO 26262-3 Annex B (paid standard).
5. Define the FTTI per safety goal (Stage 11).
