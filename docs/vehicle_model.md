# ACC v2 – Longitudinal vehicle model (Stage 11a)

Model: `simulink/vehicle_model.slx` (built by `simulink/build_vehicle.m`, parameters in
`simulink/vehicle_params.m`). Used as the `DYNAMIC` choice of the harness plant variant
(`PLANT_MODEL = 2`); the v1 first-order plant stays available as `KINEMATIC`
(`PLANT_MODEL = 1`) so that the Stage 9 / 10 results remain reproducible.
Requirements: ACC-V-001 (dynamics), ACC-V-002 (request → force arbitration), ACC-V-003
(this parameter table), ACC-V-004 (ESC limit of ACC requests).

## 1. Structure

```
 a_acc ─┐
 a_aeb ─┤   ESC_Brake_Arbitration                    Powertrain
 pedals ┼─► esc_arbitration.m ──► a_cmd ──► F = m·a_cmd + F_road,est ─┬─► F_tr ≥ 0 ─► min(F, F_MAX, P_MAX/v) ─► lag τ_pt ─┐
 acc_force┘ (ACC ≥ −5, AEB unlimited,                                  │                                                    ├─► Longitudinal_Dynamics ─► v, x, a
                driver)                                               └─► F_br ≥ 0 ─► dead time ─► ≤ m·A_BR_MAX ─► lag τ_br ┘
 slope ─────────────────────────────────────────────────────────────────────────────────────────────────────────────────────┘
```

- **ESC_Brake_Arbitration** (vehicle side, separate item): ACC requests limited to ≥ −5 m/s²
  (ACC-V-004), AEB unlimited, final request = min(ACC, AEB, driver brake) (AEB-008). The
  acceleration request is converted into a force: `F = m·a_cmd + F_road,est`, where
  `F_road,est` is the ESC's estimate of the road load (aero + rolling + grade). This
  feed-forward makes the achieved acceleration follow the request; its estimate error is the
  reason for the 0.2 m/s² instantaneous tolerance of the C-01 criterion.
- **CAN transmission (harness, DYNAMIC variant)**: the ACC and AEB acceleration requests
  reach the ESC one bus cycle later (**20 ms Unit Delay** on `a_acc` and `a_aeb` in the
  `DYNAMIC` choice of the harness plant). Assumption: ACC ECU, AEB ECU and ESC are separate
  ECUs on the vehicle network (CAN, 20 ms cycle = controller period). The driver pedals,
  the slope and the test input `acc_force` are not delayed. Technical side effect: the
  delay also breaks the artificial algebraic loop that Simulink reports for a model
  referenced in Normal mode (all outputs of a referenced model are treated as direct
  feedthrough, although v and x come from integrators). The `KINEMATIC` variant has no
  such delay and stays identical to Stages 9/10.
- **Powertrain**: `F_tr = min(F_req, F_MAX, P_MAX / max(v, V_PWR_MIN))`, first-order lag.
  **Equilibrium start:** the lag state starts at the first requested force; for a vehicle
  cruising at `v_ego0` this is the steady road-load force, so the model does not lose speed
  at t = 0 (found in Stage 11a: without it the R152 point at exactly 10 km/h dropped to
  9.9 km/h, below the AEB activation speed).
- **Brake_System**: dead time, saturation at `m·A_BR_MAX`, first-order lag.
- **Longitudinal_Dynamics**:
  `m·dv/dt = F_tr − F_br − ½·ρ·CdA·v² − Crr·m·g·cos θ − m·g·sin θ`, `v ≥ 0` (no rolling
  backwards: the brakes hold the car at standstill).

## 2. Parameters (ACC-V-003)

| Symbol | Value | Unit | Source |
|---|---|---|---|
| m | 1650 | kg | Assumption: mid-size passenger car + driver |
| CdA | 0.64 | m² | Assumption: Cd 0.29 × frontal area 2.2 m² (typical sedan) |
| ρ | 1.225 | kg/m³ | ISO 2533 standard atmosphere, sea level, 15 °C |
| Crr | 0.010 | – | Assumption: passenger-car tyres on dry asphalt (typical 0.008–0.012) |
| g | 9.80665 | m/s² | Standard gravity (CGPM 1901) |
| P_MAX | 110 | kW | Assumption: power at the wheels |
| F_MAX | 5000 | N | Assumption: traction force limit (≈ 3 m/s²) |
| V_PWR_MIN | 1.0 | m/s | Modelling choice: avoids P/v → ∞ at standstill |
| τ_pt | 0.30 | s | Assumption: powertrain torque response |
| T_dead,br | 0.10 | s | Assumption: hydraulic dead time |
| τ_br | 0.15 | s | Assumption: brake pressure build-up |
| A_BR_MAX | 9.0 | m/s² | Assumption: dry road with ABS (μ ≈ 0.95) |
| Road-load estimate factors | 1.0 / 1.0 | – | Modelling choice: exact estimate (nominal); 0.5 and 0 used as informative C-01 robustness cases |
| T_CAN | 0.02 | s | Assumption: one CAN cycle from the ACC / AEB ECUs to the ESC (DYNAMIC harness variant only) |

Derived values (hand calculation, used by the plant checks):
- Road load at 100 km/h: aero 0.5·1.225·0.64·27.8² ≈ 302 N, rolling 0.010·1650·9.81 ≈ 162 N
  → 0.28 m/s² of coast-down deceleration.
- Road load at 130 km/h: aero ≈ 511 N + rolling 162 N ≈ 673 N → **≈ 0.41 m/s²** (basis of
  the C-01 tolerance in ACC-V-004).
- Force / power limit: 5000 N up to P/F = 22 m/s (79 km/h), power-limited above.

## 3. Verification (Stage 11a, `tests/stage11a_run.m`)

| ID | Check | Criterion |
|---|---|---|
| P1 | Coast-down from 100 km/h | Initial deceleration = hand calculation (± 0.01 m/s²); speed trace = independent integration (± 0.01 m/s) |
| P2 | Full braking from 100 km/h | Response after the 0.10 s dead time; peak 9.0 ± 0.1 m/s²; stopping distance within 5 % of v·(T_dead + τ_br) + v²/(2·9) |
| P3 | Full throttle from 20 km/h | Acceleration at 10 m/s (force limit) and 30 m/s (power limit) within 3 % of the hand calculation |
| P4 | AEB request −9 m/s² | Achieved peak > 8.9 m/s² (AEB path not limited by the ESC) |
| P5 | 5 % uphill slope step, request 0 | Speed loss = g·sin θ·τ_pt = 0.147 m/s ± 10 % (grade force compensated by the feed-forward, delivered through the powertrain lag); no deviation before the step (equilibrium start) |
| C-01 | ACC output forced to −9 m/s² at 50 / 90 / 130 km/h | Achieved deceleration ≤ 5.0 m/s² averaged over 0.5 s and ≤ 5.2 m/s² instantaneous (ACC-V-004) |

Results: see §4 (filled in after the run).

## 4. Results (Stage 11a, 2026-11-17)

Source: `results/stage11a/stage11a_summary.csv`, figures `results/stage11a/plant_checks.png`
and `results/stage11a/c01_decel.png`.

| ID | Result | Pass |
|---|---|---|
| P1 | Coast-down deceleration at 100 km/h 0.281 m/s² (hand calc. 0.281); speed trace = independent integration (error < 0.0001 m/s over 20 s) | ✅ |
| P2 | Response after 0.10 s dead time; peak 9.00 m/s²; stopping distance 49.8 m (hand calc. 49.8 m) | ✅ |
| P3 | 2.91 m/s² at 10 m/s (hand calc. 2.91, force limit); 1.95 m/s² at 30 m/s (hand calc. 1.91, power limit) | ✅ |
| P4 | AEB −9 m/s² → 9.00 m/s² achieved (not limited) | ✅ |
| P5 | Speed loss 0.142 m/s (hand calc. 0.147 m/s); no deviation before the step (equilibrium start) | ✅ |
| C-01 | ACC forced to −9 m/s²: achieved 5.00 / 4.99 / 4.99 m/s² at 50 / 90 / 130 km/h (instantaneous and over 0.5 s) | ✅ |
| C-01 informative | 130 km/h with 50 % road-load estimate: 5.14 m/s² (inside the 5.2 tolerance); with no estimate: 5.30 m/s² (outside) — confirms that the 0.2 m/s² tolerance covers an estimate error of about 50 % | info |
| Regression | Stage 9: 16 / 16; Stage 10: 41 / 41 (DYNAMIC plant, 20 ms CAN delay); traceability acc_controller_v2 / aeb_controller / vehicle_model PASS | ✅ |
| C1 re-check | Relative impact speed 17.8 km/h vs 30 km/h (margin 12.2 km/h; Stage 10 kinematic plant: 29.3 km/h, margin 0.7 km/h) — the brake model (0.10 s dead time + 0.15 s lag) responds faster than the v1 0.5 s lag | report |

Findings during Stage 11a (fixed): (1) model referenced in Normal mode → artificial algebraic
loop, solved by the 20 ms CAN delay (§1); (2) powertrain lag started at 0 N → speed loss at
t = 0 made the R152 10 km/h point fail; fixed by the equilibrium start (§1).
