# ACC v1 — Architecture and validation

Adaptive Cruise Control simulated with **Webots** (vehicles), **ROS 2** (communication, MATLAB
ROS Toolbox, Foxy) and **Simulink** (virtual ECU). The ego vehicle holds a set speed and adapts to
the lead vehicle in front of it.

## 1. Architecture

```
 ┌────────────────────────── Webots R2025a ──────────────────────────┐
 │  worlds/acc_highway.wbt                                           │
 │   DEF LEAD (BmwX5Simple)   DEF EGO (TeslaModel3Simple)            │
 │   StraightRoadSegment 4 km along +x                               │
 │                                                                   │
 │   Robot "acc_bridge" (supervisor, MATLAB controller)              │
 │    controllers/acc_bridge/acc_bridge.m                            │
 │     - longitudinal model of both cars, sets their translation     │
 │     - distance from Webots positions, CSV + text log              │
 └───────────────┬───────────────────────────────▲───────────────────┘
                 │ /vehicle/ego_speed            │ /acc/command
                 │ /vehicle/lead_speed           │ /acc/status
                 │ /vehicle/distance             │
                 │ /vehicle/sim_time             │
                 ▼          ROS 2, domain 0      │
 ┌──────────────── Simulink: simulink/acc_ros_closed_loop.slx ───────┐
 │  ROS 2 Subscribe ─► wait gate ─► Model block: acc_controller.slx ─┤
 │  v_set / t_gap profiles (looked up at /vehicle/sim_time)          │
 │  ROS 2 Publish ◄── a_cmd = 0, status = -1 until all topics seen   │
 │  end_detect: stops 5 s after Webots goes silent                   │
 └───────────────────────────────────────────────────────────────────┘
```

| Part | File | Role |
|---|---|---|
| World | `worlds/acc_highway.wbt` | Road, two kinematic cars (no physics, controller `<none>`), supervisor robot, camera following the ego |
| Bridge | `controllers/acc_bridge/acc_bridge.m` | Vehicle model, ROS 2 node `/acc_bridge`, scenario reader (`scenarios/current.json`), ECU handshake, logs |
| Virtual ECU | `simulink/acc_controller.slx` | ACC law, reusable referenced model (fixed-step 0.02 s) |
| Closed loop | `simulink/acc_ros_closed_loop.slx` | ECU between ROS 2 topics, 1x real-time pacing, signals logged to the Simulation Data Inspector |
| Test harness | `simulink/acc_test_harness.slx` | ECU + same plant, no Webots / ROS (Stage 4) |
| Model builder | `simulink/build_acc_models.m` | Builds all three models by script |
| Scenarios | `tests/stage6_scenarios.m`, `tests/stage6_run_all.m`, `tests/stage6_report.m` | Automated runs and summary |
| Report figures | `tests/make_report_figures.m` | 300 dpi figures in `results/figures/` |
| Demo | `tests/demo_run.m` | S7 then S1 with Webots visible |

**Run sequence (automated).** `stage6_run_all` writes `scenarios/current.json`, starts Webots
(real time) without blocking, then runs `sim()` in blocking mode. The bridge publishes the initial
measurements and waits until the ECU publishes `/acc/status >= 0`, so the scenario starts only
when the controller is active, whatever the start order. When the scenario ends Webots quits, the
measurement stream stops and `end_detect` stops Simulink.

## 2. ROS 2 topics

All messages are `std_msgs/Float64`, domain 0, QoS reliable / keep last 1.

| Topic | Publisher | Subscriber | Unit | Content |
|---|---|---|---|---|
| `/vehicle/ego_speed` | acc_bridge | Simulink | m/s | Ego speed `v_ego` |
| `/vehicle/lead_speed` | acc_bridge | Simulink | m/s | Lead speed `v_lead` |
| `/vehicle/distance` | acc_bridge | Simulink | m | Bumper-to-bumper distance `d` |
| `/vehicle/sim_time` | acc_bridge | Simulink | s | Webots simulation time (scenario clock for the profiles) |
| `/acc/command` | Simulink | acc_bridge | m/s² | Ego acceleration command `a_cmd` |
| `/acc/status` | Simulink | acc_bridge | – | Mode: −1 WAITING, 0 SPEED, 1 FOLLOW, 2 CRITICAL |

The bridge uses `a_cmd = 0` (and prints one warning) if no command has arrived for more than
0.5 s (wall clock).

## 3. Vehicle model

Both cars are moved kinematically by the supervisor (sample time `Δt = 0.02 s`). The ego car has
a first-order actuator lag:

$$\tau\,\dot a = \mathrm{sat}(a_{cmd}, -6, 2.5) - a, \qquad \tau = 0.5\ \text{s}, \qquad a \in [-6,\ 2.5]\ \text{m/s}^2$$

$$\dot v = a \quad (v \ge 0), \qquad \dot x = v$$

The lead car follows the scenario speed profile `[t v]` (linear interpolation). The distance is
measured from the Webots positions:

$$d = x_{lead} - x_{ego} - 4.6\ \text{m}$$

## 4. ACC control law (`acc_controller.slx`)

Inputs `v_ego, v_lead, d, v_set, t_gap`, outputs `a_cmd, status`.

Desired distance (constant time-gap policy):

$$d_{des} = d_{min} + t_{gap}\, v_{ego}, \qquad d_{min} = 5\ \text{m}$$

Speed law and follow law:

$$a_v = K_v\,(v_{set} - v_{ego}), \qquad K_v = 0.4\ \text{s}^{-1}$$

$$a_d = K_d\,(d - d_{des}) + K_r\,(v_{lead} - v_{ego}), \qquad K_d = 0.2\ \text{s}^{-2},\ K_r = 0.6\ \text{s}^{-1}$$

Mode selection (MATLAB Function block, the laws themselves are standard blocks):

| Condition | Mode | Command before saturation |
|---|---|---|
| $d < 0.5\, d_{des}$ | CRITICAL (2) | $-6$ m/s² |
| $d < 150$ m (lead detected) and $a_d < a_v$ | FOLLOW (1) | $\min(a_v, a_d) = a_d$ |
| $d < 150$ m and $a_d \ge a_v$ | SPEED (0) | $\min(a_v, a_d) = a_v$ |
| $d \ge 150$ m (no lead) | SPEED (0) | $a_v$ |

$$a_{cmd} = \mathrm{sat}(a,\ -6,\ 2.5)\ \text{m/s}^2$$

**Linear analysis (unsaturated, constant lead speed).**

- Speed loop: $\tau s^2 + s + K_v = 0 \Rightarrow s = -0.55,\ -1.45$ — two real poles, no overshoot
  (confirmed in Stage 4, scenario a).
- Follow loop, with $e = d - d_{des}$:
  $\tau s^3 + s^2 + (K_r + K_d t_{gap})\, s + K_d = 0$. For $t_{gap} = 1.8$ s:
  $0.5 s^3 + s^2 + 0.96 s + 0.2 = 0 \Rightarrow s \approx -0.28,\ -0.86 \pm 0.84j$
  (stable, damping ≈ 0.72). The slow real pole (time constant ≈ 3.6 s) explains the 10–30 s
  settling times measured below.

## 5. Test results (Stage 6, closed loop Webots ↔ ROS 2 ↔ Simulink)

All runs at 1x real time, 100 % fresh commands (every run valid), `t_gap = 1.8 s` unless noted.
Source: `results/stage6_summary.csv`; figures in `results/figures/` and `results/stage6_*.png`.

| Scenario | Collision | Min d (m) | Max d_des − d (m) | Max decel (m/s²) | Time SPEED / FOLLOW / CRITICAL (s) | Settling (s) |
|---|---|---|---|---|---|---|
| S1 constant lead 20 m/s, v_set 25 | no | 41.0 | 0.0 | 1.17 | 0 / 60 / 0 | 10.2 |
| S2 lead brakes 25 → 5 m/s at −5 m/s² | no | 14.0 | 2.1 | 4.78 | 12.4 / 37.6 / 0 | 32.2 |
| S3 lead accelerates 20 → 30 m/s | no | 41.0 | 0.0 | 0.00 | 45.8 / 24.2 / 0 | 28.2 |
| S4 approaching slower car (15 m/s, 200 m) | no | 32.0 | 0.0 | 1.89 | 12.1 / 47.9 / 0 | 25.9 |
| S5 set speed 25 → 18 → 28, no lead | no | – | – | 2.16 | 60 / 0 / 0 | 47.7 |
| S6 t_gap = 1.0 s | no | 25.0 | 0.0 | 1.06 | 3.1 / 56.9 / 0 | 11.3 |
| S6 t_gap = 1.8 s | no | 41.0 | 0.0 | 1.17 | 0 / 60 / 0 | 10.2 |
| S6 t_gap = 2.5 s | no | 54.7 | 8.1 | 3.21 | 0 / 60 / 0 | 2.0 |
| S7 cut-in, lead 15 m ahead | no | 11.2 | 35.6 | 5.96 | 0 / 37.6 / 2.4 | 11.7 |

Observations:

- **No collision** in any scenario; the final distance always equals $d_{des}$ (41 m at 20 m/s,
  14 m at 5 m/s, 32 m at 15 m/s, 25 / 41 / 55 m for the three time gaps).
- **S3:** the ego is capped at exactly $v_{set} = 25$ m/s while the lead leaves the 150 m range.
- **S4:** the lead enters the 150 m range at t ≈ 5 s, but FOLLOW only starts at t ≈ 12 s, when
  $a_d$ becomes smaller than $a_v$ — expected behaviour of the min-selection.
- **S5:** the ego reacts exactly at t = 20 s and 40 s (profiles on Webots time) and reaches 28 m/s
  without overshoot. (The residual `max_v_over_set` = 0.69 m/s in the CSV is the ego still
  decelerating more than 5 s after the 25 → 18 drop, not an overshoot.)
- **"Max d_des − d":** for S6 (t_gap 2.5 s) and S7 the large values come from the initial
  conditions (the car starts inside $d_{des}$). In S2 the 2.1 m is a real transient: the ego
  reacts to the lead's braking through the 0.5 s actuator lag.
- **S7:** CRITICAL from t = 0 to 2.44 s with braking at −5.96 m/s² (limit −6); minimum gap 11.2 m;
  direct transition CRITICAL → FOLLOW at 2.44 s, settled after 11.7 s.

## 6. Limitations

1. **Jerk at CRITICAL exit (S7).** When CRITICAL ends the ego is ~8 m/s slower than the lead, so
   the follow law asks for full acceleration: $a_{cmd}$ jumps from −6 to +2.5 m/s² in one step
   (0.02 s). The 0.5 s actuator lag smooths the real acceleration, but the command jerk is not
   acceptable for comfort.
2. **SPEED / FOLLOW label switching.** In steady following ($v_{ego} = v_{lead} \le v_{set}$,
   $d = d_{des}$) both $a_v$ and $a_d$ are ≈ 0; the reported mode depends on the sign of a tiny
   difference and switches (seen in S2). The command itself is continuous (it is a min), only the
   status label switches.
3. **Kinematic vehicle model.** First-order lag on acceleration, no engine / brake / tyre
   dynamics, no road slope, no aerodynamic drag, no actuator delay or rate limit.
4. **No sensor model.** Distance and speeds are exact (from Webots positions), with no noise, no
   delay, no dropouts, no field of view; "lead detected" is simply $d < 150$ m.
5. **Single lane, single lead.** No lane changes except the instantaneous cut-in of S7, no target
   selection among several vehicles.
6. **Soft real time.** Webots, the bridge and Simulink run in separate processes connected by
   DDS on one PC. All validated runs had 100 % fresh commands, but timing is not guaranteed
   (an early test run lost commands when the end-of-run detector was too aggressive).

## 7. Possible improvements

1. **Hysteresis on the modes** — e.g. enter CRITICAL at $d < 0.5\,d_{des}$, leave it only above
   $0.6\,d_{des}$; switch SPEED ↔ FOLLOW on $a_d - a_v$ with a small dead band. Removes label
   switching and repeated CRITICAL entries.
2. **Jerk limit** — rate limiter on $a_{cmd}$ (e.g. ±2.5 m/s³), with a larger rate allowed only
   when braking harder, to keep emergency braking fast.
3. **Radar model** — noise, delay, range / field-of-view limits and target loss, plus a filter
   (e.g. Kalman) to estimate $d$ and $v_{lead}$.
4. **Model Predictive Control** — optimise the acceleration over a horizon with explicit
   constraints on $a$, jerk and $d \ge d_{min}$, instead of fixed gains and a min-selection.
5. Gain scheduling with speed, a stop-and-go mode (standstill and restart), and code generation
   of `acc_controller` for a real ECU target.

## 8. How to reproduce

```matlab
cd <project folder>                           % the folder of this repository
cd simulink; build_acc_models; cd ..          % build the three models
addpath('tests', 'simulink');
run('tests/stage4_run.m')                      % Simulink only, 3 scenarios
stage6_run_all                                 % all closed-loop scenarios (~15 min)
stage6_report                                  % summary CSV + per-scenario plots
make_report_figures                            % 300 dpi figures in results/figures/
run('tests/demo_run.m')                        % live demo: S7 then S1, Webots visible
```
