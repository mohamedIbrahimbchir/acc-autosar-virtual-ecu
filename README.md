# ACC on an AUTOSAR virtual ECU (Webots + ROS 2 + MATLAB/Simulink)

![MATLAB](https://img.shields.io/badge/MATLAB%2FSimulink-R2023a-orange)
![AUTOSAR](https://img.shields.io/badge/AUTOSAR-Classic-1f6feb)
![Webots](https://img.shields.io/badge/Webots-R2025a-red)
![ROS 2](https://img.shields.io/badge/ROS%202-ROS%20Toolbox-22314E)
![MIL](https://img.shields.io/badge/MIL-4%2F4%20PASS-brightgreen)
![SIL](https://img.shields.io/badge/SIL-16%2F16%20PASS-brightgreen)

**Author:** Mohamed Ibrahim Bchir, third-year engineering student at ENET'Com (Electronic Communication
Systems Engineering). GitHub: [mohamedIbrahimbchir](https://github.com/mohamedIbrahimbchir).

Educational project (engineering school, ENET'Com): an **Adaptive Cruise Control (ACC)** developed
model-based in Simulink, run as a virtual ECU against a **Webots** vehicle simulation over
**ROS 2**, with **AUTOSAR Classic** code generation and **SIL** back-to-back testing.

The ACC keeps the speed chosen by the driver and, when a slower car is ahead, slows down and keeps a
safe gap (5 m + 1.8 s × speed). It is a level-1 ADAS (longitudinal control only), designed against ISO 15622.

<p align="center">
  <img src="docs/images/webots_3d.png" alt="Webots demo, phase P3: the ego car follows a slower lead car, with the ACC state and values displayed on screen" width="100%">
  <br><em>Webots demo, phase P3: the ego car (foreground) follows a slower car at 20 m/s (background). On screen: set speed 25 m/s, ego 20.4 m/s, gap 42.5 m for a desired 41.7 m, request −0.10 m/s².</em>
</p>

## Results at a glance

| Test | Result |
|---|---|
| Model-in-the-Loop (scenarios S1–S4) | **4/4 PASS**: no collision, acceleration within [−3.5, +2.0] m/s², jerk ≤ 2.5 m/s³ |
| Software-in-the-Loop back-to-back | **16/16 PASS**: generated C code vs model, maximum deviation **0** |
| Webots demo (120 s, 9 driving situations) | **9/9 phases PASS** (10/10 checks with the global one), min gap 5.2 m |
| AUTOSAR | 3 SWCs + composition exported; all 21 ports identical in SWC and composition ARXML |

---

## 1. How it works: the closed loop

Every 20 ms, Webots measures the scene, ROS 2 carries the measurements to the Simulink ECU, the three
AUTOSAR components compute an acceleration, and ROS 2 carries it back to the ego car. The command
moves the car, which changes the next measurements: this is the "in the loop".

```mermaid
flowchart LR
    W["1 · Webots<br/>lead car + ego car<br/>(supervisor = virtual sensors)"]
    R1["2 · ROS 2 topics<br/>/vehicle/distance, /vehicle/ego_speed,<br/>/vehicle/lead_speed, /driver/*"]
    S["3 · Simulink ACC_ROS<br/>RadarProc → AccCtrl → LongCmd<br/>(AUTOSAR SWCs)"]
    R2["4 · ROS 2 topics<br/>/acc/command, /acc/status"]
    W --> R1 --> S --> R2 -->|"ego applies the acceleration<br/>(next 20 ms step)"| W
```

In a real car, ROS 2 would be replaced by the **CAN bus (500 kbit/s)**: the engine ECU and the ESP
already sit on it, it is robust, it gives priority to important messages, and the ACC uses only about
1 % of its bandwidth.

## 2. The three AUTOSAR software components

<p align="center">
  <img src="simple/results/ACC_Composition.png" alt="AUTOSAR composition: RadarProc, AccCtrl and LongCmd software components" width="100%">
  <br><em>The AUTOSAR composition: three software components in a chain, 7 inputs, 3 outputs, 21 ports.</em>
</p>

| Component | Role | Inputs (R-ports) | Outputs (P-ports) |
|---|---|---|---|
| `RadarProc_SWC` | **Perceive**: plausibility checks, lead speed | RadarDistance, RadarRelSpeed, RadarValid, WheelSpeed | Distance, LeadSpeed, TargetValid, EgoSpeed |
| `AccCtrl_SWC` | **Decide**: state machine + control law + limits | EgoSpeed, LeadSpeed, Distance, TargetValid, SetSpeed, AccSwitch, BrakePedal | AccelRequest, AccState |
| `LongCmd_SWC` | **Act**: torque or brake request | AccelRequest, EgoSpeed (reserved) | EngineTorqueReq, BrakeDecelReq |

Each component has two runnables: `Init` at start-up and `Step` every **20 ms**, with sender-receiver
ports in SI units.

### 2.1 RadarProc_SWC: sensor processing

<p align="center"><img src="docs/images/radarproc.png" alt="RadarProc_SWC Simulink model" width="85%"></p>

- **LeadSpeedCalc** computes the speed of the car ahead: `LeadSpeed = WheelSpeed + RadarRelSpeed`
  (e.g. 25 + (−5) = 20 m/s).
- **RangeCheck** checks that each value is physically possible (below).
- **TargetValidity**: `TargetValid = RadarValid AND ChecksOK`. If the target is not valid, the ACC
  ignores the distance.

<p align="center"><img src="docs/images/rangecheck.png" alt="RangeCheck subsystem: three interval tests combined by an AND" width="75%"></p>

Distance must be in [0.2 ; 250] m (the radar range) and both speeds in [0 ; 70] m/s.

### 2.2 AccCtrl_SWC: the core of the ACC

<p align="center"><img src="docs/images/accctrl.png" alt="AccCtrl_SWC top level: ControlLaw, ModeLogic, RequestShaping" width="85%"></p>

Three blocks, three questions: **ControlLaw** (how much to accelerate?), **ModeLogic** (are we allowed
to control the car?) and **RequestShaping** (how to send it safely and comfortably?).

#### State machine (Stateflow)

<p align="center"><img src="docs/images/modelogic.png" alt="Stateflow state machine OFF, STANDBY, ACTIVE" width="85%"></p>

```mermaid
stateDiagram-v2
    [*] --> OFF
    OFF --> STANDBY: AccSwitch ON / armed = true
    STANDBY --> ACTIVE: armed and speed > 8.3 m/s (30 km/h) and no brake
    ACTIVE --> STANDBY: brake pedal / armed = false
    STANDBY --> OFF: AccSwitch OFF
    ACTIVE --> OFF: AccSwitch OFF (priority 1)
```

- **STANDBY** = switched on but idle: it monitors its inputs, its request is 0.
- After a brake press the ACC stays in STANDBY until the switch is turned OFF and ON again (`armed`):
  it never re-engages by itself.
- Once ACTIVE, it stays active down to standstill, so it can stop behind a car that stops.

#### Control law

<p align="center"><img src="docs/images/controllaw.png" alt="ControlLaw: speed control, distance control, min and TargetSelect switch" width="85%"></p>

```
d_des = 5 + 1.8 · v_ego                                  desired gap (41 m at 72 km/h)
a_v   = 0.4 · (v_set − v_ego)                            acceleration to reach the set speed
a_d   = 0.2 · (d − d_des) + 0.6 · (v_lead − v_ego)       acceleration to keep the gap (with anticipation)
a     = min(a_v, a_d)   if the target is valid,   a_v otherwise
```

The **minimum** always keeps the most cautious request. Examples with a set speed of 25 m/s:

| Situation | a_v | a_d | Result |
|---|---|---|---|
| Closing in: ego 25, lead 20 m/s at 60 m | 0 | −1.0 | −1.0, gentle braking |
| Well placed: ego 20, lead 20 m/s at 41 m | +2.0 | 0 | 0, stays behind |
| Too close: ego 20, lead 20 m/s at 30 m | +2.0 | −2.2 | −2.2, brakes |
| Lead faster than set speed: lead 28 m/s | 0 | +3.8 | 0, stays at 25 m/s |

#### Request shaping

<p align="center"><img src="docs/images/requestshaping.png" alt="RequestShaping: saturation, gates and jerk limiter" width="85%"></p>

1. **Saturation**: acceleration limited to [−3.5 ; +2.0] m/s² (comfort).
2. **Jerk limiter**: change limited to 2.5 m/s³, i.e. at most 0.05 m/s² per 20 ms step (no jolt).
3. **Gates**: the request is 0 whenever the state is not ACTIVE. `GateIn` makes activation start from 0
   (no jump); `GateOut` releases the car immediately when the driver brakes.

### 2.3 LongCmd_SWC: actuator request

<p align="center"><img src="docs/images/longcmd.png" alt="LongCmd_SWC: traction and braking branches" width="85%"></p>

- `a ≥ 0` → engine torque request `= m · a · r = 1650 × a × 0.31` N·m, no braking.
- `a < 0` → brake deceleration request `= −a` m/s², no torque.
- Torque and braking are never requested at the same time. `EgoSpeed` is a reserved port.

---

## 3. Verification

### 3.1 Model-in-the-Loop (MIL)

<p align="center"><img src="docs/images/acc_mil.png" alt="ACC_MIL test harness: environment, scenario and the AUTOSAR chain" width="70%"></p>

The `ACC_MIL` harness closes the loop around the three SWCs (used as model references, the exact
models that become C code): a simple vehicle (integrator + 0.3 s lag), a lead car, an ideal radar and
a scenario block for the driver inputs.

| Scenario | What happens | Result |
|---|---|---|
| S1 free cruise | accelerate from 20 to 30 m/s, no target | PASS: 30.00 m/s, jerk max 2.50 m/s³ |
| S2 following | slower lead at 20 m/s | PASS: final gap 41.0 m = d_des |
| S3 lead stops | lead brakes at −3 m/s² to a stop | PASS: stops 5.0 m behind, braking max −2.91 m/s² |
| S4 faults | radar invalid 15–18 s, then brake pedal | PASS: speed control only, then STANDBY with zero request |

<p align="center">
  <img src="simple/results/tests/S3.png" alt="Scenario S3: speeds, gap, acceleration and state" width="70%">
  <br><em>S3: the gap follows d_des down to 5 m; braking is smooth (jerk limit) and never reaches −3.5 m/s².</em>
</p>

### 3.2 Software-in-the-Loop (SIL)

The same four scenarios are run twice: once with the models (`Normal` mode = MIL) and once with the
**generated C code compiled with MinGW and executed** (`Software-in-the-loop (SIL)` mode). Four signals
are compared sample by sample (2001 to 3001 samples per scenario):

| Scenario | AccelRequest | AccState | EngineTorqueReq | BrakeDecelReq |
|---|---|---|---|---|
| S1 | 0 | 0 | 0 | 0 |
| S2 | 0 | 0 | 0 | 0 |
| S3 | 0 | 0 | 0 | 0 |
| S4 | 0 | 0 | 0 | 0 |

Maximum absolute deviation (tolerance 1e-6): **16/16 PASS, the code is bit-identical to the model.**
Source: [`simple/results/sil/sil_summary.csv`](simple/results/sil/sil_summary.csv).

### 3.3 Webots demo (120 s, real time)

<p align="center">
  <img src="docs/images/webots_window.png" alt="Webots window during the demo: scene tree, 3D view with on-screen labels, and the bridge console log" width="100%">
  <br><em>The Webots window during the demo: the scene (lead BMW X5, ego Tesla Model 3, supervisor <code>acc_bridge_simple</code>), the 3D view with the phase and ACC values, and the bridge log (state, speeds, gap, request every second).</em>
</p>

The overview figure below is drawn from the run logs at the end of the demo:

<p align="center">
  <img src="simple/results/webots/demo_full.png" alt="Webots demo overview: speeds, gap, acceleration and state over 120 s with phases P1 to P9" width="100%">
</p>

| Phase | What happens | Check |
|---|---|---|
| P1 | ACC off, driver at 15 m/s | OFF, 15.00 m/s |
| P2 | ACC on, set speed 25 m/s | speed control, 24.65 m/s |
| P3 | catches up a slower car (20 m/s) | following, gap 42.2 m for d_des 41.6 m |
| P4 | lead slows to 15 m/s | following, gap 32.3 m for d_des 32.2 m |
| P5 | lead speeds up to 28 m/s | back to speed control at 24.90 m/s |
| P6 | lead at 22 m/s, then radar invalid for 7 s (about 71.5–78.5 s) | speed control only (+1.10 m/s²), min gap 27.7 m |
| P7 | driver brakes | STANDBY, zero request, driver in control |
| P8 | switch OFF then ON | ACTIVE again |
| P9 | lead brakes at −3 m/s² to a stop | stops 5.2 m behind, no collision |

During the radar loss (P6) the ACC accelerates towards the set speed; when the radar comes back the gap
is too small, so it brakes at its −3.5 m/s² limit to rebuild it. A degraded mode (no acceleration
during a radar loss) is the planned improvement.

---

## 4. AUTOSAR Classic code generation

<p align="center"><img src="docs/images/codegen_report.png" alt="Embedded Coder report for AccCtrl_SWC: autosar.tlc target, C files, ARXML and RTE headers" width="100%"></p>

Embedded Coder (target `autosar.tlc`) generates, for each SWC in `simple/results/<SWC>/`:

- the C code (`<SWC>.c/.h`) with the `Init` and `Step` runnables;
- the ARXML description (component, interfaces, data types, timing at 20 ms);
- RTE stub headers, so the code compiles alone (the real RTE would come from an integration tool);
- an HTML report with model-to-code traceability.

Real generated code of `LongCmd_SWC` (every line is commented with the block it comes from):

```c
/* Model step function */
void LongCmd_Step(void)
{
  float64 tmp;

  /* Saturate: '<Root>/PositivePart' ... */
  tmp = Rte_IRead_Step_AccelRequest_AccelRequest();

  /* Outport: '<Root>/EngineTorqueReq' incorporates: Gain: '<Root>/Torque_m_a_r' */
  Rte_IWrite_Step_EngineTorqueReq_EngineTorqueReq(511.5 * fmax(tmp, 0.0));

  /* Outport: '<Root>/BrakeDecelReq' incorporates: Gain: '<Root>/Decel_minus_a' */
  Rte_IWrite_Step_BrakeDecelReq_BrakeDecelReq(-fmin(tmp, 0.0));
}
```

The component only reads and writes its ports through the RTE (`Rte_IRead_…` / `Rte_IWrite_…`): it
knows nothing about the bus or the hardware, which is what makes it reusable.

---

## 5. Safety (HARA, ISO 26262-aligned)

Preliminary hazard analysis of the simple version (ASIL = S + E + C: 10 → D, 9 → C, 8 → B, 7 → A):

| Hazard | S | E | C | ASIL | Realised in the model by |
|---|---|---|---|---|---|
| H1 unintended acceleration → collision ahead | S3 | E4 | C2 | C | +2.0 m/s² saturation, RangeCheck / TargetValid |
| H2 unintended braking → rear-end collision | S2 | E4 | C2 | B | −3.5 m/s² saturation, jerk limiter |
| H3 insufficient braking when the lead slows | S3 | E4 | C2 | C | anticipation term 0.6 · (v_lead − v_ego); AEB in the full version |
| H4 ACC does not release when the driver brakes | S3 | E3 | C2 | B | ACTIVE → STANDBY, GateOut sets the request to 0 |
| H5 ACC re-engages by itself after braking | S2 | E3 | C2 | A | `armed` flag: OFF then ON required |

The full version has a formal HARA (`docs/hara.md`, 6 hazards, ASIL B to C) and four dedicated
safety mechanisms.

---

## Two versions in this repository

| Version | Where | Content |
|---|---|---|
| **Simple AUTOSAR ACC** (this page) | branch `simple-autosar`, tag `demo-simple-2026-11-20`, folder [`simple/`](simple/) (French README: [`simple/README_FR.md`](simple/README_FR.md)) | 3 AUTOSAR Classic SWCs, MIL tests, C code + ARXML, AUTOSAR composition, SIL back-to-back, Webots demo |
| **Full version** | tag `demo-2026-11-20` (folders `simulink/`, `tests/`, `docs/`, `results/`) | ACC v2 (Stateflow, ISO 15622 limits, safety mechanisms), separate AEB/FCW function (UN R152), ESC arbitration, dynamic vehicle model, radar sensor model, HARA / safety goals, requirements traceability, AUTOSAR code generation of the ACC and AEB controllers |

`main` contains both: the full version at the root and the simple version in `simple/`. The original
v1 controller (stages 1–6) is frozen at tag `v1.0`.

## Tools and versions

| Tool | Version / note |
|---|---|
| MATLAB / Simulink | R2023a with Stateflow, Embedded Coder, AUTOSAR Blockset, ROS Toolbox (built-in ROS 2), Requirements Toolbox (full version) |
| Webots | R2025a (only for the Webots demos) |
| ROS 2 | through MATLAB ROS Toolbox only (no separate ROS 2 installation) |
| C compiler | MinGW-w64 8.1 (`MW_MINGW64_LOC`), used for SIL and by the Webots MATLAB controller |
| OS | Windows 10 |

## How to run (simple version)

In MATLAB R2023a, from the `simple/` folder:

| Command | What it does | Expected result |
|---|---|---|
| `run_tests` | MIL scenarios S1–S4 | 4/4 PASS, figures in `results/tests/` |
| `build_autosar_simple` | checks there is no continuous sample time, then generates C code, ARXML and HTML report | `results/<SWC>/` |
| `run_sil` | S1–S4 in MIL and in SIL, sample-by-sample comparison | 16/16 PASS, `results/sil/sil_summary.csv` |
| `build_composition` | AUTOSAR architecture model, composition ARXML and diagram | `results/ACC_Composition/`, `results/ACC_Composition.png` |
| `build_ros_model`, then `run_webots_demo` | 120 s Webots demo, phases P1–P9, on-screen explanations, checks and overview figure | `results/webots/` |

The models are already in the repository. `build_models` rebuilds them from scratch.

`run_webots_demo` finds Webots through the `WEBOTS_HOME` environment variable (the installation folder,
e.g. `C:\Program Files\Webots`). When the variable isn't set, it uses `C:\Program Files\Webots`. Close
any open Webots window first.

Reproducibility was checked on a fresh clone with a fresh MATLAB process: `run_tests` 4/4,
`build_autosar_simple` OK, `run_sil` 16/16. The regenerated code differs from the committed code only
in timestamps, model version, checksums and UUIDs.

## Limits (please read)

- **Not certified.** The work is *designed against* ISO 15622 (ACC) and ISO 26262 (functional safety,
  ISO 26262-aligned process). It is not certified and makes no compliance claim. The HARA and safety
  documents are student work.
- **No RTE, BSW or real ECU.** The AUTOSAR part stops at SWC code, ARXML and composition: no RTE
  generation or basic software configuration, no target compiler or hardware (no PIL/HIL); SIL runs
  on the host PC.
- **Simplified models.** In the simple version the radar is ideal, the road is straight and flat, there
  is no driving resistance, and the vehicle has a 0.3 s lag (MIL) or a kinematic lag (Webots). With
  braking limited to −3.5 m/s², ACC alone cannot stop for a lead that brakes hard while the ego is still
  closing in at speed: this is what the AEB function in the full version is for.
- **No degraded mode** in the simple version: during a radar loss the ACC accelerates towards the set
  speed (see P6).
- **Full version, open items:** Stage 11a/11b regressions and the Stage 11c FTTI runs are to be
  repeated after the ESC arbitration fix (`results/stage11c/` numbers are not valid yet); MISRA /
  guideline checks are not done yet.
- **Third-party documents are not included.** The standards and radar data sheet PDFs
  (`docs/standards/`) are not in the repository; see `docs/standards/README.md`.
- **Paths:** the scripts use no absolute project path. Some committed run logs and generated HTML
  reports contain the absolute path of the machine where they were produced.

## Repository layout

```
simple/            simple AUTOSAR ACC (models, scripts, Webots demo, results, README_FR.md)
docs/images/       screenshots used in this README
simulink/          full version: ACC v2, AEB, vehicle and radar models, build scripts
tests/             full version: MIL test scripts (stages 4-11), Webots demo (v1)
docs/              requirements, HARA, SOTIF, safety concept (draft), architecture, demo script
results/           full version: test logs, figures, AUTOSAR code of ACC v2 and AEB
worlds/, controllers/   Webots world and MATLAB supervisor bridge (v1)
```
