# ACC on an AUTOSAR virtual ECU (Webots + ROS 2 + MATLAB/Simulink)

**Author:** Mohamed Ibrahim Bchir, third-year engineering student at ENET'Com (Electronic Communication
Systems Engineering). GitHub: [mohamedIbrahimbchir](https://github.com/mohamedIbrahimbchir).

Educational project (engineering school, ENET'Com): an **Adaptive Cruise Control (ACC)** developed
model-based in Simulink, run as a virtual ECU against a **Webots** vehicle simulation over
**ROS 2**, with **AUTOSAR Classic** code generation and **SIL** back-to-back testing.

The work follows a staged V-cycle: requirements and HARA, design, model-in-the-loop (MIL) tests,
code generation, software-in-the-loop (SIL), and closed-loop demonstration.

## Two versions in this repository

| Version | Where | Content |
|---|---|---|
| **Simple AUTOSAR ACC** | branch `simple-autosar`, tag `demo-simple-2026-11-20`, folder [`simple/`](simple/) (French README: [`simple/README_FR.md`](simple/README_FR.md)) | 3 AUTOSAR Classic SWCs (RadarProc, AccCtrl, LongCmd), MIL tests, C code + ARXML, AUTOSAR composition, SIL back-to-back, Webots demo |
| **Full version** | tag `demo-2026-11-20` (folders `simulink/`, `tests/`, `docs/`, `results/`) | ACC v2 (Stateflow, ISO 15622 limits, safety mechanisms), separate AEB/FCW function, ESC arbitration, dynamic vehicle model, radar sensor model, HARA / safety goals, requirements traceability, AUTOSAR code generation of the ACC and AEB controllers |

After the merge, `main` contains both: the full version at the root and the simple version in
`simple/`. The original v1 controller (stages 1–6) is frozen at tag `v1.0`.

### Simple AUTOSAR ACC (signal chain)

```
radar + wheel speed ─▶ RadarProc_SWC ─▶ AccCtrl_SWC ─▶ LongCmd_SWC ─▶ engine torque / brake decel
                     (range checks)    (OFF/STANDBY/ACTIVE, speed &   (a ≥ 0: torque = m·a·r,
driver: switch, set speed, brake ─────▶ distance control, limits)      a < 0: brake decel = −a)
```

- **Interfaces:** sender-receiver ports, SI units.
- **Runnables:** `Init` plus `Step` every 20 ms.
- **Readability:** at most ~6 blocks per level, a coloured area per function, an annotation (in French) on every level.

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
| `run_tests` | MIL scenarios S1–S4 (free cruise, following, lead brakes to a stop, radar invalid + brake) | 4/4 PASS, figures in `results/tests/` |
| `build_autosar_simple` | checks there is no continuous sample time, then generates C code, ARXML and HTML report (model-to-code traceability) | `results/<SWC>/` |
| `run_sil` | S1–S4 in MIL and in SIL (generated code compiled and executed), sample-by-sample comparison | 16/16 PASS, `results/sil/sil_summary.csv` |
| `build_composition` | AUTOSAR architecture model, composition ARXML and diagram | `results/ACC_Composition/`, `results/ACC_Composition.png` |
| `build_ros_model`, then `run_webots_demo` | 120 s Webots demo, phases P1–P9, with on-screen explanations, checks and overview figure | `results/webots/` |

The models are already in the repository. `build_models` rebuilds them from scratch.

`run_webots_demo` finds Webots through the `WEBOTS_HOME` environment variable (the installation folder, e.g. `C:\Program Files\Webots`). When the variable isn't set, it uses `C:\Program Files\Webots`. Close any open Webots window first.

Reproducibility was checked on a fresh clone of `simple-autosar` with a fresh MATLAB process: `run_tests` 4/4, `build_autosar_simple` OK, `run_sil` 16/16. The regenerated code differs from the committed code only in timestamps, model version, checksums and UUIDs.

## Key results (simple version)

| Test | Result |
|---|---|
| MIL (S1–S4) | **4/4 PASS**: no collision, acceleration within [−3.5, +2.0] m/s², jerk ≤ 2.5 m/s³ while ACTIVE, stops 5.0 m behind a lead that brakes to a stop |
| SIL back-to-back | **16/16 PASS**: AccelRequest, AccState, EngineTorqueReq and BrakeDecelReq, maximum deviation **0** (bit-identical) |
| Webots demo | **9/9 phases PASS** (10/10 checks including the global one): min gap 5.2 m, max jerk 2.50 m/s³, P6 radar loss handled by speed control only |
| AUTOSAR | 3 SWCs + composition exported; port, interface and data-element names identical in SWC and composition ARXML |

## Limits (please read)

- **Not certified.** The work is *designed against* ISO 15622 (ACC) and ISO 26262 (functional safety, ISO 26262-aligned process). It is not certified and makes no compliance claim. The HARA and safety documents are student work.
- **No RTE, BSW or real ECU.** The AUTOSAR part stops at SWC code, ARXML and composition:
  - no RTE generation or basic software configuration;
  - no target compiler or hardware;
  - SIL runs on the host PC.
- **Simplified models.**
  - Vehicle and radar are idealised. In the simple version the radar is ideal, there is no driving resistance, and the vehicle has a 0.3 s lag (MIL) or a kinematic lag of 0.5 s (Webots).
  - With braking limited to −3.5 m/s², ACC alone cannot stop for a lead that brakes hard while the ego is still closing in at speed. This is expected, and it is what the AEB function in the full version is for.
- **Full version, open items:**
  - **ESC arbitration fix:** Stages 9 and 10 were re-run after it. Stage 11a/11b regressions and the Stage 11c FTTI runs are still to be repeated.
  - **Stage 11c:** the FTTI numbers in `results/stage11c/` are not valid yet (see the README there).
  - **Stage 13:** MISRA / guideline checks are not done yet.
- **Third-party documents are not included.** The standards and radar data sheet PDFs (`docs/standards/`) are not in the repository; see `docs/standards/README.md` for where to get them.
- **Paths:** the scripts use no absolute project path; they work from wherever the repository is cloned. Some committed run logs and generated HTML reports contain the absolute path of the original working folder (`C:\Users\...`), which comes from the machine where they were produced.

## Repository layout

```
simple/            simple AUTOSAR ACC (models, scripts, Webots demo, results, README_FR.md)
simulink/          full version: ACC v2, AEB, vehicle and radar models, build scripts
tests/             full version: MIL test scripts (stages 4-11), Webots demo (v1)
docs/              requirements, HARA, SOTIF, safety concept (draft), architecture, demo script
results/           full version: test logs, figures, AUTOSAR code of ACC v2 and AEB
worlds/, controllers/   Webots world and MATLAB supervisor bridge (v1)
```
