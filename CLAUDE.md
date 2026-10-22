# ACC Project — Adaptive Cruise Control (Webots + ROS 2 + MATLAB/Simulink)

Educational simulation project (engineering student, ENET'Com). Goal: two vehicles in Webots; the ego vehicle
keeps a cruise speed and adapts to the lead vehicle. ROS 2 for communication, Simulink = virtual ECU.

## Environment (already validated — do not change)
- OS: Windows 10 Pro (native, no WSL, no native ROS 2 install)
- MATLAB R2023a with Simulink + ROS Toolbox 2.0 (built-in ROS 2, Foxy) — tested OK
- Webots R2025a — tested OK
- ROS 2 = MATLAB ROS Toolbox only. Use `ros2 topic list`, `ros2 topic echo` from the MATLAB prompt.
- MATLAB executable: `C:\Program Files\MATLAB\R2023a\bin\matlab.exe`
- Run MATLAB scripts headless with: `matlab -batch "script_name"`
- Run Webots headless with: `webots --batch --mode=fast --stdout --stderr worlds\acc_highway.wbt`

## Known setup
- MinGW-w64 8.1 installed at `C:\mingw64`, with environment variable `MW_MINGW64_LOC` pointing to it.
  Required by the Webots MATLAB launcher (`loadlibrary` of the controller library); without it the
  controller MATLAB hangs and no log is written.

## Architecture
Webots (vehicles) → Supervisor MATLAB controller `acc_bridge.m` → ROS 2 topics → Simulink ACC → ROS 2 → acc_bridge → vehicles

- The supervisor moves both cars kinematically (sets `translation`) using a longitudinal model:
  `a_dot = (a_cmd - a) / tau`, tau = 0.5 s, a in [-6, 2.5] m/s^2.
- Vehicles: DEF `LEAD` and DEF `EGO` (simple car PROTOs, controller `<none>`), on a StraightRoadSegment along +x.
- Distance = x_lead - x_ego - 4.6 m (bumper to bumper), computed from Webots positions.

## ROS 2 topics (std_msgs/Float64 unless noted)
- `/vehicle/ego_speed`, `/vehicle/lead_speed`, `/vehicle/distance` (published by acc_bridge)
- `/vehicle/sim_time` (Webots simulation time in s, published by acc_bridge; Simulink uses it
  as scenario time for the v_set / t_gap profiles)
- `/acc/command` (acceleration command, published by Simulink)
- `/acc/status` (controller mode, published by Simulink)

## ACC law (first version)
- d_des = d_min + t_gap * v_ego (d_min = 5 m, t_gap = 1.8 s)
- Speed mode: a = Kv (v_set - v_ego)
- Follow mode: a = Kd (d - d_des) + Kr (v_lead - v_ego)
- Command = min(speed mode, follow mode), saturated to [-6, 2.5] m/s^2

## Project folder layout
```
acc_project/
  CLAUDE.md
  worlds/acc_highway.wbt
  controllers/acc_bridge/acc_bridge.m
  simulink/          (ACC model + build scripts)
  results/           (CSV logs, plots)
```

## Stages
1. Environment setup — DONE
2. Webots world + two vehicles moving + distance (no ROS 2) — DONE
3. ROS 2 integration (acc_bridge publishes measurements, verify with ros2 topic echo) — DONE
4. Simulink ACC controller, tested alone (no Webots) — DONE
5. Closed loop Webots ↔ ROS 2 ↔ Simulink — DONE
6. Test scenarios (constant lead, lead brakes, lead accelerates, approaching slower car, set-speed change, different time gaps) — DONE
7. Graphs + technical report

## Working rules
- One stage at a time. Do not start the next stage until the current one is tested and I confirm.
- Prefer scripts over GUI clicks (build Simulink models with `new_system`/`add_block`/`add_line`).
- Keep it simple: no AI, no vision, no radar model, no extra simulators.
- Provide complete files, not templates. Explain briefly what each file does and how to test it.
- Save logs to `results/` as CSV and generate speed/distance plots for each test.
