function build_acc_v2(part)
% BUILD_ACC_V2  Build the Stage 9 models by script (v1 models are not touched).
%
%   simulink/acc_controller_v2.slx  ACC v2 virtual ECU (referenced model, 0.02 s)
%     In : 1 v_ego  2 v_lead  3 distance  4 target_valid  5 meas_fresh
%          (... 14 accel_pedal)  15 meas_new (1 = new radar measurement this step, Stage 11b)
%          6 main_sw  7 set_btn  8 resume_btn  9 cancel_btn  10 speed_up_btn
%          11 speed_down_btn  12 gap_btn  13 brake_pedal  14 accel_pedal
%     Out: 1 a_req  2 acc_state (0 OFF, 1 STANDBY, 2 ACTIVE.SPEED, 3 ACTIVE.FOLLOWING)
%          3 v_set_disp  4 t_gap_disp  5 target_disp  6 takeover_req  7 brake_light
%          8 fault  9 trans_id (last state-machine transition, T01..T10)  10 sm02_limited
%     Chain: HMI_Inputs -> ACC_StateMachine (Stateflow)
%            ControlLaw_Core (v1 law) -> Driver_Overrides -> ISO_Limits
%            -> SM03_Degradation -> SM02_OutputLimiter -> a_req
%            SM01_InputPlausibility, SM04_StateMonitor, Takeover_Request, HMI_Outputs
%     Parameters: acc2_params.m. Safety-mechanism logic: acc2_sm0*.m (pure functions,
%     also unit-tested by tests/stage9_run.m).
%
%   simulink/acc_v2_harness.slx  MIL harness: acc_controller_v2 + driver inputs from
%     the workspace + driver model + plant variant (slb_add_plant_variant: KINEMATIC =
%     v1 lag 0.5 s, DYNAMIC = vehicle_model.slx; base variable PLANT_MODEL 1 / 2).
%     Workspace: drv (N x 11: t, main, set, resume, cancel, up, down, gap, brake,
%     accel, fault_mode), lead_profile [t v], v_ego0, d0, drv_react (0/1),
%     brake_decel, accel_drv, slope_profile [t rad], PLANT_MODEL.
%     Logs v2log (StructureWithTime, 18 signals).
%
%   Requirement links: every block / state / transition to its requirement in
%   acc_requirements.slreqx (stored in acc_controller_v2~mdl.slmx).
%
% Usage:  matlab -batch "cd simulink; build_acc_v2"            controller + harness + links
%         matlab -batch "cd simulink; build_acc_v2('harness')"  harness only (controller untouched)

if nargin < 1
  part = 'all';
end
here = fileparts(mfilename('fullpath'));
addpath(here);
if strcmp(part, 'all')
  build_controller(here);
end
build_harness(here);
if strcmp(part, 'all')
  link_requirements(here);
  export_chart_image(here);
end
fprintf('build_acc_v2 (%s): done\n', part);
end

% =========================================================================
function build_controller(folder)
mdl = 'acc_controller_v2';
P = acc2_params();
slreq.clear();                                  % drop links of a previous build
link_file = fullfile(folder, [mdl '~mdl.slmx']);
if exist(link_file, 'file')
  delete(link_file);
end
new_model(mdl, folder);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
          'FixedStep', num2str(P.DT), 'StopTime', '60');

% --- Root inports / outports ----------------------------------------------
in_names = {'v_ego', 'v_lead', 'distance', 'target_valid', 'meas_fresh', 'main_sw', ...
            'set_btn', 'resume_btn', 'cancel_btn', 'speed_up_btn', 'speed_down_btn', ...
            'gap_btn', 'brake_pedal', 'accel_pedal', 'meas_new'};
for i = 1:numel(in_names)
  y = 30 + 45 * (i - 1);
  add_block('simulink/Sources/In1', [mdl '/' in_names{i}], ...
            'Position', [20, y, 50, y + 14], 'SampleTime', num2str(P.DT));
end
out_names = {'a_req', 'acc_state', 'v_set_disp', 't_gap_disp', 'target_disp', ...
             'takeover_req', 'brake_light', 'fault', 'trans_id', 'sm02_limited'};
for i = 1:numel(out_names)
  y = 30 + 50 * (i - 1);
  add_block('simulink/Sinks/Out1', [mdl '/' out_names{i}], 'Position', [1900, y, 1930, y + 14]);
end

% --- Subsystems ------------------------------------------------------------
build_hmi_inputs(mdl, P);
build_sm01(mdl);
build_vlow(mdl, P);
build_core(mdl, P);
build_hysteresis(mdl, P);
build_overrides(mdl);
build_iso_limits(mdl, P);
build_takeover(mdl);
build_sm03(mdl);
build_sm02(mdl);
build_sm04(mdl);
build_hmi_outputs(mdl);
build_chart(mdl);

% Fault = SM-01 fault OR SM-04 fault (one step delayed: breaks the loop
% state -> monitor -> state machine)
add_block('simulink/Discrete/Unit Delay', [mdl '/SM04_delay'], ...
          'InitialCondition', '0', 'SampleTime', num2str(P.DT), 'Position', [1640, 840, 1670, 870]);
add_block('simulink/Logic and Bit Operations/Logical Operator', [mdl '/Fault_OR'], ...
          'Operator', 'OR', 'Inputs', '2', 'Position', [560, 700, 590, 740]);
% Previous ACC output for the bumpless transfer of ISO_Limits
add_block('simulink/Discrete/Unit Delay', [mdl '/Out_delay'], ...
          'InitialCondition', '0', 'SampleTime', num2str(P.DT), 'Position', [1640, 920, 1670, 950]);
% follow_req into the state machine one step delayed (breaks v_set -> a_v -> follow_req loop)
add_block('simulink/Discrete/Unit Delay', [mdl '/Follow_delay'], ...
          'InitialCondition', '0', 'SampleTime', num2str(P.DT), 'Position', [560, 760, 590, 790]);

% --- Wiring ------------------------------------------------------------------
L = @(a, b) link(mdl, a, b);
hmi_in = {'main_sw', 'set_btn', 'resume_btn', 'cancel_btn', 'speed_up_btn', ...
          'speed_down_btn', 'gap_btn', 'brake_pedal', 'accel_pedal'};
for i = 1:numel(hmi_in)
  L([hmi_in{i} '/1'], sprintf('HMI_Inputs/%d', i));
end
L('v_ego/1', 'SM01_InputPlausibility/1');
L('v_lead/1', 'SM01_InputPlausibility/2');
L('distance/1', 'SM01_InputPlausibility/3');
L('target_valid/1', 'SM01_InputPlausibility/4');
L('meas_fresh/1', 'SM01_InputPlausibility/5');
L('meas_new/1', 'SM01_InputPlausibility/6');
L('v_ego/1', 'LSRA_VLow/1');

L('SM01_InputPlausibility/2', 'Fault_OR/1');
L('SM04_delay/1', 'Fault_OR/2');
L('SM04_StateMonitor/1', 'SM04_delay/1');

% State machine inputs: main_on set resume cancel up dn brake v_ok_low inputs_ok fault follow_req v_ego
L('HMI_Inputs/1', 'ACC_StateMachine/1');
L('HMI_Inputs/2', 'ACC_StateMachine/2');
L('HMI_Inputs/3', 'ACC_StateMachine/3');
L('HMI_Inputs/4', 'ACC_StateMachine/4');
L('HMI_Inputs/5', 'ACC_StateMachine/5');
L('HMI_Inputs/6', 'ACC_StateMachine/6');
L('HMI_Inputs/8', 'ACC_StateMachine/7');
L('LSRA_VLow/1', 'ACC_StateMachine/8');
L('SM01_InputPlausibility/1', 'ACC_StateMachine/9');
L('Fault_OR/1', 'ACC_StateMachine/10');
L('Follow_delay/1', 'ACC_StateMachine/11');
L('v_ego/1', 'ACC_StateMachine/12');

% Control law core: v_ego v_lead distance v_set t_gap target_valid
L('v_ego/1', 'ControlLaw_Core/1');
L('v_lead/1', 'ControlLaw_Core/2');
L('distance/1', 'ControlLaw_Core/3');
L('ACC_StateMachine/3', 'ControlLaw_Core/4');
L('HMI_Inputs/7', 'ControlLaw_Core/5');
L('target_valid/1', 'ControlLaw_Core/6');

% Hysteresis: a_v a_d in_range
L('ControlLaw_Core/2', 'Mode_Hysteresis/1');
L('ControlLaw_Core/3', 'Mode_Hysteresis/2');
L('ControlLaw_Core/4', 'Mode_Hysteresis/3');
L('Mode_Hysteresis/1', 'Follow_delay/1');

% Overrides: a_core accel below_vlow
L('ControlLaw_Core/1', 'Driver_Overrides/1');
L('HMI_Inputs/9', 'Driver_Overrides/2');
L('LSRA_VLow/2', 'Driver_Overrides/3');

% ISO limits: a v_ego active a_out_prev (bumpless transfer)
L('Driver_Overrides/1', 'ISO_Limits/1');
L('v_ego/1', 'ISO_Limits/2');
L('ACC_StateMachine/2', 'ISO_Limits/3');
L('SM02_OutputLimiter/1', 'Out_delay/1');
L('Out_delay/1', 'ISO_Limits/4');

% SM-03: a active fault v_ego
L('ISO_Limits/1', 'SM03_Degradation/1');
L('ACC_StateMachine/2', 'SM03_Degradation/2');
L('Fault_OR/1', 'SM03_Degradation/3');
L('v_ego/1', 'SM03_Degradation/4');

% SM-02: a v_ego
L('SM03_Degradation/1', 'SM02_OutputLimiter/1');
L('v_ego/1', 'SM02_OutputLimiter/2');

% SM-04: state a_req
L('ACC_StateMachine/1', 'SM04_StateMonitor/1');
L('SM02_OutputLimiter/1', 'SM04_StateMonitor/2');

% Takeover: active in_range v_ego v_lead distance below_vlow
L('ACC_StateMachine/2', 'Takeover_Request/1');
L('ControlLaw_Core/4', 'Takeover_Request/2');
L('v_ego/1', 'Takeover_Request/3');
L('v_lead/1', 'Takeover_Request/4');
L('distance/1', 'Takeover_Request/5');
L('LSRA_VLow/2', 'Takeover_Request/6');

% HMI outputs: active in_range a_req tor_function tor_fault fault sm02_limited
L('ACC_StateMachine/2', 'HMI_Outputs/1');
L('ControlLaw_Core/4', 'HMI_Outputs/2');
L('SM02_OutputLimiter/1', 'HMI_Outputs/3');
L('Takeover_Request/1', 'HMI_Outputs/4');
L('SM03_Degradation/2', 'HMI_Outputs/5');
L('Fault_OR/1', 'HMI_Outputs/6');
L('SM02_OutputLimiter/2', 'HMI_Outputs/7');

% Root outputs
L('SM02_OutputLimiter/1', 'a_req/1');
L('ACC_StateMachine/1', 'acc_state/1');
L('ACC_StateMachine/3', 'v_set_disp/1');
L('HMI_Inputs/7', 't_gap_disp/1');
L('HMI_Outputs/1', 'target_disp/1');
L('HMI_Outputs/2', 'takeover_req/1');
L('HMI_Outputs/3', 'brake_light/1');
L('HMI_Outputs/4', 'fault/1');
L('ACC_StateMachine/4', 'trans_id/1');
L('HMI_Outputs/5', 'sm02_limited/1');

save_system(mdl, fullfile(folder, [mdl '.slx']));
fprintf('build_acc_v2: saved %s.slx\n', mdl);
end

% -------------------------------------------------------------------------
function build_hmi_inputs(mdl, P)
% Driver controls: levels -> boolean, buttons -> rising edges, gap selector.
s = new_subsystem(mdl, 'HMI_Inputs', [180, 30, 330, 420], ...
  {'main_sw', 'set_btn', 'resume_btn', 'cancel_btn', 'up_btn', 'dn_btn', 'gap_btn', 'brake_pedal', 'accel_pedal'}, ...
  {'main_on', 'set_ev', 'resume_ev', 'cancel_ev', 'up_ev', 'dn_ev', 't_gap', 'brake', 'accel'});
edge = {'set_btn', 'resume_btn', 'cancel_btn', 'up_btn', 'dn_btn', 'gap_btn'};
level = {'main_sw', 'brake_pedal', 'accel_pedal'};
outs_level = {'main_on', 'brake', 'accel'};
for i = 1:numel(level)
  c = [s '/is_' level{i}];
  y = 30 + 60 * i;
  add_block('simulink/Logic and Bit Operations/Compare To Constant', c, ...
            'relop', '>', 'const', '0.5', 'OutDataTypeStr', 'boolean', 'Position', [150, y, 200, y + 30]);
  link(s, [level{i} '/1'], ['is_' level{i} '/1']);
  link(s, ['is_' level{i} '/1'], [outs_level{i} '/1']);
end
outs_edge = {'set_ev', 'resume_ev', 'cancel_ev', 'up_ev', 'dn_ev'};
for i = 1:numel(edge)
  y = 260 + 60 * i;
  c = [s '/is_' edge{i}];
  r = [s '/rise_' edge{i}];
  add_block('simulink/Logic and Bit Operations/Compare To Constant', c, ...
            'relop', '>', 'const', '0.5', 'OutDataTypeStr', 'boolean', 'Position', [150, y, 200, y + 30]);
  add_block('simulink/Logic and Bit Operations/Detect Rise Positive', r, ...
            'vinit', '0', 'Position', [250, y, 310, y + 30]);
  link(s, [edge{i} '/1'], ['is_' edge{i} '/1']);
  link(s, ['is_' edge{i} '/1'], ['rise_' edge{i} '/1']);
  if i <= numel(outs_edge)
    link(s, ['rise_' edge{i} '/1'], [outs_edge{i} '/1']);
  end
end
add_mfun([s '/gap_selector'], [380, 620, 520, 660], strjoin({
  'function t_gap = gap_selector(gap_ev)'
  '% Time-gap selector: 1.0 -> 1.5 -> 1.8 -> 2.2 -> 1.0 s, default 1.8 s (ACC-F-011, -012, -032)'
  'persistent st'
  'if isempty(st), st = 0; end'
  '[t_gap, st] = acc2_gap_select(gap_ev, st);'
  }, newline));
link(s, 'rise_gap_btn/1', 'gap_selector/1');
link(s, 'gap_selector/1', 't_gap/1');
end

function build_sm01(mdl)
s = new_subsystem(mdl, 'SM01_InputPlausibility', [180, 470, 330, 620], ...
  {'v_ego', 'v_lead', 'distance', 'target_valid', 'meas_fresh', 'meas_new'}, {'inputs_ok', 'sm01_fault'});
add_mfun([s '/plausibility'], [180, 60, 340, 220], strjoin({
  'function [inputs_ok, fault] = plausibility(v_ego, v_lead, d, target_valid, fresh, new_meas)'
  '% SM-01: range, rate and freshness checks with debounce (acc2_sm01_plausibility.m);'
  '% target checks per new radar measurement, ego / freshness checks per step'
  'persistent st'
  'if isempty(st), st = zeros(9, 1); end'
  '[inputs_ok, fault, st] = acc2_sm01_plausibility(v_ego, v_lead, d, target_valid, fresh, new_meas, st);'
  }, newline));
for i = 1:6
  link(s, sprintf('%s/1', pick({'v_ego', 'v_lead', 'distance', 'target_valid', 'meas_fresh', 'meas_new'}, i)), ...
       sprintf('plausibility/%d', i));
end
link(s, 'plausibility/1', 'inputs_ok/1');
link(s, 'plausibility/2', 'sm01_fault/1');
end

function build_vlow(mdl, P)
s = new_subsystem(mdl, 'LSRA_VLow', [180, 660, 330, 720], {'v_ego'}, {'v_ok_low', 'below_vlow'});
add_block('simulink/Logic and Bit Operations/Compare To Constant', [s '/ge_vlow'], ...
          'relop', '>=', 'const', sprintf('%.6f', P.V_LOW), 'OutDataTypeStr', 'boolean', ...
          'Position', [150, 40, 220, 70]);
add_block('simulink/Logic and Bit Operations/Logical Operator', [s '/not'], ...
          'Operator', 'NOT', 'Position', [280, 90, 310, 120]);
link(s, 'v_ego/1', 'ge_vlow/1');
link(s, 'ge_vlow/1', 'v_ok_low/1');
link(s, 'ge_vlow/1', 'not/1');
link(s, 'not/1', 'below_vlow/1');
end

function build_core(mdl, P)
% v1 control law, unchanged gains (standard blocks) + target-range hysteresis.
s = new_subsystem(mdl, 'ControlLaw_Core', [700, 420, 880, 640], ...
  {'v_ego', 'v_lead', 'distance', 'v_set', 't_gap', 'target_valid'}, {'a_core', 'a_v', 'a_d', 'in_range'});
add_block('simulink/Math Operations/Product', [s '/tgap_x_v'], 'Position', [160, 300, 190, 330]);
add_block('simulink/Sources/Constant', [s '/d_min'], 'Value', num2str(P.D_MIN), 'Position', [160, 350, 190, 370]);
add_block('simulink/Math Operations/Sum', [s '/d_des'], 'Inputs', '++', 'IconShape', 'rectangular', 'Position', [240, 310, 270, 360]);
add_block('simulink/Math Operations/Sum', [s '/e_v'], 'Inputs', '+-', 'IconShape', 'rectangular', 'Position', [240, 30, 270, 70]);
add_block('simulink/Math Operations/Gain', [s '/Kv'], 'Gain', num2str(P.KV), 'Position', [320, 35, 360, 65]);
add_block('simulink/Math Operations/Sum', [s '/e_r'], 'Inputs', '+-', 'IconShape', 'rectangular', 'Position', [240, 120, 270, 160]);
add_block('simulink/Math Operations/Gain', [s '/Kr'], 'Gain', num2str(P.KR), 'Position', [320, 125, 360, 155]);
add_block('simulink/Math Operations/Sum', [s '/e_d'], 'Inputs', '+-', 'IconShape', 'rectangular', 'Position', [320, 210, 350, 250]);
add_block('simulink/Math Operations/Gain', [s '/Kd'], 'Gain', num2str(P.KD), 'Position', [390, 215, 430, 245]);
add_block('simulink/Math Operations/Sum', [s '/a_d_sum'], 'Inputs', '++', 'IconShape', 'rectangular', 'Position', [470, 130, 500, 240]);
add_block('simulink/Math Operations/MinMax', [s '/Min'], 'Function', 'min', 'Inputs', '2', 'Position', [560, 40, 600, 140]);
add_block('simulink/Signal Routing/Switch', [s '/Sel'], 'Criteria', 'u2 ~= 0', 'Position', [660, 40, 700, 140]);
% in_range = target_valid AND distance < 150 m (released above 160 m)
add_block('simulink/Math Operations/Gain', [s '/neg_d'], 'Gain', '-1', 'Position', [160, 420, 190, 450]);
add_block('simulink/Discontinuities/Relay', [s '/range_hyst'], ...
          'OnSwitchValue', num2str(-P.D_RANGE_ON), 'OffSwitchValue', num2str(-P.D_RANGE_OFF), ...
          'OnOutputValue', '1', 'OffOutputValue', '0', 'Position', [240, 420, 280, 450]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', [s '/tv_true'], ...
          'relop', '>', 'const', '0.5', 'OutDataTypeStr', 'boolean', 'Position', [240, 480, 290, 510]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', [s '/range_true'], ...
          'relop', '>', 'const', '0.5', 'OutDataTypeStr', 'boolean', 'Position', [320, 420, 370, 450]);
add_block('simulink/Logic and Bit Operations/Logical Operator', [s '/in_range_and'], ...
          'Operator', 'AND', 'Inputs', '2', 'Position', [420, 430, 450, 500]);

link(s, 't_gap/1', 'tgap_x_v/1');   link(s, 'v_ego/1', 'tgap_x_v/2');
link(s, 'tgap_x_v/1', 'd_des/1');   link(s, 'd_min/1', 'd_des/2');
link(s, 'v_set/1', 'e_v/1');        link(s, 'v_ego/1', 'e_v/2');
link(s, 'e_v/1', 'Kv/1');
link(s, 'v_lead/1', 'e_r/1');       link(s, 'v_ego/1', 'e_r/2');
link(s, 'e_r/1', 'Kr/1');
link(s, 'distance/1', 'e_d/1');     link(s, 'd_des/1', 'e_d/2');
link(s, 'e_d/1', 'Kd/1');
link(s, 'Kr/1', 'a_d_sum/1');       link(s, 'Kd/1', 'a_d_sum/2');
link(s, 'Kv/1', 'Min/1');           link(s, 'a_d_sum/1', 'Min/2');
link(s, 'Min/1', 'Sel/1');          link(s, 'in_range_and/1', 'Sel/2');   link(s, 'Kv/1', 'Sel/3');
link(s, 'distance/1', 'neg_d/1');   link(s, 'neg_d/1', 'range_hyst/1');
link(s, 'range_hyst/1', 'range_true/1');
link(s, 'target_valid/1', 'tv_true/1');
link(s, 'range_true/1', 'in_range_and/1');  link(s, 'tv_true/1', 'in_range_and/2');
link(s, 'Sel/1', 'a_core/1');
link(s, 'Kv/1', 'a_v/1');
link(s, 'a_d_sum/1', 'a_d/1');
link(s, 'in_range_and/1', 'in_range/1');
end

function build_hysteresis(mdl, P)
% SPEED / FOLLOWING label with hysteresis (fixes the v1 label chatter).
s = new_subsystem(mdl, 'Mode_Hysteresis', [960, 640, 1110, 720], {'a_v', 'a_d', 'in_range'}, {'follow_req'});
add_block('simulink/Math Operations/Sum', [s '/e'], 'Inputs', '+-', 'IconShape', 'rectangular', 'Position', [150, 40, 180, 80]);
add_block('simulink/Discontinuities/Relay', [s '/hyst'], ...
          'OnSwitchValue', num2str(P.HYST), 'OffSwitchValue', num2str(-P.HYST), ...
          'OnOutputValue', '1', 'OffOutputValue', '0', 'Position', [220, 45, 260, 75]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', [s '/is_on'], ...
          'relop', '>', 'const', '0.5', 'OutDataTypeStr', 'boolean', 'Position', [300, 45, 350, 75]);
add_block('simulink/Logic and Bit Operations/Logical Operator', [s '/and'], ...
          'Operator', 'AND', 'Inputs', '2', 'Position', [400, 50, 430, 110]);
link(s, 'a_v/1', 'e/1');  link(s, 'a_d/1', 'e/2');
link(s, 'e/1', 'hyst/1'); link(s, 'hyst/1', 'is_on/1');
link(s, 'is_on/1', 'and/1'); link(s, 'in_range/1', 'and/2');
link(s, 'and/1', 'follow_req/1');
end

function build_overrides(mdl)
% LSRA: no acceleration below v_low (ACC-F-005); accelerator pedal: no ACC braking (ACC-F-031).
s = new_subsystem(mdl, 'Driver_Overrides', [960, 420, 1110, 520], {'a_core', 'accel', 'below_vlow'}, {'a_ovr'});
add_block('simulink/Sources/Constant', [s '/zero'], 'Value', '0', 'Position', [120, 150, 150, 170]);
add_block('simulink/Math Operations/MinMax', [s '/no_accel'], 'Function', 'min', 'Inputs', '2', 'Position', [200, 100, 240, 160]);
add_block('simulink/Signal Routing/Switch', [s '/vlow_sw'], 'Criteria', 'u2 ~= 0', 'Position', [300, 40, 340, 160]);
add_block('simulink/Math Operations/MinMax', [s '/no_brake'], 'Function', 'max', 'Inputs', '2', 'Position', [400, 160, 440, 220]);
add_block('simulink/Signal Routing/Switch', [s '/accel_sw'], 'Criteria', 'u2 ~= 0', 'Position', [500, 60, 540, 220]);
link(s, 'a_core/1', 'no_accel/1');  link(s, 'zero/1', 'no_accel/2');
link(s, 'no_accel/1', 'vlow_sw/1'); link(s, 'below_vlow/1', 'vlow_sw/2'); link(s, 'a_core/1', 'vlow_sw/3');
link(s, 'vlow_sw/1', 'no_brake/1'); link(s, 'zero/1', 'no_brake/2');
link(s, 'no_brake/1', 'accel_sw/1'); link(s, 'accel/1', 'accel_sw/2'); link(s, 'vlow_sw/1', 'accel_sw/3');
link(s, 'accel_sw/1', 'a_ovr/1');
end

function build_iso_limits(mdl, P)
% ISO 15622 limits in the control path: dynamic saturation, then jerk limiter.
% Bumpless transfer: the jerk limiter starts from the previous ACC output a_out_prev
% when ACC was not ACTIVE in the previous step (state held at the ACC output, 0 when
% idle), and from its own previous value while ACTIVE. Same order (clamp, then rate)
% as SM-02, so SM-02 never has to intervene in nominal operation.
s = new_subsystem(mdl, 'ISO_Limits', [1180, 420, 1330, 560], ...
                  {'a', 'v_ego', 'active', 'a_out_prev'}, {'a_lim'});
bp = sprintf('[%g %g]', P.V_LIM_LO, P.V_LIM_HI);
add_block('simulink/Lookup Tables/1-D Lookup Table', [s '/a_min_of_v'], ...
          'BreakpointsForDimension1', bp, 'Table', sprintf('[%g %g]', -P.DEC_LO, -P.DEC_HI), ...
          'ExtrapMethod', 'Clip', 'Position', [150, 150, 210, 190]);
add_block('simulink/Lookup Tables/1-D Lookup Table', [s '/jerk_of_v'], ...
          'BreakpointsForDimension1', bp, 'Table', sprintf('[%g %g]', P.JERK_LO, P.JERK_HI), ...
          'ExtrapMethod', 'Clip', 'Position', [150, 230, 210, 270]);
add_block('simulink/Sources/Constant', [s '/a_max'], 'Value', num2str(P.ACC_MAX), 'Position', [150, 30, 190, 50]);
add_block('simulink/Discontinuities/Saturation Dynamic', [s '/sat'], 'Position', [280, 30, 330, 120]);
% jerk step per sample
add_block('simulink/Math Operations/Gain', [s '/step'], 'Gain', num2str(P.DT), 'Position', [260, 230, 300, 270]);
add_block('simulink/Math Operations/Gain', [s '/neg_step'], 'Gain', '-1', 'Position', [340, 290, 370, 320]);
% previous value: own state while ACTIVE, ACC output otherwise (bumpless transfer)
add_block('simulink/Discrete/Unit Delay', [s '/active_prev'], 'InitialCondition', '0', ...
          'SampleTime', num2str(P.DT), 'Position', [150, 330, 180, 360]);
add_block('simulink/Discrete/Unit Delay', [s '/y_prev'], 'InitialCondition', '0', ...
          'SampleTime', num2str(P.DT), 'Position', [620, 200, 650, 230], 'Orientation', 'left');
add_block('simulink/Signal Routing/Switch', [s '/prev_sel'], 'Criteria', 'u2 ~= 0', ...
          'Position', [280, 370, 320, 450]);
add_block('simulink/Math Operations/Sum', [s '/delta'], 'Inputs', '+-', 'IconShape', 'rectangular', ...
          'Position', [400, 60, 430, 110]);
add_block('simulink/Discontinuities/Saturation Dynamic', [s '/rate_clamp'], 'Position', [470, 50, 520, 140]);
add_block('simulink/Math Operations/Sum', [s '/y'], 'Inputs', '++', 'IconShape', 'rectangular', ...
          'Position', [570, 70, 600, 130]);
link(s, 'a_max/1', 'sat/1');  link(s, 'a/1', 'sat/2');  link(s, 'a_min_of_v/1', 'sat/3');
link(s, 'v_ego/1', 'a_min_of_v/1');  link(s, 'v_ego/1', 'jerk_of_v/1');
link(s, 'jerk_of_v/1', 'step/1');    link(s, 'step/1', 'neg_step/1');
link(s, 'active/1', 'active_prev/1');
link(s, 'y_prev/1', 'prev_sel/1');   link(s, 'active_prev/1', 'prev_sel/2');  link(s, 'a_out_prev/1', 'prev_sel/3');
link(s, 'sat/1', 'delta/1');         link(s, 'prev_sel/1', 'delta/2');
link(s, 'step/1', 'rate_clamp/1');   link(s, 'delta/1', 'rate_clamp/2');      link(s, 'neg_step/1', 'rate_clamp/3');
link(s, 'prev_sel/1', 'y/1');        link(s, 'rate_clamp/1', 'y/2');
link(s, 'y/1', 'y_prev/1');
link(s, 'y/1', 'a_lim/1');
end

function build_takeover(mdl)
s = new_subsystem(mdl, 'Takeover_Request', [1180, 640, 1330, 760], ...
  {'active', 'in_range', 'v_ego', 'v_lead', 'distance', 'below_vlow'}, {'tor', 'a_need'});
add_mfun([s '/takeover'], [180, 50, 340, 230], strjoin({
  'function [tor, a_need] = takeover(active, in_range, v_ego, v_lead, d, below_vlow)'
  '% Takeover request (ACC-F-023, ACC-F-005), see acc2_takeover.m'
  'persistent st'
  'if isempty(st), st = zeros(4, 1); end'
  '[tor, a_need, st] = acc2_takeover(active, in_range, v_ego, v_lead, d, below_vlow, st);'
  }, newline));
names = {'active', 'in_range', 'v_ego', 'v_lead', 'distance', 'below_vlow'};
for i = 1:numel(names)
  link(s, [names{i} '/1'], sprintf('takeover/%d', i));
end
link(s, 'takeover/1', 'tor/1');
link(s, 'takeover/2', 'a_need/1');
end

function build_sm03(mdl)
s = new_subsystem(mdl, 'SM03_Degradation', [1400, 420, 1550, 540], ...
  {'a', 'active', 'fault', 'v_ego'}, {'a_deg', 'tor_fault'});
add_mfun([s '/degradation'], [180, 50, 340, 190], strjoin({
  'function [a_out, tor_fault] = degradation(a_in, active, fault, v_ego)'
  '% SM-03: remove positive request at once, ramp negative request to 0, TOR on fault'
  'persistent st'
  'if isempty(st), st = zeros(2, 1); end'
  '[a_out, tor_fault, st] = acc2_sm03_degradation(a_in, active, fault, v_ego, st);'
  }, newline));
names = {'a', 'active', 'fault', 'v_ego'};
for i = 1:numel(names)
  link(s, [names{i} '/1'], sprintf('degradation/%d', i));
end
link(s, 'degradation/1', 'a_deg/1');
link(s, 'degradation/2', 'tor_fault/1');
end

function build_sm02(mdl)
s = new_subsystem(mdl, 'SM02_OutputLimiter', [1620, 420, 1770, 520], {'a', 'v_ego'}, {'a_req', 'limited'});
add_mfun([s '/limiter'], [180, 50, 340, 150], strjoin({
  'function [a_out, limited] = limiter(a_in, v_ego)'
  '% SM-02: independent output limiter (acc2_sm02_limiter.m)'
  'persistent a_prev'
  'if isempty(a_prev), a_prev = 0; end'
  '[a_out, limited] = acc2_sm02_limiter(a_in, a_prev, v_ego);'
  'a_prev = a_out;'
  }, newline));
link(s, 'a/1', 'limiter/1');  link(s, 'v_ego/1', 'limiter/2');
link(s, 'limiter/1', 'a_req/1'); link(s, 'limiter/2', 'limited/1');
end

function build_sm04(mdl)
s = new_subsystem(mdl, 'SM04_StateMonitor', [1620, 800, 1770, 880], {'state', 'a_req'}, {'sm04_fault'});
add_mfun([s '/monitor'], [180, 40, 340, 120], strjoin({
  'function fault = monitor(state, a_req)'
  '% SM-04: illegal transitions and positive request when not ACTIVE (acc2_sm04_monitor.m)'
  'persistent st'
  'if isempty(st), st = zeros(2, 1); end'
  '[fault, st] = acc2_sm04_monitor(state, a_req, st);'
  }, newline));
link(s, 'state/1', 'monitor/1'); link(s, 'a_req/1', 'monitor/2');
link(s, 'monitor/1', 'sm04_fault/1');
end

function build_hmi_outputs(mdl)
% Driver display and brake lights (ACC-F-025, -033, SG-04); booleans -> double.
s = new_subsystem(mdl, 'HMI_Outputs', [1620, 560, 1770, 760], ...
  {'active', 'in_range', 'a_req', 'tor_function', 'tor_fault', 'fault', 'sm02_limited'}, ...
  {'target_disp', 'takeover_req', 'brake_light', 'fault_out', 'sm02_limited_out'});
add_block('simulink/Logic and Bit Operations/Logical Operator', [s '/target_and'], ...
          'Operator', 'AND', 'Inputs', '2', 'Position', [200, 40, 230, 90]);
add_block('simulink/Logic and Bit Operations/Logical Operator', [s '/tor_or'], ...
          'Operator', 'OR', 'Inputs', '2', 'Position', [200, 130, 230, 180]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', [s '/braking'], ...
          'relop', '<', 'const', '0', 'OutDataTypeStr', 'boolean', 'Position', [200, 220, 250, 250]);
link(s, 'active/1', 'target_and/1');  link(s, 'in_range/1', 'target_and/2');
link(s, 'tor_function/1', 'tor_or/1'); link(s, 'tor_fault/1', 'tor_or/2');
link(s, 'a_req/1', 'braking/1');
srcs = {'target_and/1', 'tor_or/1', 'braking/1', 'fault/1', 'sm02_limited/1'};
outs = {'target_disp', 'takeover_req', 'brake_light', 'fault_out', 'sm02_limited_out'};
for i = 1:numel(srcs)
  c = [s '/dbl_' outs{i}];
  add_block('simulink/Signal Attributes/Data Type Conversion', c, 'OutDataTypeStr', 'double', ...
            'Position', [320, 40 + 60 * (i - 1), 360, 70 + 60 * (i - 1)]);
  link(s, srcs{i}, ['dbl_' outs{i} '/1']);
  link(s, ['dbl_' outs{i} '/1'], [outs{i} '/1']);
end
end

% -------------------------------------------------------------------------
function build_chart(mdl)
% Stateflow state machine OFF / STANDBY / ACTIVE{SPEED, FOLLOWING} (ACC-F-001).
blk = [mdl '/ACC_StateMachine'];
add_block('sflib/Chart', blk, 'Position', [700, 30, 900, 330]);
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', blk);
ch.ActionLanguage = 'MATLAB';
ch.UserSpecifiedStateTransitionExecutionOrder = true;

ins = {'main_on', 'boolean'; 'set_ev', 'boolean'; 'resume_ev', 'boolean'; 'cancel_ev', 'boolean';
       'up_ev', 'boolean'; 'dn_ev', 'boolean'; 'brake', 'boolean'; 'v_ok_low', 'boolean';
       'inputs_ok', 'boolean'; 'fault', 'boolean'; 'follow_req', 'boolean'; 'v_ego', 'double'};
for i = 1:size(ins, 1)
  d = Stateflow.Data(ch);
  d.Name = ins{i, 1};  d.Scope = 'Input';  d.DataType = ins{i, 2};  d.Port = i;
end
outs = {'state_code', 'double'; 'active', 'boolean'; 'v_set', 'double'; 'trans_id', 'double'};
for i = 1:size(outs, 1)
  d = Stateflow.Data(ch);
  d.Name = outs{i, 1};  d.Scope = 'Output';  d.DataType = outs{i, 2};  d.Port = i;
  d.Props.InitialValue = '0';
end
d = Stateflow.Data(ch);
d.Name = 'v_set_mem';  d.Scope = 'Local';  d.DataType = 'double';  d.Props.InitialValue = '0';

sOff = Stateflow.State(ch);
sOff.LabelString = sprintf('OFF\nentry:\nstate_code = 0;\nactive = false;');
sOff.Position = [30 60 190 100];
sStb = Stateflow.State(ch);
sStb.LabelString = sprintf('STANDBY\nentry:\nstate_code = 1;\nactive = false;');
sStb.Position = [30 360 190 100];
sAct = Stateflow.State(ch);
sAct.LabelString = sprintf(['ACTIVE\nentry:\nactive = true;\nduring:\n' ...
  'if up_ev\n  v_set = acc2_vset_step(v_set, 1);\nelseif dn_ev\n  v_set = acc2_vset_step(v_set, -1);\nend\n' ...
  'v_set_mem = v_set;']);
sAct.Position = [520 30 560 470];
sSpd = Stateflow.State(sAct);
sSpd.LabelString = sprintf('SPEED\nentry:\nstate_code = 2;');
sSpd.Position = [560 330 170 110];
sFol = Stateflow.State(sAct);
sFol.LabelString = sprintf('FOLLOWING\nentry:\nstate_code = 3;');
sFol.Position = [870 330 170 110];

% Default transitions
add_default(ch, sOff);
add_default(sAct, sSpd);

% Transitions T01..T10 (execution order = priority among transitions leaving the same state).
% Attachment points (o'clock) keep the ACTIVE->OFF arcs on the upper left edge of ACTIVE
% and the ACTIVE->STANDBY arcs on the lower left edge, away from the state text.
add_tr(ch, sOff, sStb, '[main_on && ~fault]{trans_id = 1;}', 1, 7, 11);
add_tr(ch, sStb, sOff, '[~main_on || fault]{trans_id = 2;}', 1, 1, 5);
add_tr(ch, sStb, sAct, ['[set_ev && v_ok_low && inputs_ok && ~fault && ~brake]' ...
       '{trans_id = 3; v_set = acc2_vset_from_speed(v_ego); v_set_mem = v_set;}'], 2, 3.6, 8.4);
add_tr(ch, sStb, sAct, ['[resume_ev && v_set_mem > 0 && v_ok_low && inputs_ok && ~fault && ~brake]' ...
       '{trans_id = 4; v_set = v_set_mem;}'], 3, 5, 7);
t8 = add_tr(ch, sAct, sOff, '[fault]{trans_id = 8;}', 1, 10.6, 2.2);
t7 = add_tr(ch, sAct, sOff, '[~main_on]{trans_id = 7;}', 2, 10.0, 3.4);
% the two ACTIVE -> OFF arcs run close together: label one above, one below
set_label(t8, [300 52]);
set_label(t7, [300 128]);
add_tr(ch, sAct, sStb, '[brake]{trans_id = 5;}', 3, 9.0, 2.2);
add_tr(ch, sAct, sStb, '[cancel_ev]{trans_id = 6;}', 4, 8.7, 3.0);
t9  = add_tr(sAct, sSpd, sFol, '[follow_req]{trans_id = 9;}', 1, 2, 10);
t10 = add_tr(sAct, sFol, sSpd, '[~follow_req]{trans_id = 10;}', 1, 8, 4);
set_label(t9,  [736 322]);     % between SPEED and FOLLOWING, above the arc
set_label(t10, [736 428]);     % below the return arc
end

function add_default(parent, dst)
t = Stateflow.Transition(parent);
t.Destination = dst;
t.DestinationOClock = 0;
t.SourceEndpoint = t.DestinationEndpoint - [0 30];
try
  t.MidPoint = t.DestinationEndpoint - [0 15];   % straight arrow (property name differs between releases)
catch
end
end

function t = add_tr(parent, src, dst, label, order, src_clock, dst_clock)
t = Stateflow.Transition(parent);
t.Source = src;  t.Destination = dst;
t.SourceOClock = src_clock;  t.DestinationOClock = dst_clock;
t.LabelString = label;
t.ExecutionOrder = order;
end

function set_label(t, xy)
% Move a transition label (top-left corner at xy, size kept).
p = t.LabelPosition;
t.LabelPosition = [xy, p(3), p(4)];
end

% =========================================================================
function build_harness(folder)
mdl = 'acc_v2_harness';
P = acc2_params();
new_model(mdl, folder);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
          'FixedStep', num2str(P.DT), 'StopTime', '60');
set_param(mdl, 'InitFcn', sprintf([ ...
  '%% Defaults, only if not set in the base workspace\n' ...
  'if ~exist(''drv'', ''var''), drv = [0 1 0 0 0 0 0 0 0 0 0; 1 1 0 0 0 0 0 0 0 0 0]; end\n' ...
  'if ~exist(''lead_profile'', ''var''), lead_profile = [0 20; 1 20]; end\n' ...
  'if ~exist(''v_ego0'', ''var''), v_ego0 = 25; end\n' ...
  'if ~exist(''d0'', ''var''), d0 = 60; end\n' ...
  'if ~exist(''drv_react'', ''var''), drv_react = 0; end\n' ...
  'if ~exist(''brake_decel'', ''var''), brake_decel = -3; end\n' ...
  'if ~exist(''accel_drv'', ''var''), accel_drv = 1.5; end\n' ...
  'if ~exist(''slope_profile'', ''var''), slope_profile = [0 0; 1 0]; end\n' ...
  'if ~exist(''radar_blank_profile'', ''var''), radar_blank_profile = [0 0; 1 0]; end\n' ...
  'if ~exist(''radar_seed'', ''var''), radar_seed = 1; end\n' ...
  'if ~exist(''radar_az_scale'', ''var''), radar_az_scale = 1; end\n']));
% PLANT_MODEL / SENSOR_MODEL select the variants; defined on load so they are resolvable
set_param(mdl, 'PreLoadFcn', ['if ~exist(''PLANT_MODEL'', ''var''), PLANT_MODEL = 2; end; ' ...
                              'if ~exist(''SENSOR_MODEL'', ''var''), SENSOR_MODEL = 1; end']);

% --- Scenario inputs ----------------------------------------------------------
add_block('simulink/Sources/From Workspace', [mdl '/driver_inputs'], 'VariableName', 'drv', ...
          'SampleTime', num2str(P.DT), 'Interpolate', 'off', ...
          'OutputAfterFinalValue', 'Holding final value', 'Position', [20, 300, 110, 330]);
add_block('simulink/Signal Routing/Demux', [mdl '/drv_demux'], 'Outputs', '10', 'Position', [150, 200, 155, 560]);
add_block('simulink/Sources/From Workspace', [mdl '/lead_speed'], 'VariableName', 'lead_profile', ...
          'SampleTime', num2str(P.DT), 'Interpolate', 'on', ...
          'OutputAfterFinalValue', 'Holding final value', 'Position', [20, 640, 110, 670]);

% --- Plant (same structure as v1: lag 0.5 s), driver model, sensor ----------
add_mfun([mdl '/sensor_and_faults'], [300, 600, 460, 720], strjoin({
  'function [v_ego_m, v_lead_m, d_m, target_valid, fresh] = sensor_and_faults(v_ego_s, d_s, v_s, valid_s, fresh_s, fault_mode)'
  '% Forward sensor output (Sensor variant: IDEAL = Stage 9 behaviour, or RADAR, Stage 11b)'
  '% + fault injection for SM-01 tests.'
  '% fault_mode 1: ego speed out of range (99 m/s); 2: stale measurements.'
  'v_ego_m = v_ego_s; v_lead_m = v_s; d_m = d_s;'
  'target_valid = valid_s;'
  'fresh = fresh_s;'
  'if fault_mode == 1'
  '  v_ego_m = 99;'
  'elseif fault_mode == 2'
  '  fresh = 0;'
  'end'
  }, newline));

% --- Forward sensor (Stage 11b): IDEAL / RADAR variant; one lead in the ego lane -------
slb_add_sensor_variant(mdl, 'Sensor', [200, 780, 260, 1080]);
add_block('simulink/Sources/Constant', [mdl '/lead_y'], 'Value', '0', 'SampleTime', num2str(P.DT), ...
          'Position', [20, 760, 50, 780]);
add_block('simulink/Sources/Constant', [mdl '/lead_present'], 'Value', '1', 'SampleTime', num2str(P.DT), ...
          'Position', [20, 800, 50, 820]);
add_block('simulink/Sources/Constant', [mdl '/no_obj2'], 'Value', '0', 'SampleTime', num2str(P.DT), ...
          'Position', [20, 840, 50, 860]);
add_block('simulink/Sources/Constant', [mdl '/obj2_far'], 'Value', '1000', 'SampleTime', num2str(P.DT), ...
          'Position', [20, 880, 50, 900]);
add_block('simulink/Sources/From Workspace', [mdl '/radar_blank'], 'VariableName', 'radar_blank_profile', ...
          'SampleTime', num2str(P.DT), 'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', ...
          'Position', [20, 920, 110, 950]);
add_mfun([mdl '/driver_model'], [300, 420, 460, 560], strjoin({
  'function [brake_pedal, accel_pedal, a_brake, a_accel] = driver_model(tor, brake_cmd, accel_cmd, drv_react, brake_decel, accel_drv)'
  '% Scenario pedals + optional reaction to the takeover request:'
  '% 1.0 s after the TOR starts, the driver brakes at -8 m/s^2 until the end.'
  'persistent t_tor braking'
  'if isempty(t_tor), t_tor = 0; braking = false; end'
  'if tor > 0.5'
  '  t_tor = t_tor + 0.02;'
  'elseif ~braking'
  '  t_tor = 0;'
  'end'
  'if drv_react > 0.5 && t_tor >= 1.0'
  '  braking = true;'
  'end'
  'brake_pedal = double(brake_cmd > 0.5 || braking);'
  'accel_pedal = double(accel_cmd > 0.5);'
  'if braking'
  '  a_brake = -8;'
  'else'
  '  a_brake = brake_decel;'
  'end'
  'a_accel = accel_drv;'
  }, newline));
set_param_scope([mdl '/driver_model'], {'drv_react', 'brake_decel', 'accel_drv'});
add_block('simulink/Discrete/Unit Delay', [mdl '/pedal_delay_b'], 'InitialCondition', '0', ...
          'SampleTime', num2str(P.DT), 'Position', [520, 430, 550, 460]);
add_block('simulink/Discrete/Unit Delay', [mdl '/pedal_delay_a'], 'InitialCondition', '0', ...
          'SampleTime', num2str(P.DT), 'Position', [520, 480, 550, 510]);
add_block('simulink/Discrete/Unit Delay', [mdl '/tor_delay'], 'InitialCondition', '0', ...
          'SampleTime', num2str(P.DT), 'Position', [1100, 760, 1130, 790]);

% Plant: KINEMATIC / DYNAMIC variant (ESC arbitration inside; no AEB in this harness)
slb_add_plant_variant(mdl, 'Plant', [1300, 400, 1480, 640]);
add_block('simulink/Sources/Constant', [mdl '/no_aeb'], 'Value', '0', 'SampleTime', num2str(P.DT), ...
          'Position', [1200, 450, 1230, 470]);
add_block('simulink/Sources/Constant', [mdl '/no_acc_force'], 'Value', '0', 'SampleTime', num2str(P.DT), ...
          'Position', [1200, 560, 1230, 580]);
add_block('simulink/Sources/From Workspace', [mdl '/slope'], 'VariableName', 'slope_profile', ...
          'SampleTime', num2str(P.DT), 'Interpolate', 'on', ...
          'OutputAfterFinalValue', 'Holding final value', 'Position', [1150, 600, 1230, 630]);
add_dti(mdl, 'Int_xl', [160, 700, 200, 740], 'd0', '', '');
add_block('simulink/Math Operations/Sum', [mdl '/dist'], 'Inputs', '+-', 'IconShape', 'rectangular', ...
          'Position', [240, 690, 270, 750]);

% --- Controller -------------------------------------------------------------
add_block('simulink/Ports & Subsystems/Model', [mdl '/ACC_ECU_v2'], ...
          'ModelName', 'acc_controller_v2', 'SimulationMode', 'Normal', 'Position', [700, 150, 900, 850]);

% --- Logging ------------------------------------------------------------------
add_block('simulink/Signal Routing/Mux', [mdl '/log_mux'], 'Inputs', '21', 'Position', [1850, 100, 1855, 900]);
add_block('simulink/Sinks/To Workspace', [mdl '/v2log'], 'VariableName', 'v2log', ...
          'SaveFormat', 'Structure With Time', 'SampleTime', num2str(P.DT), 'MaxDataPoints', 'inf', ...
          'Position', [1900, 485, 1970, 515]);

% --- Wiring ---------------------------------------------------------------------
L = @(a, b) link(mdl, a, b);
L('driver_inputs/1', 'drv_demux/1');
L('lead_speed/1', 'Int_xl/1');
L('Int_xl/1', 'dist/1');   L('Plant/2', 'dist/2');
% truth -> Sensor: v_ego d1 v1 y1 p1 d2 v2 y2 p2 blank
sens_in = {'Plant/1', 'dist/1', 'lead_speed/1', 'lead_y/1', 'lead_present/1', 'obj2_far/1', ...
           'no_obj2/1', 'no_obj2/1', 'no_obj2/1', 'radar_blank/1'};
for i = 1:numel(sens_in)
  L(sens_in{i}, sprintf('Sensor/%d', i));
end
saf_in = {'Sensor/1', 'Sensor/2', 'Sensor/3', 'Sensor/5', 'Sensor/6', 'drv_demux/10'};
for i = 1:numel(saf_in)
  L(saf_in{i}, sprintf('sensor_and_faults/%d', i));
end
L('Sensor/13', 'ACC_ECU_v2/15');
for i = [4, 7:12]
  add_block('simulink/Sinks/Terminator', sprintf('%s/sensor_unused_%d', mdl, i), ...
            'Position', [300, 760 + 25 * i, 320, 775 + 25 * i]);
  L(sprintf('Sensor/%d', i), sprintf('sensor_unused_%d/1', i));
end
for i = 1:5
  L(sprintf('sensor_and_faults/%d', i), sprintf('ACC_ECU_v2/%d', i));
end
for i = 1:7                                   % main set resume cancel up down gap
  L(sprintf('drv_demux/%d', i), sprintf('ACC_ECU_v2/%d', i + 5));
end
L('tor_delay/1', 'driver_model/1');
L('drv_demux/8', 'driver_model/2');
L('drv_demux/9', 'driver_model/3');
L('ACC_ECU_v2/6', 'tor_delay/1');
L('driver_model/1', 'pedal_delay_b/1');  L('pedal_delay_b/1', 'ACC_ECU_v2/13');
L('driver_model/2', 'pedal_delay_a/1');  L('pedal_delay_a/1', 'ACC_ECU_v2/14');
% Plant: a_acc a_aeb brake_pedal accel_pedal a_brake a_accel acc_force slope
L('ACC_ECU_v2/1', 'Plant/1');
L('no_aeb/1', 'Plant/2');
for i = 1:4
  L(sprintf('driver_model/%d', i), sprintf('Plant/%d', i + 2));
end
L('no_acc_force/1', 'Plant/7');
L('slope/1', 'Plant/8');
add_block('simulink/Sinks/Terminator', [mdl '/acc_used_unused'], 'Position', [1550, 620, 1570, 640]);
L('Plant/5', 'acc_used_unused/1');

% log: 1 v_ego 2 v_lead 3 distance 4 a_ego 5 a_req 6 acc_state 7 v_set 8 t_gap
%      9 target_disp 10 tor 11 brake_light 12 fault 13 trans_id 14 sm02_limited
%      15 brake_pedal 16 accel_pedal 17 a_plant_cmd 18 target_valid
%      19 v_ego_meas 20 v_lead_meas 21 d_meas (values seen by ACC, Stage 11b)
srcs = {'Plant/1', 'lead_speed/1', 'dist/1', 'Plant/3', 'ACC_ECU_v2/1', 'ACC_ECU_v2/2', ...
        'ACC_ECU_v2/3', 'ACC_ECU_v2/4', 'ACC_ECU_v2/5', 'ACC_ECU_v2/6', 'ACC_ECU_v2/7', ...
        'ACC_ECU_v2/8', 'ACC_ECU_v2/9', 'ACC_ECU_v2/10', 'driver_model/1', 'driver_model/2', ...
        'Plant/4', 'sensor_and_faults/4', 'sensor_and_faults/1', 'sensor_and_faults/2', 'sensor_and_faults/3'};
for i = 1:numel(srcs)
  L(srcs{i}, sprintf('log_mux/%d', i));
end
L('log_mux/1', 'v2log/1');

save_system(mdl, fullfile(folder, [mdl '.slx']));
close_system(mdl);
fprintf('build_acc_v2: saved %s.slx\n', mdl);
end

% =========================================================================
function link_requirements(folder)
% Link blocks, states and transitions of acc_controller_v2 to acc_requirements.slreqx.
% The expected links are defined once in acc2_trace_map.m (also used by
% tests/check_traceability.m).
M = acc2_trace_map();
mdl = M.model;
rs_file = fullfile(folder, 'acc_requirements.slreqx');
rs = slreq.load(rs_file);
if ~bdIsLoaded(mdl)
  load_system(fullfile(folder, [mdl '.slx']));
end

n = 0;
for i = 1:size(M.blocks, 1)
  h = get_param([mdl '/' M.blocks{i, 1}], 'Handle');
  n = n + make_links(rs, h, M.blocks{i, 2});
end
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', [mdl '/' M.chart]);
for i = 1:size(M.states, 1)
  s = find(ch, '-isa', 'Stateflow.State', 'Name', M.states{i, 1});
  n = n + make_links(rs, s, M.states{i, 2});
end
all_t = find(ch, '-isa', 'Stateflow.Transition');
for i = 1:size(M.trans, 1)
  t = all_t(contains({all_t.LabelString}, M.trans{i, 1}));
  n = n + make_links(rs, t(1), M.trans{i, 2});
end

save_system(mdl);
ls = slreq.find('Type', 'LinkSet');
for i = 1:numel(ls)
  save(ls(i));
end
close_system(mdl);
fprintf('build_acc_v2: %d requirement links created\n', n);
end

function n = make_links(rs, src, ids)
n = 0;
for k = 1:numel(ids)
  r = find(rs, 'Type', 'Requirement', 'Id', ids{k});
  if isempty(r)
    error('build_acc_v2: requirement %s not found in the requirement set', ids{k});
  end
  slreq.createLink(src, r);
  n = n + 1;
end
end

function export_chart_image(folder)
% State machine picture for the report: results/figures/stage9_state_machine.png
mdl = 'acc_controller_v2';
fig_dir = fullfile(folder, '..', 'results', 'figures');
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end
out = fullfile(fig_dir, 'stage9_state_machine.png');
load_system(fullfile(folder, [mdl '.slx']));
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', [mdl '/ACC_StateMachine']);
try
  % sfprint prints the chart contents (print -s would only give the block icon)
  sfprint(ch, 'png', out, 1);
  fprintf('build_acc_v2: state machine image -> %s\n', out);
catch err
  fprintf('build_acc_v2: could not export the state machine image (%s)\n', err.message);
end
close_system(mdl, 0);
end

% =========================================================================
function new_model(mdl, folder)
if bdIsLoaded(mdl)
  close_system(mdl, 0);
end
f = fullfile(folder, [mdl '.slx']);
if exist(f, 'file')
  delete(f);
end
new_system(mdl);
load_system(mdl);
end

function s = new_subsystem(mdl, name, pos, in_names, out_names)
% Empty subsystem with named ports (inports left, outports right).
s = [mdl '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', s, 'Position', pos);
delete_line(s, 'In1/1', 'Out1/1');
delete_block([s '/In1']);
delete_block([s '/Out1']);
for i = 1:numel(in_names)
  y = 40 + 60 * (i - 1);
  add_block('simulink/Sources/In1', [s '/' in_names{i}], 'Position', [20, y, 50, y + 14]);
end
for i = 1:numel(out_names)
  y = 40 + 60 * (i - 1);
  add_block('simulink/Sinks/Out1', [s '/' out_names{i}], 'Position', [700, y, 730, y + 14]);
end
end

function add_mfun(path, pos, code)
add_block('simulink/User-Defined Functions/MATLAB Function', path, 'Position', pos);
chart = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', path);
chart.Script = code;
end

function set_param_scope(path, names)
% Turn the named inputs of a MATLAB Function block into workspace parameters.
chart = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', path);
for i = 1:numel(names)
  d = find(chart, '-isa', 'Stateflow.Data', 'Name', names{i});
  d.Scope = 'Parameter';
end
end

function add_dti(mdl, name, pos, ic, upper, lower)
p = {'IntegratorMethod', 'Integration: Forward Euler', 'gainval', '1.0', ...
     'InitialCondition', ic, 'SampleTime', '0.02', 'Position', pos};
if ~isempty(upper)
  p = [p, {'LimitOutput', 'on', 'UpperSaturationLimit', upper, 'LowerSaturationLimit', lower}];
end
add_block('simulink/Discrete/Discrete-Time Integrator', [mdl '/' name], p{:});
end

function link(sys, src, dst)
add_line(sys, src, dst, 'autorouting', 'smart');
end

function v = pick(c, i)
v = c{i};
end
