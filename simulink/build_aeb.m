function build_aeb(part)
% BUILD_AEB  Build the Stage 10 models by script (acc_controller_v2 is not touched).
%
%   simulink/aeb_controller.slx  FCW + AEB, separate function (AEB-001..AEB-011, UN R152)
%     In : 1 v_ego  2 v_target  3 distance  4 target_valid  5 target_in_path
%          6 meas_fresh  7 accel_pos  8 indicator  9 aeb_off_btn  10 sensor_fault
%          11 meas_new (1 = new radar measurement this step, Stage 11b)
%     Out: 1 aeb_a_req (0 / -5 / -9 m/s^2)  2 aeb_state (0 ARMED, 1 FCW, 2 PARTIAL,
%          3 FULL, 4 INTERRUPTED, 5 FAULT, 6 DEACTIVATED)  3 fcw_acoustic  4 fcw_optical
%          5 failure_warning  6 deact_warning  7 trans_id (A01..A13)  8 ttc  9 a_need
%     Logic: aeb_threat.m, aeb_input_check.m, aeb_deactivation.m (pure functions,
%     unit-tested by tests/stage10_run.m); parameters aeb_params.m.
%
%   simulink/acc_aeb_harness.slx  MIL harness: acc_controller_v2 + aeb_controller +
%     plant variant (slb_add_plant_variant: KINEMATIC = v1 lag 0.5 s, DYNAMIC =
%     vehicle_model.slx; both contain the ESC arbitration of esc_arbitration.m:
%     ACC >= -5 m/s^2, AEB unlimited, driver brake, ACC-V-004 / AEB-008) + lateral
%     target position (in-path flag) + driver model.
%     Workspace: drv (N x 16, see tests/drv_inputs.m), lead_profile [t v], lead_lat
%     [t y] (lateral offset of the target from the ego lane centre, m), v_ego0, d0,
%     drv_react, brake_decel, accel_drv, drv_mode (0 none, 1 kick-down + lane change
%     after FCW, 2 indicator + lane change after AEB braking starts, 3 driver brakes
%     when AEB brakes), drv_brake_on_aeb (m/s^2), slope_profile [t rad], PLANT_MODEL.
%     Logs aeblog (30 signals).
%     Stage 11b: forward sensor variant (SENSOR_MODEL 1 IDEAL, 2 RADAR, slb_add_sensor_variant),
%     second object obj2_profile [t v], obj2_lat [t y], obj2_d0, obj2_on, radar test input
%     radar_blank_profile [t 0/1], radar_seed, radar_az_scale; logs radarlog (16 signals).
%     Stage 11c: harness-level fault injection hf_profile [t a_mode a_val tor_block pedal_block
%     aeb_block] (block harness_faults, between the ECUs and the plant / driver; controllers
%     untouched): a_mode 0 pass, 1 ACC request replaced by a_val, 2 ACC request frozen at its
%     value at the fault onset, 3 ACC request scaled by a_val; tor_block 1 = takeover request
%     not delivered to the driver (HMI fault); pedal_block 1 = brake-pedal signal to ACC lost
%     (ESC still sees the pedal); aeb_block 1 = AEB request not applied (AEB not credited,
%     HARA A-04). drv_react = driver reaction time to the takeover request in s (0 = no
%     reaction; 1 = the 1.0 s of the Stage 9/10 tests). Logs hflog (4 signals).
%
%   Requirement links from aeb_trace_map.m (the arbitration links are in
%   vehicle_trace_map.m since Stage 11a).
%
% Usage:  matlab -batch "cd simulink; build_aeb"            controller + harness + links
%         matlab -batch "cd simulink; build_aeb('harness')"  harness only (controller untouched)

if nargin < 1
  part = 'all';
end
here = fileparts(mfilename('fullpath'));
addpath(here);
if strcmp(part, 'all')
  build_requirements();               % in place, keeps internal IDs
  slreq.clear();
  build_controller(here);
end
build_harness(here);
if strcmp(part, 'all')
  link_from_map(here, aeb_trace_map());
  export_chart_image(here);
end
fprintf('build_aeb (%s): done\n', part);
end

% =========================================================================
function build_controller(folder)
mdl = 'aeb_controller';
P = aeb_params();
reset_model(mdl, folder);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
          'FixedStep', num2str(P.DT), 'StopTime', '60');

in_names = {'v_ego', 'v_target', 'distance', 'target_valid', 'target_in_path', 'meas_fresh', ...
            'accel_pos', 'indicator', 'aeb_off_btn', 'sensor_fault', 'meas_new'};
for i = 1:numel(in_names)
  y = 30 + 50 * (i - 1);
  add_block('simulink/Sources/In1', [mdl '/' in_names{i}], ...
            'Position', [20, y, 50, y + 14], 'SampleTime', num2str(P.DT));
end
out_names = {'aeb_a_req', 'aeb_state', 'fcw_acoustic', 'fcw_optical', 'failure_warning', ...
             'deact_warning', 'trans_id', 'ttc', 'a_need'};
for i = 1:numel(out_names)
  y = 30 + 50 * (i - 1);
  add_block('simulink/Sinks/Out1', [mdl '/' out_names{i}], 'Position', [1500, y, 1530, y + 14]);
end

% --- Subsystems --------------------------------------------------------------
s = new_subsystem(mdl, 'Input_Check', [200, 30, 350, 200], ...
  {'v_ego', 'v_target', 'distance', 'target_valid', 'meas_fresh', 'sensor_fault', 'meas_new'}, {'fault', 'sample_ok'});
add_mfun([s '/check'], [180, 60, 340, 220], strjoin({
  'function [fault, sample_ok] = check(v_ego, v_tgt, d, valid, fresh, sensor_fault, new_meas)'
  '% AEB-009 failure detection (aeb_input_check.m); sample_ok blocks the start of'
  '% FCW / braking on an implausible sample before the failure is debounced.'
  'persistent st'
  'if isempty(st), st = zeros(6, 1); end'
  '[fault, sample_ok, st] = aeb_input_check(v_ego, v_tgt, d, valid, fresh, sensor_fault, new_meas, st);'
  }, newline));
wire_in(s, {'v_ego', 'v_target', 'distance', 'target_valid', 'meas_fresh', 'sensor_fault', 'meas_new'}, 'check');
link(s, 'check/1', 'fault/1');
link(s, 'check/2', 'sample_ok/1');

s = new_subsystem(mdl, 'Threat_Assessment', [200, 240, 350, 420], ...
  {'v_ego', 'v_target', 'distance', 'target_valid', 'target_in_path'}, ...
  {'fcw_cond', 'pb_cond', 'fb_cond', 'risk_gone', 'ttc', 'a_need'});
add_mfun([s '/threat'], [180, 60, 340, 260], strjoin({
  'function [fcw_cond, pb_cond, fb_cond, risk_gone, ttc, a_need] = threat(v_ego, v_tgt, d, valid, in_path)'
  '% Required deceleration / TTC thresholds, FCW, two-stage braking (aeb_threat.m)'
  'persistent st'
  'if isempty(st), st = zeros(6, 1); end'
  '[fcw_cond, pb_cond, fb_cond, risk_gone, ttc, a_need, st] = aeb_threat(v_ego, v_tgt, d, valid, in_path, st);'
  }, newline));
wire_in(s, {'v_ego', 'v_target', 'distance', 'target_valid', 'target_in_path'}, 'threat');
names = {'fcw_cond', 'pb_cond', 'fb_cond', 'risk_gone', 'ttc', 'a_need'};
for i = 1:numel(names)
  link(s, sprintf('threat/%d', i), [names{i} '/1']);
end

% Activation speed with hysteresis (AEB-004 design choice): on at >= V_ON (8 km/h),
% off at <= V_OFF (6 km/h); margin to the R152 10 km/h bound against speed noise.
s = new_subsystem(mdl, 'Speed_Range', [200, 460, 350, 520], {'v_ego'}, {'v_ok'});
add_block('simulink/Discontinuities/Relay', [s '/hyst'], ...
          'OnSwitchValue', sprintf('%.17g', P.V_ON), 'OffSwitchValue', sprintf('%.17g', P.V_OFF), ...
          'OnOutputValue', '1', 'OffOutputValue', '0', 'Position', [150, 40, 200, 70]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', [s '/is_on'], ...
          'relop', '>', 'const', '0.5', 'OutDataTypeStr', 'boolean', 'Position', [250, 40, 300, 70]);
link(s, 'v_ego/1', 'hyst/1');  link(s, 'hyst/1', 'is_on/1');  link(s, 'is_on/1', 'v_ok/1');

s = new_subsystem(mdl, 'Driver_Interrupt', [200, 560, 350, 640], {'accel_pos', 'indicator'}, {'interrupt'});
add_block('simulink/Logic and Bit Operations/Compare To Constant', [s '/kickdown'], ...
          'relop', '>=', 'const', num2str(P.KICKDOWN), 'OutDataTypeStr', 'boolean', 'Position', [150, 40, 210, 70]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', [s '/indicator_on'], ...
          'relop', '>', 'const', '0.5', 'OutDataTypeStr', 'boolean', 'Position', [150, 100, 210, 130]);
add_block('simulink/Logic and Bit Operations/Logical Operator', [s '/or'], ...
          'Operator', 'OR', 'Inputs', '2', 'Position', [270, 60, 300, 110]);
link(s, 'accel_pos/1', 'kickdown/1');  link(s, 'indicator/1', 'indicator_on/1');
link(s, 'kickdown/1', 'or/1');  link(s, 'indicator_on/1', 'or/2');
link(s, 'or/1', 'interrupt/1');

s = new_subsystem(mdl, 'Deactivation', [200, 680, 350, 760], {'aeb_off_btn', 'v_ego'}, {'deact_req'});
add_mfun([s '/deact'], [180, 40, 340, 120], strjoin({
  'function deact_req = deact(off_btn, v_ego)'
  '% Two deliberate actions, only below 10 km/h (aeb_deactivation.m)'
  'persistent st'
  'if isempty(st), st = zeros(3, 1); end'
  '[deact_req, st] = aeb_deactivation(off_btn, v_ego, st);'
  }, newline));
link(s, 'aeb_off_btn/1', 'deact/1');  link(s, 'v_ego/1', 'deact/2');
link(s, 'deact/1', 'deact_req/1');

s = new_subsystem(mdl, 'Brake_Demand', [1100, 30, 1250, 100], {'stage'}, {'aeb_a_req'});
add_mfun([s '/demand'], [180, 40, 340, 100], strjoin({
  'function a = demand(stage)'
  '% Two-stage braking demand (AEB-003): partial -5, full -9 m/s^2'
  'P = aeb_params();'
  'if stage >= 2'
  '  a = P.DEMAND_FB;'
  'elseif stage >= 1'
  '  a = P.DEMAND_PB;'
  'else'
  '  a = 0;'
  'end'
  }, newline));
link(s, 'stage/1', 'demand/1');  link(s, 'demand/1', 'aeb_a_req/1');

s = new_subsystem(mdl, 'Warning_Outputs', [1100, 160, 1250, 320], ...
  {'fcw_on', 'failure_warn', 'deact_warn'}, {'fcw_acoustic', 'fcw_optical', 'failure_warning', 'deact_warning'});
srcs = {'fcw_on', 'fcw_on', 'failure_warn', 'deact_warn'};
outs = {'fcw_acoustic', 'fcw_optical', 'failure_warning', 'deact_warning'};
for i = 1:numel(outs)
  c = [s '/dbl_' outs{i}];
  add_block('simulink/Signal Attributes/Data Type Conversion', c, 'OutDataTypeStr', 'double', ...
            'Position', [300, 40 + 60 * (i - 1), 340, 70 + 60 * (i - 1)]);
  link(s, [srcs{i} '/1'], ['dbl_' outs{i} '/1']);
  link(s, ['dbl_' outs{i} '/1'], [outs{i} '/1']);
end

build_chart(mdl);

% --- Wiring --------------------------------------------------------------------
L = @(a, b) link(mdl, a, b);
L('v_ego/1', 'Input_Check/1');      L('v_target/1', 'Input_Check/2');
L('distance/1', 'Input_Check/3');   L('target_valid/1', 'Input_Check/4');
L('meas_fresh/1', 'Input_Check/5'); L('sensor_fault/1', 'Input_Check/6');
L('meas_new/1', 'Input_Check/7');
L('v_ego/1', 'Threat_Assessment/1');    L('v_target/1', 'Threat_Assessment/2');
L('distance/1', 'Threat_Assessment/3'); L('target_valid/1', 'Threat_Assessment/4');
L('target_in_path/1', 'Threat_Assessment/5');
L('v_ego/1', 'Speed_Range/1');
L('accel_pos/1', 'Driver_Interrupt/1'); L('indicator/1', 'Driver_Interrupt/2');
L('aeb_off_btn/1', 'Deactivation/1');   L('v_ego/1', 'Deactivation/2');
% chart: v_ok fcw_cond pb_cond fb_cond risk_gone interrupt fault deact_req
% v_ok = speed range AND plausible current sample (no FCW / braking start on bad data)
add_block('simulink/Logic and Bit Operations/Logical Operator', [mdl '/Operate_OK'], ...
          'Operator', 'AND', 'Inputs', '2', 'Position', [450, 470, 480, 520]);
L('Speed_Range/1', 'Operate_OK/1');
L('Input_Check/2', 'Operate_OK/2');
L('Operate_OK/1', 'AEB_StateMachine/1');
for i = 1:4
  L(sprintf('Threat_Assessment/%d', i), sprintf('AEB_StateMachine/%d', i + 1));
end
L('Driver_Interrupt/1', 'AEB_StateMachine/6');
L('Input_Check/1', 'AEB_StateMachine/7');
L('Deactivation/1', 'AEB_StateMachine/8');
% chart out: aeb_state fcw_on stage trans_id failure_warn deact_warn
L('AEB_StateMachine/3', 'Brake_Demand/1');
L('AEB_StateMachine/2', 'Warning_Outputs/1');
L('AEB_StateMachine/5', 'Warning_Outputs/2');
L('AEB_StateMachine/6', 'Warning_Outputs/3');
L('Brake_Demand/1', 'aeb_a_req/1');
L('AEB_StateMachine/1', 'aeb_state/1');
for i = 1:4
  L(sprintf('Warning_Outputs/%d', i), sprintf('%s/1', out_names{i + 2}));
end
L('AEB_StateMachine/4', 'trans_id/1');
L('Threat_Assessment/5', 'ttc/1');
L('Threat_Assessment/6', 'a_need/1');

save_system(mdl, fullfile(folder, [mdl '.slx']));
fprintf('build_aeb: saved %s.slx\n', mdl);
end

% -------------------------------------------------------------------------
function build_chart(mdl)
% OPERATIONAL{ARMED, FCW, BRAKING{PARTIAL, FULL}, INTERRUPTED}, FAULT, DEACTIVATED
blk = [mdl '/AEB_StateMachine'];
add_block('sflib/Chart', blk, 'Position', [600, 30, 850, 450]);
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', blk);
ch.ActionLanguage = 'MATLAB';
ch.UserSpecifiedStateTransitionExecutionOrder = true;
ins = {'v_ok', 'fcw_cond', 'pb_cond', 'fb_cond', 'risk_gone', 'interrupt', 'fault', 'deact_req'};
for i = 1:numel(ins)
  d = Stateflow.Data(ch);
  d.Name = ins{i};  d.Scope = 'Input';  d.DataType = 'boolean';  d.Port = i;
end
outs = {'aeb_state', 'double'; 'fcw_on', 'boolean'; 'stage', 'double'; 'trans_id', 'double';
        'failure_warn', 'boolean'; 'deact_warn', 'boolean'};
for i = 1:size(outs, 1)
  d = Stateflow.Data(ch);
  d.Name = outs{i, 1};  d.Scope = 'Output';  d.DataType = outs{i, 2};  d.Port = i;
  d.Props.InitialValue = '0';
end
d = Stateflow.Data(ch);
d.Name = 't_fcw';  d.Scope = 'Local';  d.DataType = 'double';  d.Props.InitialValue = '0';

sOp = Stateflow.State(ch);
sOp.LabelString = sprintf('OPERATIONAL\nentry:\nfailure_warn = false;\ndeact_warn = false;');
sOp.Position = [30 50 820 500];
sArm = Stateflow.State(sOp);
sArm.LabelString = sprintf('ARMED\nentry:\naeb_state = 0;\nfcw_on = false;\nstage = 0;');
sArm.Position = [60 130 170 100];
sFcw = Stateflow.State(sOp);
sFcw.LabelString = sprintf(['FCW\nentry:\naeb_state = 1;\nfcw_on = true;\nstage = 0;\nt_fcw = 0;\n' ...
                            'during:\nt_fcw = t_fcw + 0.02;']);
sFcw.Position = [330 120 180 130];
sBrk = Stateflow.State(sOp);
sBrk.LabelString = sprintf('BRAKING\nentry:\nfcw_on = true;');
sBrk.Position = [590 90 240 420];
sPb = Stateflow.State(sBrk);
sPb.LabelString = sprintf('PARTIAL\nentry:\naeb_state = 2;\nstage = 1;');
sPb.Position = [620 170 180 100];
sFb = Stateflow.State(sBrk);
sFb.LabelString = sprintf('FULL\nentry:\naeb_state = 3;\nstage = 2;');
sFb.Position = [620 380 180 100];
sInt = Stateflow.State(sOp);
sInt.LabelString = sprintf('INTERRUPTED\nentry:\naeb_state = 4;\nfcw_on = false;\nstage = 0;');
sInt.Position = [330 400 180 100];
sFlt = Stateflow.State(ch);
sFlt.LabelString = sprintf('FAULT\nentry:\naeb_state = 5;\nfcw_on = false;\nstage = 0;\nfailure_warn = true;');
sFlt.Position = [960 80 190 120];
sDeact = Stateflow.State(ch);
sDeact.LabelString = sprintf('DEACTIVATED\nentry:\naeb_state = 6;\nfcw_on = false;\nstage = 0;\ndeact_warn = true;');
sDeact.Position = [960 400 190 120];

add_default(ch, sOp);
add_default(sOp, sArm);
% No default transition in BRAKING: every transition into it targets PARTIAL or FULL
% directly (a default there was attached to OPERATIONAL by Stateflow and conflicted).

% A01..A13; the FCW time literal equals aeb_params().T_FCW_MIN (checked in stage10_run)
add_tr(sOp, sArm, sFcw, '[v_ok && fcw_cond && ~fb_cond]{trans_id = 1;}', 2, 2, 10);
add_tr(sOp, sArm, sFb,  '[v_ok && fb_cond]{trans_id = 2;}', 1, 5, 9);
add_tr(sOp, sFcw, sArm, '[risk_gone]{trans_id = 3;}', 4, 8, 4);
add_tr(sOp, sFcw, sPb,  '[pb_cond && t_fcw >= 0.8 - 1e-6]{trans_id = 4;}', 3, 2, 10);
add_tr(sOp, sFcw, sFb,  '[fb_cond]{trans_id = 5;}', 2, 4, 9.5);
add_tr(sBrk, sPb, sFb,  '[fb_cond]{trans_id = 6;}', 1, 6, 0);
add_tr(sOp, sBrk, sArm, '[risk_gone]{trans_id = 7;}', 2, 11, 1);
add_tr(sOp, sFcw, sInt, '[interrupt]{trans_id = 8;}', 1, 6, 0);
add_tr(sOp, sBrk, sInt, '[interrupt]{trans_id = 9;}', 1, 8, 3);
add_tr(sOp, sInt, sArm, '[risk_gone && ~interrupt]{trans_id = 10;}', 1, 9, 6);
add_tr(ch, sOp, sFlt, '[fault]{trans_id = 11;}', 1, 2.2, 9);
add_tr(ch, sFlt, sOp, '[~fault]{trans_id = 12;}', 1, 7.5, 2.8);
add_tr(ch, sOp, sDeact, '[deact_req && ~fault]{trans_id = 13;}', 2, 3.5, 9);
end

% =========================================================================
function build_harness(folder)
mdl = 'acc_aeb_harness';
P = acc2_params();
reset_model(mdl, folder);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
          'FixedStep', num2str(P.DT), 'StopTime', '60');
set_param(mdl, 'InitFcn', sprintf([ ...
  '%% Defaults, only if not set in the base workspace\n' ...
  'if ~exist(''drv'', ''var''), drv = zeros(2, 16); drv(2, 1) = 1; end\n' ...
  'if ~exist(''lead_profile'', ''var''), lead_profile = [0 20; 1 20]; end\n' ...
  'if ~exist(''lead_lat'', ''var''), lead_lat = [0 0; 1 0]; end\n' ...
  'if ~exist(''v_ego0'', ''var''), v_ego0 = 25; end\n' ...
  'if ~exist(''d0'', ''var''), d0 = 60; end\n' ...
  'if ~exist(''drv_react'', ''var''), drv_react = 0; end\n' ...
  'if ~exist(''brake_decel'', ''var''), brake_decel = -3; end\n' ...
  'if ~exist(''accel_drv'', ''var''), accel_drv = 1.5; end\n' ...
  'if ~exist(''drv_mode'', ''var''), drv_mode = 0; end\n' ...
  'if ~exist(''drv_brake_on_aeb'', ''var''), drv_brake_on_aeb = -3; end\n' ...
  'if ~exist(''slope_profile'', ''var''), slope_profile = [0 0; 1 0]; end\n' ...
  'if ~exist(''obj2_profile'', ''var''), obj2_profile = [0 0; 1 0]; end\n' ...
  'if ~exist(''obj2_lat'', ''var''), obj2_lat = [0 3.5; 1 3.5]; end\n' ...
  'if ~exist(''obj2_d0'', ''var''), obj2_d0 = 1000; end\n' ...
  'if ~exist(''obj2_on'', ''var''), obj2_on = 0; end\n' ...
  'if ~exist(''radar_blank_profile'', ''var''), radar_blank_profile = [0 0; 1 0]; end\n' ...
  'if ~exist(''radar_seed'', ''var''), radar_seed = 1; end\n' ...
  'if ~exist(''radar_az_scale'', ''var''), radar_az_scale = 1; end\n' ...
  'if ~exist(''hf_profile'', ''var''), hf_profile = [0 0 0 0 0 0; 1 0 0 0 0 0]; end\n']));
set_param(mdl, 'PreLoadFcn', ['if ~exist(''PLANT_MODEL'', ''var''), PLANT_MODEL = 2; end; ' ...
                              'if ~exist(''SENSOR_MODEL'', ''var''), SENSOR_MODEL = 1; end']);
dt = num2str(P.DT);

add_block('simulink/Sources/From Workspace', [mdl '/driver_inputs'], 'VariableName', 'drv', ...
          'SampleTime', dt, 'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', ...
          'Position', [20, 400, 110, 430]);
add_block('simulink/Signal Routing/Demux', [mdl '/drv_demux'], 'Outputs', '15', 'Position', [150, 150, 155, 750]);
add_block('simulink/Sources/From Workspace', [mdl '/lead_speed'], 'VariableName', 'lead_profile', ...
          'SampleTime', dt, 'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value', ...
          'Position', [20, 850, 110, 880]);
add_block('simulink/Sources/From Workspace', [mdl '/lead_lateral'], 'VariableName', 'lead_lat', ...
          'SampleTime', dt, 'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value', ...
          'Position', [20, 920, 110, 950]);

add_mfun([mdl '/sensor_and_faults'], [300, 820, 470, 1100], strjoin({
  'function [v_ego_m, v_lead_m, d_m, acc_valid, aeb_valid, in_path, fresh] = sensor_and_faults(v_ego_s, d_s, v_s, y_s, valid_s, fresh_s, d_alt, v_alt, y_alt, valid_alt, fault_mode)'
  '% Forward sensor output (Sensor variant: IDEAL or RADAR) + fault injection.'
  '% in_path: lateral offset of the target below 1.5 m (IDEAL: object 1; RADAR: the target'
  '% chosen by the radar target selection, already in path). ACC follows only in-path targets.'
  '% fault_mode 1: ego speed out of range (99 m/s)       2: stale measurements (fresh = 0)'
  '%            3: target data frozen, sensor alive (SG-06) 4: distance corrupted +20 m (SG-06)'
  '%            5: swapped target: data of the other track reported as the in-path target (SG-06)'
  'persistent frz'
  'if isempty(frz), frz = zeros(3, 1); end'
  'v_ego_m = v_ego_s;  v_lead_m = v_s;  d_m = d_s;  y = y_s;  valid = valid_s;  fresh = fresh_s;'
  'if fault_mode == 1'
  '  v_ego_m = 99;'
  'elseif fault_mode == 2'
  '  fresh = 0;'
  'elseif fault_mode == 3'
  '  d_m = frz(1);  v_lead_m = frz(2);  y = frz(3);'
  'elseif fault_mode == 4'
  '  d_m = d_s + 20;'
  'elseif fault_mode == 5 && valid_alt > 0.5'
  '  d_m = d_alt;  v_lead_m = v_alt;  y = 0;  valid = 1;'
  'end'
  'if fault_mode ~= 3'
  '  frz = [d_s; v_s; y_s];'
  'end'
  'in_path = double(valid > 0.5 && abs(y) < 1.5);'
  'aeb_valid = double(valid > 0.5 && d_m >= 0);'
  'acc_valid = double(aeb_valid > 0.5 && in_path > 0.5);'
  }, newline));

% --- Forward sensor (Stage 11b): IDEAL / RADAR variant, second object, radar test input ---
slb_add_sensor_variant(mdl, 'Sensor', [200, 1150, 260, 1450]);
add_block('simulink/Sources/Constant', [mdl '/lead_present'], 'Value', '1', 'SampleTime', dt, ...
          'Position', [20, 1000, 50, 1020]);
add_block('simulink/Sources/From Workspace', [mdl '/obj2_speed'], 'VariableName', 'obj2_profile', ...
          'SampleTime', dt, 'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value', ...
          'Position', [20, 1050, 110, 1080]);
add_block('simulink/Sources/From Workspace', [mdl '/obj2_lateral'], 'VariableName', 'obj2_lat', ...
          'SampleTime', dt, 'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value', ...
          'Position', [20, 1110, 110, 1140]);
add_block('simulink/Sources/Constant', [mdl '/obj2_present'], 'Value', 'obj2_on', 'SampleTime', dt, ...
          'Position', [20, 1170, 50, 1190]);
add_block('simulink/Sources/From Workspace', [mdl '/radar_blank'], 'VariableName', 'radar_blank_profile', ...
          'SampleTime', dt, 'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', ...
          'Position', [20, 1230, 110, 1260]);
add_block('simulink/Math Operations/Sum', [mdl '/y1'], 'Inputs', '+-', 'IconShape', 'rectangular', ...
          'Position', [140, 960, 160, 990]);
add_block('simulink/Math Operations/Sum', [mdl '/y2'], 'Inputs', '+-', 'IconShape', 'rectangular', ...
          'Position', [140, 1110, 160, 1140]);
add_block('simulink/Math Operations/Sum', [mdl '/dist2'], 'Inputs', '+-', 'IconShape', 'rectangular', ...
          'Position', [140, 1050, 160, 1080]);

add_mfun([mdl '/driver_model'], [300, 500, 470, 720], strjoin({
  'function [brake_pedal, accel_pedal, a_brake, a_accel, accel_pos, indicator, ego_lat] = driver_model(tor, fcw, aeb_braking, brake_cmd, accel_cmd, accel_pos_cmd, indicator_cmd, v_ego, v_lead, d, drv_react, brake_decel, accel_drv, drv_mode, drv_brake_on_aeb)'
  '% Scenario pedals + scripted reactions:'
  '%  drv_react > 0.5 : brakes at -8 m/s^2, drv_react s after the ACC takeover request'
  '%                    (reaction time; 1 = 1.0 s as in Stages 9/10, Stage 11c sensitivity);'
  '%                    counted from the FIRST takeover request (Stage 11c: the driver also'
  '%                    reacts to a warning that ends before the reaction time, e.g. the'
  '%                    2 s SM-03 takeover request)'
  '%  drv_mode 1  : kick-down 0.3 s after the first FCW, then changes lane (3.5 m in 2 s)'
  '%  drv_mode 2  : indicator 0.2 s after AEB braking starts, then changes lane'
  '%  drv_mode 3  : brakes at drv_brake_on_aeb, 0.3 s after AEB braking starts'
  '%  drv_mode 4  : manual following (stop-and-go): normal gap 3 m + 1.5 s, pedals only,'
  '%                a = 0.3 (d - d_des) + 0.8 (v_lead - v_ego), limited to [-3, 1.5] m/s^2'
  '%                (v_ego, v_lead, d seen one cycle late: driver perception)'
  'persistent t_tor braking t_evt evt'
  'if isempty(t_tor), t_tor = 0; braking = false; t_evt = 0; evt = false; end'
  'if tor > 0.5 || t_tor > 0'
  '  t_tor = t_tor + 0.02;'
  'end'
  'if drv_react > 0.5 && t_tor >= drv_react - 1e-9'
  '  braking = true;'
  'end'
  'if ~evt && ((drv_mode == 1 && fcw > 0.5) || (drv_mode >= 2 && aeb_braking > 0.5))'
  '  evt = true;'
  'end'
  'if evt'
  '  t_evt = t_evt + 0.02;'
  'end'
  'brake_pedal = double(brake_cmd > 0.5 || braking);'
  'accel_pos = accel_pos_cmd;'
  'indicator = indicator_cmd;'
  'a_brake = brake_decel;'
  'if braking'
  '  a_brake = -8;'
  'end'
  'ego_lat = 0;'
  'if drv_mode == 1 && t_evt >= 0.3'
  '  accel_pos = double(t_evt < 1.8);'
  '  ego_lat = min(3.5, 3.5 * (t_evt - 0.3) / 2);'
  'elseif drv_mode == 2 && t_evt >= 0.2'
  '  indicator = double(t_evt < 2.2);'
  '  ego_lat = min(3.5, 3.5 * (t_evt - 0.2) / 2);'
  'elseif drv_mode == 3 && t_evt >= 0.3'
  '  brake_pedal = 1;'
  '  a_brake = drv_brake_on_aeb;'
  'end'
  'accel_pedal = double(accel_cmd > 0.5 || accel_pos > 0.05);'
  'a_accel = accel_drv;'
  'if drv_mode == 4'
  '  a_f = 0.3 * (d - (3 + 1.5 * v_ego)) + 0.8 * (v_lead - v_ego);'
  '  a_f = min(max(a_f, -3), 1.5);'
  '  if a_f < 0'
  '    brake_pedal = 1;  a_brake = a_f;  accel_pedal = 0;'
  '  else'
  '    brake_pedal = 0;  accel_pedal = 1;  a_accel = a_f;'
  '  end'
  'end'
  }, newline));
set_param_scope([mdl '/driver_model'], {'drv_react', 'brake_decel', 'accel_drv', 'drv_mode', 'drv_brake_on_aeb'});

% Plant: KINEMATIC / DYNAMIC variant, ESC arbitration inside (ACC-V-004, AEB-008)
slb_add_plant_variant(mdl, 'Plant', [1300, 480, 1480, 720]);
add_block('simulink/Sources/From Workspace', [mdl '/slope'], 'VariableName', 'slope_profile', ...
          'SampleTime', dt, 'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value', ...
          'Position', [1150, 690, 1230, 720]);
add_dti(mdl, 'Int_xl', [160, 900, 200, 940], 'd0', '', '');
add_dti(mdl, 'Int_x2', [80, 1050, 110, 1080], 'obj2_d0', '', '');
add_block('simulink/Math Operations/Sum', [mdl '/dist'], 'Inputs', '+-', 'IconShape', 'rectangular', ...
          'Position', [230, 890, 260, 950]);

add_block('simulink/Ports & Subsystems/Model', [mdl '/ACC_ECU_v2'], 'ModelName', 'acc_controller_v2', ...
          'SimulationMode', 'Normal', 'Position', [700, 100, 900, 800]);
add_block('simulink/Ports & Subsystems/Model', [mdl '/AEB_ECU'], 'ModelName', 'aeb_controller', ...
          'SimulationMode', 'Normal', 'Position', [700, 880, 900, 1300]);

% --- Harness-level fault injection (Stage 11c FTTI runs; controllers untouched) ---------
add_block('simulink/Sources/From Workspace', [mdl '/hf_inputs'], 'VariableName', 'hf_profile', ...
          'SampleTime', dt, 'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', ...
          'Position', [960, 1350, 1050, 1380]);
add_mfun([mdl '/harness_faults'], [1100, 1300, 1250, 1450], strjoin({
  'function [a_acc_out, tor_out, a_aeb_out] = harness_faults(a_acc, tor, a_aeb, hf)'
  '% Harness-level fault injection (Stage 11c, FTTI measurement). Outside the controllers:'
  '% faults on the ACC -> ESC request path, on the takeover request to the driver (HMI),'
  '% and AEB not credited (HARA A-04). The brake-pedal fault is in pedal_fault (separate'
  '% block: one block on both the ACC output and the ACC pedal input is an algebraic loop).'
  '% hf = [a_mode a_val tor_block pedal_block aeb_block]'
  '%   a_mode 0 pass  1 replaced by a_val  2 frozen at the onset value  3 scaled by a_val'
  'persistent a_frz'
  'if isempty(a_frz), a_frz = 0; end'
  'a_acc_out = a_acc;'
  'if hf(1) == 1'
  '  a_acc_out = hf(2);'
  'elseif hf(1) == 2'
  '  a_acc_out = a_frz;'
  'elseif hf(1) == 3'
  '  a_acc_out = a_acc * hf(2);'
  'end'
  'if hf(1) ~= 2'
  '  a_frz = a_acc;'
  'end'
  'tor_out = tor * double(hf(3) < 0.5);'
  'a_aeb_out = a_aeb * double(hf(5) < 0.5);'
  }, newline));
add_mfun([mdl '/pedal_fault'], [600, 230, 680, 280], strjoin({
  'function brake_to_acc = pedal_fault(brake_pedal, hf)'
  '% Harness-level fault (Stage 11c): brake-pedal signal to ACC lost (hf(4) = 1); the ESC'
  '% still receives the pedal directly from the driver model.'
  'brake_to_acc = brake_pedal * double(hf(4) < 0.5);'
  }, newline));
add_block('simulink/Signal Routing/Mux', [mdl '/hf_mux'], 'Inputs', '4', 'Position', [1300, 1500, 1305, 1600]);
add_block('simulink/Sinks/To Workspace', [mdl '/hflog'], 'VariableName', 'hflog', ...
          'SaveFormat', 'Structure With Time', 'SampleTime', dt, 'MaxDataPoints', 'inf', ...
          'Position', [1340, 1535, 1410, 1565]);

delays = {'pedal_delay_b', 'pedal_delay_a', 'tor_delay', 'fcw_delay', 'aebb_delay', ...
          'drv_v_delay', 'drv_vl_delay', 'drv_d_delay'};
for i = 1:numel(delays)
  add_block('simulink/Discrete/Unit Delay', [mdl '/' delays{i}], 'InitialCondition', '0', ...
            'SampleTime', dt, 'Position', [560, 300 + 60 * i, 590, 330 + 60 * i]);
end
add_block('simulink/Logic and Bit Operations/Compare To Constant', [mdl '/aeb_braking'], ...
          'relop', '<', 'const', '0', 'OutDataTypeStr', 'boolean', 'Position', [1000, 1150, 1050, 1180]);

add_block('simulink/Signal Routing/Mux', [mdl '/log_mux'], 'Inputs', '30', 'Position', [2050, 100, 2055, 1300]);
add_block('simulink/Sinks/To Workspace', [mdl '/aeblog'], 'VariableName', 'aeblog', ...
          'SaveFormat', 'Structure With Time', 'SampleTime', dt, 'MaxDataPoints', 'inf', ...
          'Position', [2100, 685, 2170, 715]);

% --- Wiring ------------------------------------------------------------------------
L = @(a, b) link(mdl, a, b);
L('driver_inputs/1', 'drv_demux/1');
L('lead_speed/1', 'Int_xl/1');
L('Int_xl/1', 'dist/1');  L('Plant/2', 'dist/2');
% truth -> Sensor: v_ego d1 v1 y1 p1 d2 v2 y2 p2 blank
L('lead_lateral/1', 'y1/1');   L('driver_model/7', 'y1/2');
L('obj2_speed/1', 'Int_x2/1');
L('Int_x2/1', 'dist2/1');      L('Plant/2', 'dist2/2');
L('obj2_lateral/1', 'y2/1');   L('driver_model/7', 'y2/2');
sens_in = {'Plant/1', 'dist/1', 'lead_speed/1', 'y1/1', 'lead_present/1', 'dist2/1', ...
           'obj2_speed/1', 'y2/1', 'obj2_present/1', 'radar_blank/1'};
for i = 1:numel(sens_in)
  L(sens_in{i}, sprintf('Sensor/%d', i));
end
% Sensor -> sensor_and_faults: v_ego d v y valid fresh | d_alt v_alt y_alt valid_alt | fault_mode
saf_in = {'Sensor/1', 'Sensor/2', 'Sensor/3', 'Sensor/4', 'Sensor/5', 'Sensor/6', ...
          'Sensor/8', 'Sensor/9', 'Sensor/10', 'Sensor/11', 'drv_demux/10'};
for i = 1:numel(saf_in)
  L(saf_in{i}, sprintf('sensor_and_faults/%d', i));
end
% radarlog: 1 v_ego_m 2 d_sel 3 v_sel 4 y_sel 5 valid_sel 6 fresh 7 sel_id 8 d_alt 9 v_alt
%           10 y_alt 11 valid_alt 12 n_conf | truth 13 d1 14 y1 15 d2 16 y2
add_block('simulink/Signal Routing/Mux', [mdl '/radar_mux'], 'Inputs', '16', 'Position', [2050, 1400, 2055, 1800]);
add_block('simulink/Sinks/To Workspace', [mdl '/radarlog'], 'VariableName', 'radarlog', ...
          'SaveFormat', 'Structure With Time', 'SampleTime', dt, 'MaxDataPoints', 'inf', ...
          'Position', [2100, 1585, 2170, 1615]);
for i = 1:12
  L(sprintf('Sensor/%d', i), sprintf('radar_mux/%d', i));
end
L('dist/1', 'radar_mux/13');  L('y1/1', 'radar_mux/14');
L('dist2/1', 'radar_mux/15'); L('y2/1', 'radar_mux/16');
L('radar_mux/1', 'radarlog/1');

% ACC (14 inputs, as Stage 9)
L('sensor_and_faults/1', 'ACC_ECU_v2/1');
L('sensor_and_faults/2', 'ACC_ECU_v2/2');
L('sensor_and_faults/3', 'ACC_ECU_v2/3');
L('sensor_and_faults/4', 'ACC_ECU_v2/4');
L('sensor_and_faults/7', 'ACC_ECU_v2/5');
for i = 1:7
  L(sprintf('drv_demux/%d', i), sprintf('ACC_ECU_v2/%d', i + 5));
end
L('driver_model/1', 'pedal_delay_b/1');  L('pedal_delay_b/1', 'pedal_fault/1');
L('pedal_fault/1', 'ACC_ECU_v2/13');
L('driver_model/2', 'pedal_delay_a/1');  L('pedal_delay_a/1', 'ACC_ECU_v2/14');

% AEB (10 inputs)
L('sensor_and_faults/1', 'AEB_ECU/1');
L('sensor_and_faults/2', 'AEB_ECU/2');
L('sensor_and_faults/3', 'AEB_ECU/3');
L('sensor_and_faults/5', 'AEB_ECU/4');
L('sensor_and_faults/6', 'AEB_ECU/5');
L('sensor_and_faults/7', 'AEB_ECU/6');
L('driver_model/5', 'AEB_ECU/7');
L('driver_model/6', 'AEB_ECU/8');
L('drv_demux/13', 'AEB_ECU/9');
L('drv_demux/14', 'AEB_ECU/10');
L('Sensor/13', 'AEB_ECU/11');
L('Sensor/13', 'ACC_ECU_v2/15');

% Driver model: tor fcw aeb_braking brake accel accel_pos indicator
L('ACC_ECU_v2/6', 'harness_faults/2');  L('harness_faults/2', 'tor_delay/1');
L('tor_delay/1', 'driver_model/1');
L('AEB_ECU/3', 'fcw_delay/1');        L('fcw_delay/1', 'driver_model/2');
L('harness_faults/3', 'aeb_braking/1');      L('aeb_braking/1', 'aebb_delay/1');  L('aebb_delay/1', 'driver_model/3');
L('drv_demux/8', 'driver_model/4');
L('drv_demux/9', 'driver_model/5');
L('drv_demux/11', 'driver_model/6');
L('drv_demux/12', 'driver_model/7');
L('Plant/1', 'drv_v_delay/1');         L('drv_v_delay/1', 'driver_model/8');
L('lead_speed/1', 'drv_vl_delay/1');   L('drv_vl_delay/1', 'driver_model/9');
L('dist/1', 'drv_d_delay/1');          L('drv_d_delay/1', 'driver_model/10');

% Plant: a_acc a_aeb brake_pedal accel_pedal a_brake a_accel acc_force slope
L('ACC_ECU_v2/1', 'harness_faults/1');  L('AEB_ECU/1', 'harness_faults/3');
L('hf_inputs/1', 'harness_faults/4');    L('hf_inputs/1', 'pedal_fault/2');
L('harness_faults/1', 'Plant/1');
L('harness_faults/3', 'Plant/2');
% hflog: 1 ACC request to the ESC  2 takeover request to the driver  3 brake pedal seen by
%        ACC  4 AEB request to the ESC (after harness_faults)
L('harness_faults/1', 'hf_mux/1');  L('harness_faults/2', 'hf_mux/2');
L('pedal_fault/1', 'hf_mux/3');     L('harness_faults/3', 'hf_mux/4');
L('hf_mux/1', 'hflog/1');
for i = 1:4
  L(sprintf('driver_model/%d', i), sprintf('Plant/%d', i + 2));
end
L('drv_demux/15', 'Plant/7');
L('slope/1', 'Plant/8');

% log: 1 v_ego 2 v_lead 3 d 4 a_ego 5 a_acc 6 acc_state 7 v_set 8 t_gap 9 target_disp
%      10 tor 11 brake_light 12 acc_fault 13 acc_trans 14 sm02 15 brake_pedal 16 accel_pedal
%      17 a_plant 18 acc_valid 19 aeb_a_req 20 aeb_state 21 fcw 22 failure_warning
%      23 deact_warning 24 aeb_trans 25 ttc 26 a_need 27 in_path 28 a_acc_used
%      29 v_ego_meas (speed seen by the controllers) 30 in_path_true (|y1| < 1.5 m, truth)
srcs = {'Plant/1', 'lead_speed/1', 'dist/1', 'Plant/3', 'ACC_ECU_v2/1', 'ACC_ECU_v2/2', ...
        'ACC_ECU_v2/3', 'ACC_ECU_v2/4', 'ACC_ECU_v2/5', 'ACC_ECU_v2/6', 'ACC_ECU_v2/7', ...
        'ACC_ECU_v2/8', 'ACC_ECU_v2/9', 'ACC_ECU_v2/10', 'driver_model/1', 'driver_model/2', ...
        'Plant/4', 'sensor_and_faults/4', 'AEB_ECU/1', 'AEB_ECU/2', 'AEB_ECU/3', ...
        'AEB_ECU/5', 'AEB_ECU/6', 'AEB_ECU/7', 'AEB_ECU/8', 'AEB_ECU/9', 'sensor_and_faults/6', ...
        'Plant/5', 'sensor_and_faults/1', 'in_path_true/1'};
add_block('simulink/Math Operations/Abs', [mdl '/abs_y1'], 'Position', [1900, 1250, 1930, 1280]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', [mdl '/in_path_cmp'], ...
          'relop', '<', 'const', '1.5', 'OutDataTypeStr', 'boolean', 'Position', [1960, 1250, 2010, 1280]);
add_block('simulink/Signal Attributes/Data Type Conversion', [mdl '/in_path_true'], ...
          'OutDataTypeStr', 'double', 'Position', [2030, 1250, 2070, 1280]);
L('y1/1', 'abs_y1/1');  L('abs_y1/1', 'in_path_cmp/1');  L('in_path_cmp/1', 'in_path_true/1');
for i = 1:numel(srcs)
  L(srcs{i}, sprintf('log_mux/%d', i));
end
L('log_mux/1', 'aeblog/1');

save_system(mdl, fullfile(folder, [mdl '.slx']));
fprintf('build_aeb: saved %s.slx\n', mdl);
end

% =========================================================================
function link_from_map(folder, M)
rs = slreq.load(fullfile(folder, 'acc_requirements.slreqx'));
if ~bdIsLoaded(M.model)
  load_system(fullfile(folder, [M.model '.slx']));
end
n = 0;
for i = 1:size(M.blocks, 1)
  n = n + make_links(rs, get_param([M.model '/' M.blocks{i, 1}], 'Handle'), M.blocks{i, 2});
end
if ~isempty(M.chart)
  ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', [M.model '/' M.chart]);
  for i = 1:size(M.states, 1)
    n = n + make_links(rs, find(ch, '-isa', 'Stateflow.State', 'Name', M.states{i, 1}), M.states{i, 2});
  end
  all_t = find(ch, '-isa', 'Stateflow.Transition');
  for i = 1:size(M.trans, 1)
    t = all_t(contains({all_t.LabelString}, M.trans{i, 1}));
    n = n + make_links(rs, t(1), M.trans{i, 2});
  end
end
save_system(M.model);
ls = slreq.find('Type', 'LinkSet');
for i = 1:numel(ls)
  save(ls(i));
end
close_system(M.model);
fprintf('build_aeb: %d requirement links created in %s\n', n, M.model);
end

function n = make_links(rs, src, ids)
n = 0;
for k = 1:numel(ids)
  r = find(rs, 'Type', 'Requirement', 'Id', ids{k});
  if isempty(r)
    error('build_aeb: requirement %s not found in the requirement set', ids{k});
  end
  slreq.createLink(src, r);
  n = n + 1;
end
end

function export_chart_image(folder)
mdl = 'aeb_controller';
fig_dir = fullfile(folder, '..', 'results', 'figures');
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end
out = fullfile(fig_dir, 'stage10_aeb_state_machine.png');
load_system(fullfile(folder, [mdl '.slx']));
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', [mdl '/AEB_StateMachine']);
try
  sfprint(ch, 'png', out, 1);
  fprintf('build_aeb: state machine image -> %s\n', out);
catch err
  fprintf('build_aeb: could not export the state machine image (%s)\n', err.message);
end
close_system(mdl, 0);
end

% =========================================================================
function reset_model(mdl, folder)
% New empty model; also removes the link file of a previous build.
if bdIsLoaded(mdl)
  close_system(mdl, 0);
end
for f = {[mdl '.slx'], [mdl '~mdl.slmx']}
  p = fullfile(folder, f{1});
  if exist(p, 'file')
    delete(p);
  end
end
new_system(mdl);
load_system(mdl);
end

function s = new_subsystem(mdl, name, pos, in_names, out_names)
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

function wire_in(s, names, blk)
for i = 1:numel(names)
  link(s, [names{i} '/1'], sprintf('%s/%d', blk, i));
end
end

function add_mfun(path, pos, code)
add_block('simulink/User-Defined Functions/MATLAB Function', path, 'Position', pos);
chart = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', path);
chart.Script = code;
end

function set_param_scope(path, names)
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

function t = add_tr(parent, src, dst, label, order, src_clock, dst_clock)
t = Stateflow.Transition(parent);
t.Source = src;  t.Destination = dst;
t.SourceOClock = src_clock;  t.DestinationOClock = dst_clock;
t.LabelString = label;
t.ExecutionOrder = order;
end

function add_default(parent, dst)
t = Stateflow.Transition(parent);
t.Destination = dst;
t.DestinationOClock = 0;
t.SourceEndpoint = t.DestinationEndpoint - [0 30];
end

function link(sys, src, dst)
add_line(sys, src, dst, 'autorouting', 'smart');
end
