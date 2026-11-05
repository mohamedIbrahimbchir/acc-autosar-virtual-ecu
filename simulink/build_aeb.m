function build_aeb()
% BUILD_AEB  Build the Stage 10 models by script (acc_controller_v2 is not touched).
%
%   simulink/aeb_controller.slx  FCW + AEB, separate function (AEB-001..AEB-011, UN R152)
%     In : 1 v_ego  2 v_target  3 distance  4 target_valid  5 target_in_path
%          6 meas_fresh  7 accel_pos  8 indicator  9 aeb_off_btn  10 sensor_fault
%     Out: 1 aeb_a_req (0 / -5 / -9 m/s^2)  2 aeb_state (0 ARMED, 1 FCW, 2 PARTIAL,
%          3 FULL, 4 INTERRUPTED, 5 FAULT, 6 DEACTIVATED)  3 fcw_acoustic  4 fcw_optical
%          5 failure_warning  6 deact_warning  7 trans_id (A01..A13)  8 ttc  9 a_need
%     Logic: aeb_threat.m, aeb_input_check.m, aeb_deactivation.m (pure functions,
%     unit-tested by tests/stage10_run.m); parameters aeb_params.m.
%
%   simulink/acc_aeb_harness.slx  MIL harness: acc_controller_v2 + aeb_controller +
%     Brake_Arbitration (vehicle side: final request = min(ACC limited to >= -5 m/s^2,
%     AEB unlimited, driver brake), ACC-V-004 / AEB-008) + lateral target position
%     (in-path flag) + driver model + plant (lag 0.5 s, a in [-9, 3]).
%     Workspace: drv (N x 16, see tests/drv_inputs.m), lead_profile [t v], lead_lat
%     [t y] (lateral offset of the target from the ego lane centre, m), v_ego0, d0,
%     drv_react, brake_decel, accel_drv, drv_mode (0 none, 1 kick-down + lane change
%     after FCW, 2 indicator + lane change after AEB braking starts, 3 driver brakes
%     when AEB brakes), drv_brake_on_aeb (m/s^2). Logs aeblog (28 signals).
%
%   Requirement links from aeb_trace_map.m and aeb_harness_trace_map.m.
%
% Usage:  matlab -batch "cd simulink; build_aeb"

here = fileparts(mfilename('fullpath'));
addpath(here);
build_requirements();                 % in place: adds AEB-011, keeps internal IDs
slreq.clear();
build_controller(here);
build_harness(here);
link_from_map(here, aeb_trace_map());
link_from_map(here, aeb_harness_trace_map());
export_chart_image(here);
fprintf('build_aeb: done\n');
end

% =========================================================================
function build_controller(folder)
mdl = 'aeb_controller';
P = aeb_params();
reset_model(mdl, folder);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
          'FixedStep', num2str(P.DT), 'StopTime', '60');

in_names = {'v_ego', 'v_target', 'distance', 'target_valid', 'target_in_path', 'meas_fresh', ...
            'accel_pos', 'indicator', 'aeb_off_btn', 'sensor_fault'};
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
  {'v_ego', 'v_target', 'distance', 'target_valid', 'meas_fresh', 'sensor_fault'}, {'fault', 'sample_ok'});
add_mfun([s '/check'], [180, 60, 340, 220], strjoin({
  'function [fault, sample_ok] = check(v_ego, v_tgt, d, valid, fresh, sensor_fault)'
  '% AEB-009 failure detection (aeb_input_check.m); sample_ok blocks the start of'
  '% FCW / braking on an implausible sample before the failure is debounced.'
  'persistent st'
  'if isempty(st), st = zeros(3, 1); end'
  '[fault, sample_ok, st] = aeb_input_check(v_ego, v_tgt, d, valid, fresh, sensor_fault, st);'
  }, newline));
wire_in(s, {'v_ego', 'v_target', 'distance', 'target_valid', 'meas_fresh', 'sensor_fault'}, 'check');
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

s = new_subsystem(mdl, 'Speed_Range', [200, 460, 350, 520], {'v_ego'}, {'v_ok'});
add_block('simulink/Logic and Bit Operations/Compare To Constant', [s '/ge_vmin'], ...
          'relop', '>=', 'const', sprintf('%.17g', P.V_MIN), 'OutDataTypeStr', 'boolean', ...
          'Position', [150, 40, 220, 70]);      % full precision: 10 km/h itself is included
link(s, 'v_ego/1', 'ge_vmin/1');  link(s, 'ge_vmin/1', 'v_ok/1');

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
  'if ~exist(''drv_brake_on_aeb'', ''var''), drv_brake_on_aeb = -3; end\n']));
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

add_mfun([mdl '/sensor_and_faults'], [300, 820, 470, 980], strjoin({
  'function [v_ego_m, v_lead_m, d_m, acc_valid, aeb_valid, in_path, fresh] = sensor_and_faults(v_ego, v_lead, d, fault_mode, lead_lat, ego_lat)'
  '% Ideal target object (no radar model before Stage 11) + simple lateral model + ACC input faults.'
  '% in_path: target lateral offset from the ego lane centre below 1.5 m.'
  '% ACC follows only in-path targets (stand-in for target selection, Stage 11).'
  'v_ego_m = v_ego; v_lead_m = v_lead; d_m = d;'
  'in_path = double(abs(lead_lat - ego_lat) < 1.5);'
  'aeb_valid = double(d >= 0 && d < 250);'
  'acc_valid = double(aeb_valid > 0.5 && in_path > 0.5);'
  'fresh = 1;'
  'if fault_mode == 1'
  '  v_ego_m = 99;'
  'elseif fault_mode == 2'
  '  fresh = 0;'
  'end'
  }, newline));

add_mfun([mdl '/driver_model'], [300, 500, 470, 720], strjoin({
  'function [brake_pedal, accel_pedal, a_brake, a_accel, accel_pos, indicator, ego_lat] = driver_model(tor, fcw, aeb_braking, brake_cmd, accel_cmd, accel_pos_cmd, indicator_cmd, drv_react, brake_decel, accel_drv, drv_mode, drv_brake_on_aeb)'
  '% Scenario pedals + scripted reactions:'
  '%  drv_react 1 : brakes at -8 m/s^2, 1.0 s after the ACC takeover request'
  '%  drv_mode 1  : kick-down 0.3 s after the first FCW, then changes lane (3.5 m in 2 s)'
  '%  drv_mode 2  : indicator 0.2 s after AEB braking starts, then changes lane'
  '%  drv_mode 3  : brakes at drv_brake_on_aeb, 0.3 s after AEB braking starts'
  'persistent t_tor braking t_evt evt'
  'if isempty(t_tor), t_tor = 0; braking = false; t_evt = 0; evt = false; end'
  'if tor > 0.5'
  '  t_tor = t_tor + 0.02;'
  'elseif ~braking'
  '  t_tor = 0;'
  'end'
  'if drv_react > 0.5 && t_tor >= 1.0'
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
  }, newline));
set_param_scope([mdl '/driver_model'], {'drv_react', 'brake_decel', 'accel_drv', 'drv_mode', 'drv_brake_on_aeb'});

% Brake arbitration (vehicle side, other item): AEB-008, ACC-V-004
s = new_subsystem(mdl, 'Brake_Arbitration', [1300, 480, 1460, 640], ...
  {'a_acc', 'a_aeb', 'brake_pedal', 'accel_pedal', 'a_brake', 'a_accel', 'acc_force'}, {'a_cmd', 'a_acc_used'});
add_mfun([s '/arbitration'], [180, 60, 360, 300], strjoin({
  'function [a_cmd, a_acc_used] = arbitration(a_acc, a_aeb, brake_pedal, accel_pedal, a_brake, a_accel, acc_force)'
  '% Final request = min(ACC limited to the ACC authority, AEB unlimited, driver brake).'
  '% ACC-V-004: ACC deceleration requests limited to >= -5 m/s^2 whatever ACC asks.'
  '% AEB-008: AEB request overrides ACC (minimum). Driver braking takes over via min()'
  '% and does not cancel AEB; the accelerator only acts while AEB is not braking.'
  '% acc_force: test input, ACC output replaced by -9 m/s^2 (simulated ACC fault).'
  'if acc_force > 0.5'
  '  a_acc = -9;'
  'end'
  'a_acc_used = max(a_acc, -5);'
  'a_cmd = min(a_acc_used, a_aeb);'
  'if brake_pedal > 0.5'
  '  a_cmd = min(a_cmd, a_brake);'
  'elseif accel_pedal > 0.5 && a_aeb >= 0'
  '  a_cmd = max(a_cmd, a_accel);'
  'end'
  }, newline));
wire_in(s, {'a_acc', 'a_aeb', 'brake_pedal', 'accel_pedal', 'a_brake', 'a_accel', 'acc_force'}, 'arbitration');
link(s, 'arbitration/1', 'a_cmd/1');  link(s, 'arbitration/2', 'a_acc_used/1');

% Plant (same as v1 / Stage 9)
add_block('simulink/Discontinuities/Saturation', [mdl '/plant_sat'], 'UpperLimit', '3', 'LowerLimit', '-9', ...
          'Position', [1520, 520, 1560, 560]);
add_block('simulink/Math Operations/Sum', [mdl '/lag_sum'], 'Inputs', '+-', 'IconShape', 'rectangular', ...
          'Position', [1600, 515, 1630, 565]);
add_block('simulink/Math Operations/Gain', [mdl '/inv_tau'], 'Gain', '1/0.5', 'Position', [1660, 520, 1700, 560]);
add_dti(mdl, 'Int_a', [1740, 520, 1780, 560], '0', '3', '-9');
add_dti(mdl, 'Int_v', [1820, 520, 1860, 560], 'v_ego0', 'inf', '0');
add_dti(mdl, 'Int_x', [1900, 520, 1940, 560], '0', '', '');
add_dti(mdl, 'Int_xl', [160, 900, 200, 940], 'd0', '', '');
add_block('simulink/Math Operations/Sum', [mdl '/dist'], 'Inputs', '+-', 'IconShape', 'rectangular', ...
          'Position', [230, 890, 260, 950]);

add_block('simulink/Ports & Subsystems/Model', [mdl '/ACC_ECU_v2'], 'ModelName', 'acc_controller_v2', ...
          'SimulationMode', 'Normal', 'Position', [700, 100, 900, 800]);
add_block('simulink/Ports & Subsystems/Model', [mdl '/AEB_ECU'], 'ModelName', 'aeb_controller', ...
          'SimulationMode', 'Normal', 'Position', [700, 880, 900, 1300]);

delays = {'pedal_delay_b', 'pedal_delay_a', 'tor_delay', 'fcw_delay', 'aebb_delay'};
for i = 1:numel(delays)
  add_block('simulink/Discrete/Unit Delay', [mdl '/' delays{i}], 'InitialCondition', '0', ...
            'SampleTime', dt, 'Position', [560, 300 + 60 * i, 590, 330 + 60 * i]);
end
add_block('simulink/Logic and Bit Operations/Compare To Constant', [mdl '/aeb_braking'], ...
          'relop', '<', 'const', '0', 'OutDataTypeStr', 'boolean', 'Position', [1000, 1150, 1050, 1180]);

add_block('simulink/Signal Routing/Mux', [mdl '/log_mux'], 'Inputs', '28', 'Position', [2050, 100, 2055, 1300]);
add_block('simulink/Sinks/To Workspace', [mdl '/aeblog'], 'VariableName', 'aeblog', ...
          'SaveFormat', 'Structure With Time', 'SampleTime', dt, 'MaxDataPoints', 'inf', ...
          'Position', [2100, 685, 2170, 715]);

% --- Wiring ------------------------------------------------------------------------
L = @(a, b) link(mdl, a, b);
L('driver_inputs/1', 'drv_demux/1');
L('lead_speed/1', 'Int_xl/1');
L('Int_xl/1', 'dist/1');  L('Int_x/1', 'dist/2');
L('Int_v/1', 'sensor_and_faults/1');
L('lead_speed/1', 'sensor_and_faults/2');
L('dist/1', 'sensor_and_faults/3');
L('drv_demux/10', 'sensor_and_faults/4');
L('lead_lateral/1', 'sensor_and_faults/5');
L('driver_model/7', 'sensor_and_faults/6');

% ACC (14 inputs, as Stage 9)
L('sensor_and_faults/1', 'ACC_ECU_v2/1');
L('sensor_and_faults/2', 'ACC_ECU_v2/2');
L('sensor_and_faults/3', 'ACC_ECU_v2/3');
L('sensor_and_faults/4', 'ACC_ECU_v2/4');
L('sensor_and_faults/7', 'ACC_ECU_v2/5');
for i = 1:7
  L(sprintf('drv_demux/%d', i), sprintf('ACC_ECU_v2/%d', i + 5));
end
L('driver_model/1', 'pedal_delay_b/1');  L('pedal_delay_b/1', 'ACC_ECU_v2/13');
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

% Driver model: tor fcw aeb_braking brake accel accel_pos indicator
L('ACC_ECU_v2/6', 'tor_delay/1');     L('tor_delay/1', 'driver_model/1');
L('AEB_ECU/3', 'fcw_delay/1');        L('fcw_delay/1', 'driver_model/2');
L('AEB_ECU/1', 'aeb_braking/1');      L('aeb_braking/1', 'aebb_delay/1');  L('aebb_delay/1', 'driver_model/3');
L('drv_demux/8', 'driver_model/4');
L('drv_demux/9', 'driver_model/5');
L('drv_demux/11', 'driver_model/6');
L('drv_demux/12', 'driver_model/7');

% Arbitration -> plant
L('ACC_ECU_v2/1', 'Brake_Arbitration/1');
L('AEB_ECU/1', 'Brake_Arbitration/2');
L('driver_model/1', 'Brake_Arbitration/3');
L('driver_model/2', 'Brake_Arbitration/4');
L('driver_model/3', 'Brake_Arbitration/5');
L('driver_model/4', 'Brake_Arbitration/6');
L('drv_demux/15', 'Brake_Arbitration/7');
L('Brake_Arbitration/1', 'plant_sat/1');
L('plant_sat/1', 'lag_sum/1');  L('Int_a/1', 'lag_sum/2');
L('lag_sum/1', 'inv_tau/1');    L('inv_tau/1', 'Int_a/1');
L('Int_a/1', 'Int_v/1');        L('Int_v/1', 'Int_x/1');

% log: 1 v_ego 2 v_lead 3 d 4 a_ego 5 a_acc 6 acc_state 7 v_set 8 t_gap 9 target_disp
%      10 tor 11 brake_light 12 acc_fault 13 acc_trans 14 sm02 15 brake_pedal 16 accel_pedal
%      17 a_plant 18 acc_valid 19 aeb_a_req 20 aeb_state 21 fcw 22 failure_warning
%      23 deact_warning 24 aeb_trans 25 ttc 26 a_need 27 in_path 28 a_acc_used
srcs = {'Int_v/1', 'lead_speed/1', 'dist/1', 'Int_a/1', 'ACC_ECU_v2/1', 'ACC_ECU_v2/2', ...
        'ACC_ECU_v2/3', 'ACC_ECU_v2/4', 'ACC_ECU_v2/5', 'ACC_ECU_v2/6', 'ACC_ECU_v2/7', ...
        'ACC_ECU_v2/8', 'ACC_ECU_v2/9', 'ACC_ECU_v2/10', 'driver_model/1', 'driver_model/2', ...
        'Brake_Arbitration/1', 'sensor_and_faults/4', 'AEB_ECU/1', 'AEB_ECU/2', 'AEB_ECU/3', ...
        'AEB_ECU/5', 'AEB_ECU/6', 'AEB_ECU/7', 'AEB_ECU/8', 'AEB_ECU/9', 'sensor_and_faults/6', ...
        'Brake_Arbitration/2'};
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
