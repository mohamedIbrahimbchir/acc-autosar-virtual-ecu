function build_acc_models
% BUILD_ACC_MODELS  Build the Stage 4 Simulink models by script.
%
%   simulink/acc_controller.slx    ACC virtual ECU (reusable, referenced model)
%     In : 1 v_ego, 2 v_lead, 3 distance, 4 v_set, 5 t_gap
%     Out: 1 a_cmd (m/s^2), 2 status (0=SPEED, 1=FOLLOW, 2=CRITICAL)
%     d_des = 5 + t_gap*v_ego
%     a_v   = 0.4*(v_set - v_ego)
%     a_d   = 0.2*(d - d_des) + 0.6*(v_lead - v_ego)
%     lead detected if d < 150 m -> a = min(a_v, a_d), else a = a_v
%     CRITICAL if d < 0.5*d_des  -> a = -6
%     a_cmd = sat(a, -6, 2.5)
%
%   simulink/acc_test_harness.slx  acc_controller + ego plant + lead profile
%     Plant (same as acc_bridge): a_dot = (sat(a_cmd) - a)/0.5, a in [-6, 2.5], v >= 0
%     Distance = x_lead - x_ego (bumper to bumper, x_lead(0) = d0)
%     Parameters (base workspace / SimulationInput):
%       v_set, t_gap, v_ego0, d0, lead_profile = [t v_lead] (interpolated)
%     Logs acc_log (StructureWithTime): [v_ego v_lead distance a_ego a_cmd status]
%
%   simulink/acc_ros_closed_loop.slx  acc_controller (unchanged) between ROS 2 topics
%     Subscribe (std_msgs/Float64, 0.02 s, last value held):
%       /vehicle/ego_speed, /vehicle/lead_speed, /vehicle/distance
%     Publish (std_msgs/Float64): /acc/command, /acc/status
%     Until each of the 3 topics has received at least one message:
%       a_cmd = 0 and status = -1 (WAITING)
%     Scenario time t_scn = /vehicle/sim_time (Webots time, published by acc_bridge;
%       0 until received), so profiles do not drift if Webots runs slower than real time.
%     v_set_profile, t_gap_profile: base workspace [t v] matrices, piecewise
%       constant (value held from each breakpoint), looked up at t_scn.
%       InitFcn defaults: v_set 25 m/s, t_gap 1.8 s.
%     end_detect: stops the simulation 5 s after /vehicle/ego_speed goes silent
%       (Webots finished), so sim() returns without waiting for the stop time.
%     Pacing 1x real time, stop time 70 s (override with sim(..., 'StopTime', ...)),
%     key signals logged to the Simulation Data Inspector
%
% Usage:  matlab -batch "cd simulink; build_acc_models"

here = fileparts(mfilename('fullpath'));
addpath(here);
build_controller(here);
build_harness(here);
build_closed_loop(here);
fprintf('build_acc_models: done\n');
end

% =========================================================================
function build_controller(folder)
mdl = 'acc_controller';
new_model(mdl, folder);
set_fixed_step(mdl);

% --- Inports (explicit sample time so the referenced model is 0.02 s) ----
names = {'v_ego', 'v_lead', 'distance', 'v_set', 't_gap'};
ys    = [40, 140, 240, 340, 420];
for i = 1:numel(names)
  add_block('simulink/Sources/In1', [mdl '/' names{i}], ...
            'Position', [30, ys(i), 60, ys(i)+14], 'SampleTime', '0.02');
end

% --- d_des = d_min + t_gap*v_ego ------------------------------------------
add_block('simulink/Math Operations/Product', [mdl '/tgap_x_v'], ...
          'Position', [160, 400, 190, 430]);
add_block('simulink/Sources/Constant', [mdl '/d_min'], ...
          'Value', '5', 'Position', [160, 460, 190, 480], 'SampleTime', '-1');
add_block('simulink/Math Operations/Sum', [mdl '/Sum_ddes'], ...
          'Inputs', '++', 'IconShape', 'rectangular', 'Position', [250, 415, 280, 465]);

% --- Speed law a_v = Kv*(v_set - v_ego) ------------------------------------
add_block('simulink/Math Operations/Sum', [mdl '/Sum_ev'], ...
          'Inputs', '+-', 'IconShape', 'rectangular', 'Position', [250, 30, 280, 70]);
add_block('simulink/Math Operations/Gain', [mdl '/Kv'], ...
          'Gain', '0.4', 'Position', [330, 35, 370, 65]);

% --- Follow law a_d = Kd*(d - d_des) + Kr*(v_lead - v_ego) -----------------
add_block('simulink/Math Operations/Sum', [mdl '/Sum_er'], ...
          'Inputs', '+-', 'IconShape', 'rectangular', 'Position', [250, 130, 280, 170]);
add_block('simulink/Math Operations/Gain', [mdl '/Kr'], ...
          'Gain', '0.6', 'Position', [330, 135, 370, 165]);
add_block('simulink/Math Operations/Sum', [mdl '/Sum_ed'], ...
          'Inputs', '+-', 'IconShape', 'rectangular', 'Position', [380, 230, 410, 270]);
add_block('simulink/Math Operations/Gain', [mdl '/Kd'], ...
          'Gain', '0.2', 'Position', [450, 235, 490, 265]);
add_block('simulink/Math Operations/Sum', [mdl '/Sum_ad'], ...
          'Inputs', '++', 'IconShape', 'rectangular', 'Position', [540, 140, 570, 260]);

% --- min(a_v, a_d) -------------------------------------------------------
add_block('simulink/Math Operations/MinMax', [mdl '/Min'], ...
          'Function', 'min', 'Inputs', '2', 'Position', [620, 40, 660, 200]);

% --- Mode selection (MATLAB Function) ------------------------------------
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/mode_select'], ...
          'Position', [720, 30, 860, 330]);
set_mfunction_script(mdl, [mdl '/mode_select'], mode_select_code());

% --- Saturation + outputs -------------------------------------------------
add_block('simulink/Discontinuities/Saturation', [mdl '/Sat'], ...
          'UpperLimit', '2.5', 'LowerLimit', '-6', 'Position', [920, 75, 960, 115]);
add_block('simulink/Sinks/Out1', [mdl '/a_cmd'],  'Position', [1020, 88, 1050, 102]);
add_block('simulink/Sinks/Out1', [mdl '/status'], 'Position', [1020, 238, 1050, 252]);

% --- Wiring --------------------------------------------------------------
L = @(a, b, nm) link(mdl, a, b, nm);
L('t_gap/1',    'tgap_x_v/1', '');
L('v_ego/1',    'tgap_x_v/2', 'v_ego');
L('tgap_x_v/1', 'Sum_ddes/1', '');
L('d_min/1',    'Sum_ddes/2', '');
L('Sum_ddes/1', 'Sum_ed/2',   'd_des');
L('Sum_ddes/1', 'mode_select/4', '');

L('v_set/1',  'Sum_ev/1', 'v_set');
L('v_ego/1',  'Sum_ev/2', '');
L('Sum_ev/1', 'Kv/1', '');
L('Kv/1',     'Min/1', 'a_v');
L('Kv/1',     'mode_select/1', '');

L('v_lead/1',   'Sum_er/1', 'v_lead');
L('v_ego/1',    'Sum_er/2', '');
L('Sum_er/1',   'Kr/1', '');
L('Kr/1',       'Sum_ad/1', '');
L('distance/1', 'Sum_ed/1', 'distance');
L('distance/1', 'mode_select/3', '');
L('Sum_ed/1',   'Kd/1', '');
L('Kd/1',       'Sum_ad/2', '');
L('Sum_ad/1',   'Min/2', 'a_d');

L('Min/1',           'mode_select/2', 'a_min');
L('mode_select/1',   'Sat/1', 'a_sel');
L('Sat/1',           'a_cmd/1', 'a_cmd');
L('mode_select/2',   'status/1', 'status');

save_system(mdl, fullfile(folder, [mdl '.slx']));
close_system(mdl);
fprintf('build_acc_models: saved %s.slx\n', mdl);
end

% =========================================================================
function build_harness(folder)
mdl = 'acc_test_harness';
new_model(mdl, folder);
set_fixed_step(mdl);

% --- Sources -------------------------------------------------------------
add_block('simulink/Sources/Constant', [mdl '/v_set'], ...
          'Value', 'v_set', 'Position', [260, 220, 320, 240]);
add_block('simulink/Sources/Constant', [mdl '/t_gap'], ...
          'Value', 't_gap', 'Position', [260, 270, 320, 290]);
add_block('simulink/Sources/From Workspace', [mdl '/lead_profile'], ...
          'VariableName', 'lead_profile', 'SampleTime', '0.02', 'Interpolate', 'on', ...
          'OutputAfterFinalValue', 'Holding final value', 'Position', [30, 370, 120, 400]);

% --- ACC ECU (referenced model) -------------------------------------------
add_block('simulink/Ports & Subsystems/Model', [mdl '/ACC_ECU'], ...
          'ModelName', 'acc_controller', 'SimulationMode', 'Normal', ...
          'Position', [420, 60, 580, 300]);

% --- Ego plant: a_dot = (sat(a_cmd) - a)/tau, v >= 0 ----------------------
add_block('simulink/Discontinuities/Saturation', [mdl '/a_cmd_sat'], ...
          'UpperLimit', '2.5', 'LowerLimit', '-6', 'Position', [660, 75, 700, 105]);
add_block('simulink/Math Operations/Sum', [mdl '/Sum_lag'], ...
          'Inputs', '+-', 'IconShape', 'rectangular', 'Position', [750, 70, 780, 110]);
add_block('simulink/Math Operations/Gain', [mdl '/inv_tau'], ...
          'Gain', '1/0.5', 'Position', [820, 75, 860, 105]);
add_dti(mdl, 'Int_a', [910, 70, 950, 110], '0',      '2.5', '-6');
add_dti(mdl, 'Int_v', [1010, 70, 1050, 110], 'v_ego0', 'inf', '0');
add_dti(mdl, 'Int_x', [1110, 70, 1150, 110], '0',      '',    '');

% --- Lead: x_lead = d0 + integral(v_lead) ---------------------------------
add_dti(mdl, 'Int_xl', [180, 365, 220, 405], 'd0', '', '');
add_block('simulink/Math Operations/Sum', [mdl '/Sum_dist'], ...
          'Inputs', '+-', 'IconShape', 'rectangular', 'Position', [300, 360, 330, 420]);

% --- Logging -------------------------------------------------------------
add_block('simulink/Signal Routing/Mux', [mdl '/Mux'], ...
          'Inputs', '6', 'Position', [1250, 160, 1255, 400]);
add_block('simulink/Sinks/To Workspace', [mdl '/acc_log'], ...
          'VariableName', 'acc_log', 'SaveFormat', 'Structure With Time', ...
          'SampleTime', '0.02', 'MaxDataPoints', 'inf', 'Position', [1310, 265, 1380, 295]);

% --- Wiring --------------------------------------------------------------
L = @(a, b, nm) link(mdl, a, b, nm);
L('Int_v/1',        'ACC_ECU/1', 'v_ego');
L('lead_profile/1', 'ACC_ECU/2', 'v_lead');
L('Sum_dist/1',     'ACC_ECU/3', 'distance');
L('v_set/1',        'ACC_ECU/4', '');
L('t_gap/1',        'ACC_ECU/5', '');

L('ACC_ECU/1',  'a_cmd_sat/1', 'a_cmd');
L('a_cmd_sat/1','Sum_lag/1', '');
L('Sum_lag/1',  'inv_tau/1', '');
L('inv_tau/1',  'Int_a/1', '');
L('Int_a/1',    'Int_v/1', 'a_ego');
L('Int_a/1',    'Sum_lag/2', '');
L('Int_v/1',    'Int_x/1', '');
L('Int_x/1',    'Sum_dist/2', 'x_ego');

L('lead_profile/1', 'Int_xl/1', '');
L('Int_xl/1',       'Sum_dist/1', 'x_lead');

L('Int_v/1',        'Mux/1', '');
L('lead_profile/1', 'Mux/2', '');
L('Sum_dist/1',     'Mux/3', '');
L('Int_a/1',        'Mux/4', '');
L('ACC_ECU/1',      'Mux/5', '');
L('ACC_ECU/2',      'Mux/6', 'status');
L('Mux/1',          'acc_log/1', '');

save_system(mdl, fullfile(folder, [mdl '.slx']));
close_system(mdl);
fprintf('build_acc_models: saved %s.slx\n', mdl);
end

% =========================================================================
function build_closed_loop(folder)
mdl = 'acc_ros_closed_loop';
new_model(mdl, folder);
set_fixed_step(mdl);
set_param(mdl, 'StopTime', '70', 'EnablePacing', 'on', 'PacingRate', '1', ...
          'SignalLogging', 'on');
set_param(mdl, 'InitFcn', sprintf([ ...
  '%% Defaults, only if not already set in the base workspace\n' ...
  'if ~exist(''v_set_profile'', ''var''), v_set_profile = [0 25; 1 25]; end\n' ...
  'if ~exist(''t_gap_profile'', ''var''), t_gap_profile = [0 1.8; 1 1.8]; end\n']));

% --- ROS 2 subscribers + "received at least once" latches ---------------
topics = {'/vehicle/ego_speed', '/vehicle/lead_speed', '/vehicle/distance'};
names  = {'ego_speed', 'lead_speed', 'distance'};
for r = 1:3
  y = 40 + 130*(r-1);
  sub = [mdl '/Sub_' names{r}];
  add_block('ros2lib/Subscribe', sub, 'Position', [40, y, 190, y+60]);
  set_ros_block(sub, topics{r}, true);
  add_block('simulink/Signal Routing/Bus Selector', [mdl '/Sel_' names{r}], ...
            'OutputSignals', 'data', 'Position', [250, y+30, 255, y+60]);
  add_block('simulink/Logic and Bit Operations/Logical Operator', [mdl '/Seen_' names{r}], ...
            'Operator', 'OR', 'Inputs', '2', 'Position', [250, y-15, 280, y+15]);
  add_block('simulink/Discrete/Unit Delay', [mdl '/Mem_' names{r}], ...
            'InitialCondition', '0', 'SampleTime', '0.02', 'Position', [320, y-15, 350, y+15], ...
            'Orientation', 'left');
end
add_block('simulink/Logic and Bit Operations/Logical Operator', [mdl '/All_seen'], ...
          'Operator', 'AND', 'Inputs', '3', 'Position', [300, 420, 330, 480]);

% --- Scenario time (Webots) + set-point / time-gap profiles --------------
add_block('ros2lib/Subscribe', [mdl '/Sub_sim_time'], 'Position', [40, 560, 190, 620]);
set_ros_block([mdl '/Sub_sim_time'], '/vehicle/sim_time', true);
add_block('simulink/Signal Routing/Bus Selector', [mdl '/Sel_sim_time'], ...
          'OutputSignals', 'data', 'Position', [250, 590, 255, 620]);
add_profile_lut(mdl, 'v_set_lut', 'v_set_profile', [380, 290, 450, 320]);
add_profile_lut(mdl, 't_gap_lut', 't_gap_profile', [380, 340, 450, 370]);

% --- End of run: stop 1 s after Webots goes silent -------------------------
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/end_detect'], ...
          'Position', [740, 420, 860, 480]);
set_mfunction_script(mdl, [mdl '/end_detect'], end_detect_code());
add_block('simulink/Sinks/Stop Simulation', [mdl '/Stop'], ...
          'Position', [900, 435, 930, 465]);

% --- ACC ECU (unchanged referenced model) ---------------------------------
add_block('simulink/Ports & Subsystems/Model', [mdl '/ACC_ECU'], ...
          'ModelName', 'acc_controller', 'SimulationMode', 'Normal', ...
          'Position', [520, 60, 680, 380]);

% --- Gate: a_cmd = 0 / status = -1 until all topics seen -----------------
add_block('simulink/Sources/Constant', [mdl '/zero_cmd'], ...
          'Value', '0', 'Position', [740, 150, 770, 170]);
add_block('simulink/Sources/Constant', [mdl '/waiting_status'], ...
          'Value', '-1', 'Position', [740, 330, 770, 350]);
add_block('simulink/Signal Routing/Switch', [mdl '/Gate_cmd'], ...
          'Criteria', 'u2 ~= 0', 'Position', [820, 80, 860, 160]);
add_block('simulink/Signal Routing/Switch', [mdl '/Gate_status'], ...
          'Criteria', 'u2 ~= 0', 'Position', [820, 260, 860, 340]);

% --- ROS 2 publishers -----------------------------------------------------
pubs = {'command', '/acc/command', 80; 'status', '/acc/status', 260};
for r = 1:2
  y = pubs{r, 3};
  blank = [mdl '/Blank_' pubs{r, 1}];
  add_block('ros2lib/Blank Message', blank, 'Position', [900, y+70, 1000, y+100]);
  set_ros_block(blank, '', false);
  add_block('simulink/Signal Routing/Bus Assignment', [mdl '/Assign_' pubs{r, 1}], ...
            'AssignedSignals', 'data', 'Position', [1050, y, 1060, y+90]);
  pub = [mdl '/Pub_' pubs{r, 1}];
  add_block('ros2lib/Publish', pub, 'Position', [1110, y+25, 1250, y+65]);
  set_ros_block(pub, pubs{r, 2}, false);
end

% --- Wiring --------------------------------------------------------------
L = @(a, b, nm) link(mdl, a, b, nm);
for r = 1:3
  n = names{r};
  L(['Sub_' n '/1'],  ['Seen_' n '/1'], '');
  L(['Sub_' n '/2'],  ['Sel_' n '/1'], '');
  L(['Seen_' n '/1'], ['Mem_' n '/1'], '');
  L(['Mem_' n '/1'],  ['Seen_' n '/2'], '');
  L(['Seen_' n '/1'], ['All_seen/' num2str(r)], '');
end
% (Bus Selector outputs keep the element name "data"; they cannot be relabelled)
L('Sel_ego_speed/1',  'ACC_ECU/1', '');
L('Sel_lead_speed/1', 'ACC_ECU/2', '');
L('Sel_distance/1',   'ACC_ECU/3', '');
L('Sub_sim_time/2',   'Sel_sim_time/1', '');
L('Sel_sim_time/1',   'v_set_lut/1', '');
L('Sel_sim_time/1',   't_gap_lut/1', '');
L('v_set_lut/1',      'ACC_ECU/4', 'v_set');
L('t_gap_lut/1',      'ACC_ECU/5', 't_gap');

L('All_seen/1',       'end_detect/1', '');
L('Sub_ego_speed/1',  'end_detect/2', '');
L('end_detect/1',     'Stop/1', '');

L('ACC_ECU/1',      'Gate_cmd/1', 'a_cmd_ecu');
L('All_seen/1',     'Gate_cmd/2', 'ready');
L('zero_cmd/1',     'Gate_cmd/3', '');
L('ACC_ECU/2',      'Gate_status/1', 'status_ecu');
L('All_seen/1',     'Gate_status/2', '');
L('waiting_status/1', 'Gate_status/3', '');

L('Blank_command/1', 'Assign_command/1', '');
L('Gate_cmd/1',      'Assign_command/2', 'a_cmd');
L('Assign_command/1','Pub_command/1', '');
L('Blank_status/1',  'Assign_status/1', '');
L('Gate_status/1',   'Assign_status/2', 'status');
L('Assign_status/1', 'Pub_status/1', '');

% --- Signal logging (Simulation Data Inspector) --------------------------
log_port(mdl, 'Sel_ego_speed',  1, 'v_ego');
log_port(mdl, 'Sel_lead_speed', 1, 'v_lead');
log_port(mdl, 'Sel_distance',   1, 'distance');
log_port(mdl, 'All_seen',       1, 'ready');
log_port(mdl, 'Gate_cmd',       1, 'a_cmd');
log_port(mdl, 'Gate_status',    1, 'status');
log_port(mdl, 'Sel_sim_time',   1, 't_scn');
log_port(mdl, 'v_set_lut',      1, 'v_set');
log_port(mdl, 't_gap_lut',      1, 't_gap');

save_system(mdl, fullfile(folder, [mdl '.slx']));
close_system(mdl);
fprintf('build_acc_models: saved %s.slx\n', mdl);
end

function set_ros_block(blk, topic, is_sub)
% Configure a ROS 2 Subscribe / Publish / Blank Message block for
% std_msgs/Float64. Mask parameter names are looked up, not assumed.
dp = get_param(blk, 'DialogParameters');
if ~isempty(topic)
  src = pick_enum(dp, 'topicSource', 'own');   % 'Specify your own'
  set_param(blk, 'topicSource', src);
  set_param(blk, 'topic', topic);
end
% Blank Message uses entityType, Publish/Subscribe use messageType: set all present
type_params = intersect({'messageType', 'entityType'}, fieldnames(dp));
if isempty(type_params)
  error('build_acc_models: no message type parameter on %s', blk);
end
for i = 1:numel(type_params)
  set_param(blk, type_params{i}, 'std_msgs/Float64');
end
% Subscribe: 'sampleTime', Blank Message: 'SampleTime'; Publish has none
if is_sub || isempty(topic)
  set_param(blk, first_field(dp, {'sampleTime', 'SampleTime'}), '0.02');
end
end

function v = pick_enum(dp, param, pattern)
if ~isfield(dp, param)
  error('build_acc_models: block has no parameter %s', param);
end
opts = dp.(param).Enum;
k = find(contains(lower(opts), pattern), 1);
if isempty(k)
  error('build_acc_models: no option matching "%s" in %s', pattern, param);
end
v = opts{k};
end

function f = first_field(dp, candidates)
for i = 1:numel(candidates)
  if isfield(dp, candidates{i})
    f = candidates{i};
    return;
  end
end
error('build_acc_models: none of {%s} is a block parameter', strjoin(candidates, ', '));
end

function add_profile_lut(mdl, name, var, pos)
% Piecewise-constant [t v] profile: value held from each breakpoint, last value after the end.
add_block('simulink/Lookup Tables/1-D Lookup Table', [mdl '/' name], ...
          'BreakpointsForDimension1', [var '(:,1)'], 'Table', [var '(:,2)'], ...
          'InterpMethod', 'Flat', 'ExtrapMethod', 'Clip', 'UseLastTableValue', 'on', ...
          'Position', pos);
end

function code = end_detect_code()
code = strjoin({
  'function stop = end_detect(ready, is_new)'
  '% Stop once the run has started (ready) and /vehicle/ego_speed has been'
  '% silent for more than 5 s (250 steps of 0.02 s): Webots has finished.'
  '% (1 s was too short: a pacing catch-up burst could trip it mid-run.)'
  'persistent silent'
  'if isempty(silent)'
  '  silent = 0;'
  'end'
  'if is_new'
  '  silent = 0;'
  'else'
  '  silent = silent + 1;'
  'end'
  'stop = ready && silent > 250;'
  }, newline);
end

function log_port(mdl, blk, port, name)
ph = get_param([mdl '/' blk], 'PortHandles');
set_param(ph.Outport(port), 'DataLogging', 'on', ...
          'DataLoggingNameMode', 'Custom', 'DataLoggingName', name);
end

% =========================================================================
function code = mode_select_code()
code = strjoin({
  'function [a_sel, status] = mode_select(a_v, a_min, d, d_des)'
  '% ACC mode selection: 0 = SPEED, 1 = FOLLOW, 2 = CRITICAL'
  '%   a_v   : speed-law acceleration'
  '%   a_min : min(a_v, a_d)'
  'D_DETECT   = 150;  % m, lead detected if d < D_DETECT'
  'CRIT_RATIO = 0.5;  % CRITICAL if d < CRIT_RATIO*d_des'
  'A_CRIT     = -6;   % m/s^2, braking in CRITICAL'
  ''
  'if d < CRIT_RATIO*d_des'
  '  a_sel  = A_CRIT;'
  '  status = 2;'
  'elseif d < D_DETECT'
  '  a_sel = a_min;'
  '  if a_min < a_v'
  '    status = 1;'
  '  else'
  '    status = 0;'
  '  end'
  'else'
  '  a_sel  = a_v;'
  '  status = 0;'
  'end'
  }, newline);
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

function set_fixed_step(mdl)
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
          'FixedStep', '0.02', 'StopTime', '60');
end

function set_mfunction_script(mdl, blk, code)
chart = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', blk);
if isempty(chart)
  error('build_acc_models: MATLAB Function block %s not found in %s', blk, mdl);
end
chart.Script = code;
end

function add_dti(mdl, name, pos, ic, upper, lower)
% Forward Euler discrete-time integrator, 0.02 s, optional output limits.
p = {'IntegratorMethod', 'Integration: Forward Euler', 'gainval', '1.0', ...
     'InitialCondition', ic, 'SampleTime', '0.02', 'Position', pos};
if ~isempty(upper)
  p = [p, {'LimitOutput', 'on', 'UpperSaturationLimit', upper, 'LowerSaturationLimit', lower}];
end
add_block('simulink/Discrete/Discrete-Time Integrator', [mdl '/' name], p{:});
end

function link(mdl, src, dst, name)
h = add_line(mdl, src, dst, 'autorouting', 'smart');
if ~isempty(name)
  set_param(h, 'Name', name);
end
end
