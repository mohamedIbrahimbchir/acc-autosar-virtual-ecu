function build_vehicle()
% BUILD_VEHICLE  Build simulink/vehicle_model.slx (Stage 11a), referenced model, 0.02 s.
%
%   In : 1 a_acc  2 a_aeb  3 brake_pedal  4 accel_pedal  5 a_brake (driver brake demand)
%        6 a_accel (driver acceleration demand)  7 acc_force (test: ACC output -> -9)
%        8 slope (rad, positive uphill)
%   Out: 1 v (m/s)  2 x (m)  3 a (achieved acceleration, m/s^2)  4 a_cmd (arbitrated
%        request)  5 a_acc_used (ACC request after the ESC limit)
%
%   ESC_Brake_Arbitration : esc_arbitration.m (ACC >= -5 m/s^2, AEB unlimited, driver),
%                           then force request F = m*a_cmd + estimated road load,
%                           split into traction and brake force (ACC-V-002, ACC-V-004)
%   Powertrain            : F_tr = min(F_req, F_MAX, P_MAX / max(v, V_PWR_MIN)), first-order lag
%   Brake_System          : dead time T_DEAD_BR, first-order lag TAU_BR, F_br <= m * A_BR_MAX
%   Longitudinal_Dynamics : m dv/dt = F_tr - F_br - 1/2 rho CdA v^2 - Crr m g cos(th) - m g sin(th),
%                           v >= 0 (no rolling backwards, brakes hold the car)
%   Parameters: vehicle_params.m (sources in docs/vehicle_model.md, ACC-V-003).
%   Workspace: v_ego0 (initial speed), veh_est_aero / veh_est_roll (road-load estimate
%   factors of the ESC, default 1 = exact).
%
% Usage:  matlab -batch "cd simulink; build_vehicle"

here = fileparts(mfilename('fullpath'));
addpath(here);
V = vehicle_params();
dt = num2str(V.DT);
mdl = 'vehicle_model';
slb_reset_model(mdl, here);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', dt, 'StopTime', '60');
% v and x come from integrators (no direct feedthrough): let Simulink analyse the
% feedthrough per output port, otherwise the referenced model closes an algebraic loop
% through the sensor and the controllers.
set_param(mdl, 'ModelReferenceMinAlgLoopOccurrences', 'on');
set_param(mdl, 'InitFcn', sprintf([ ...
  '%% Defaults, only if not set in the base workspace\n' ...
  'if ~exist(''v_ego0'', ''var''), v_ego0 = 25; end\n' ...
  'if ~exist(''veh_est_aero'', ''var''), veh_est_aero = 1; end\n' ...
  'if ~exist(''veh_est_roll'', ''var''), veh_est_roll = 1; end\n']));

ins = {'a_acc', 'a_aeb', 'brake_pedal', 'accel_pedal', 'a_brake', 'a_accel', 'acc_force', 'slope'};
outs = {'v', 'x', 'a', 'a_cmd', 'a_acc_used'};
slb_add_ports(mdl, ins, outs, dt);
for i = 1:numel(outs)
  set_param([mdl '/' outs{i}], 'Position', [1500, 40 + 60 * (i - 1), 1530, 54 + 60 * (i - 1)]);
end

% --- ESC: arbitration + force request ----------------------------------------------
s = slb_new_subsystem(mdl, 'ESC_Brake_Arbitration', [200, 30, 400, 420], ...
  [ins, {'v'}], {'F_tr_req', 'F_br_req', 'a_cmd', 'a_acc_used'});
slb_add_mfun([s '/arbitration'], [180, 60, 360, 400], strjoin({
  'function [a_cmd, a_acc_used] = arbitration(a_acc, a_aeb, brake_pedal, accel_pedal, a_brake, a_accel, acc_force)'
  '% ACC-V-004 / AEB-008 arbitration (esc_arbitration.m, shared with the KINEMATIC plant)'
  '[a_cmd, a_acc_used] = esc_arbitration(a_acc, a_aeb, brake_pedal, accel_pedal, a_brake, a_accel, acc_force);'
  }, newline));
slb_add_mfun([s '/force_request'], [460, 60, 640, 260], strjoin({
  'function [F_tr, F_br] = force_request(a_cmd, v, slope, veh_est_aero, veh_est_roll)'
  '% Force request = m * a_cmd + estimated road load (feed-forward), split into a traction'
  '% force and a brake force (ACC-V-002). The estimate factors model the estimate error.'
  'V = vehicle_params();'
  'F_road = veh_est_aero * 0.5 * V.RHO * V.CDA * v^2 + veh_est_roll * V.CRR * V.M * V.G * cos(slope) ...'
  '         + V.M * V.G * sin(slope);'
  'F_des = V.M * a_cmd + F_road;'
  'F_tr = max(F_des, 0);'
  'F_br = min(max(-F_des, 0), V.M * V.A_BR_MAX);'
  }, newline), {'veh_est_aero', 'veh_est_roll'});
for i = 1:7
  slb_link(s, [ins{i} '/1'], sprintf('arbitration/%d', i));
end
slb_link(s, 'arbitration/1', 'force_request/1');
slb_link(s, 'v/1', 'force_request/2');
slb_link(s, 'slope/1', 'force_request/3');
slb_link(s, 'force_request/1', 'F_tr_req/1');
slb_link(s, 'force_request/2', 'F_br_req/1');
slb_link(s, 'arbitration/1', 'a_cmd/1');
slb_link(s, 'arbitration/2', 'a_acc_used/1');

% --- Powertrain: force / power limit + first-order lag --------------------------------
s = slb_new_subsystem(mdl, 'Powertrain', [520, 40, 700, 140], {'F_req', 'v'}, {'F_tr'});
slb_add_mfun([s '/limit'], [180, 40, 340, 140], strjoin({
  'function F = limit(F_req, v)'
  '% F = min(F_req, F_MAX, P_MAX / max(v, V_PWR_MIN))'
  'V = vehicle_params();'
  'F = min([F_req, V.F_MAX, V.P_MAX / max(v, V.V_PWR_MIN)]);'
  }, newline));
slb_add_mfun([s '/lag'], [420, 40, 580, 140], strjoin({
  'function y = lag(u)'
  '% First-order lag TAU_PT, y(k) = p y(k-1) + (1 - p) u(k), p = exp(-DT / TAU_PT).'
  '% Equilibrium start: the state starts at the first requested force. For a vehicle'
  '% cruising at v_ego0 this is the steady road-load force, so the model does not lose'
  '% speed in the first instants (Stage 11a fix, R_10 / P5).'
  'persistent y_prev'
  'V = vehicle_params();'
  'if isempty(y_prev)'
  '  y_prev = u;'
  'end'
  'p = exp(-V.DT / V.TAU_PT);'
  'y = p * y_prev + (1 - p) * u;'
  'y_prev = y;'
  }, newline));
slb_link(s, 'F_req/1', 'limit/1');  slb_link(s, 'v/1', 'limit/2');
slb_link(s, 'limit/1', 'lag/1');    slb_link(s, 'lag/1', 'F_tr/1');

% --- Brake system: dead time + first-order lag -------------------------------------------
s = slb_new_subsystem(mdl, 'Brake_System', [520, 200, 700, 280], {'F_req'}, {'F_br'});
add_block('simulink/Discrete/Delay', [s '/dead_time'], 'DelayLength', num2str(round(V.T_DEAD_BR / V.DT)), ...
          'InitialCondition', '0', 'SampleTime', dt, 'Position', [150, 40, 200, 80]);
add_block('simulink/Discontinuities/Saturation', [s '/max_force'], 'UpperLimit', num2str(V.M * V.A_BR_MAX), ...
          'LowerLimit', '0', 'Position', [260, 40, 300, 80]);
add_block('simulink/Discrete/Transfer Fcn First Order', [s '/lag'], ...
          'PoleZ', sprintf('exp(-%g / %g)', V.DT, V.TAU_BR), 'ICPrevOutput', '0', ...
          'Position', [360, 35, 440, 85]);
slb_link(s, 'F_req/1', 'dead_time/1');
slb_link(s, 'dead_time/1', 'max_force/1');
slb_link(s, 'max_force/1', 'lag/1');
slb_link(s, 'lag/1', 'F_br/1');

% --- Longitudinal dynamics ----------------------------------------------------------------
s = slb_new_subsystem(mdl, 'Longitudinal_Dynamics', [820, 40, 1020, 300], {'F_tr', 'F_br', 'slope'}, {'v', 'x', 'a'});
slb_add_mfun([s '/net_accel'], [180, 40, 340, 160], strjoin({
  'function a = net_accel(F_tr, F_br, slope, v)'
  '% m dv/dt = F_tr - F_br - aero - rolling - grade; no rolling backwards at standstill'
  'V = vehicle_params();'
  'F_aero = 0.5 * V.RHO * V.CDA * v^2;'
  'F_roll = V.CRR * V.M * V.G * cos(slope);'
  'F_grade = V.M * V.G * sin(slope);'
  'a = (F_tr - F_br - F_aero - F_roll - F_grade) / V.M;'
  'if v <= 1e-6 && a < 0'
  '  a = 0;'
  'end'
  }, newline));
slb_add_dti(s, 'Int_v', [420, 60, 460, 100], 'v_ego0', 'inf', '0', dt);
slb_add_dti(s, 'Int_x', [520, 60, 560, 100], '0', '', '', dt);
slb_link(s, 'F_tr/1', 'net_accel/1');
slb_link(s, 'F_br/1', 'net_accel/2');
slb_link(s, 'slope/1', 'net_accel/3');
slb_link(s, 'Int_v/1', 'net_accel/4');
slb_link(s, 'net_accel/1', 'Int_v/1');
slb_link(s, 'Int_v/1', 'Int_x/1');
slb_link(s, 'Int_v/1', 'v/1');
slb_link(s, 'Int_x/1', 'x/1');
slb_link(s, 'net_accel/1', 'a/1');

% --- Root wiring -------------------------------------------------------------------------
L = @(a, b) slb_link(mdl, a, b);
for i = 1:numel(ins)
  L([ins{i} '/1'], sprintf('ESC_Brake_Arbitration/%d', i));
end
L('Longitudinal_Dynamics/1', 'ESC_Brake_Arbitration/9');
L('ESC_Brake_Arbitration/1', 'Powertrain/1');
L('Longitudinal_Dynamics/1', 'Powertrain/2');
L('ESC_Brake_Arbitration/2', 'Brake_System/1');
L('Powertrain/1', 'Longitudinal_Dynamics/1');
L('Brake_System/1', 'Longitudinal_Dynamics/2');
L('slope/1', 'Longitudinal_Dynamics/3');
L('Longitudinal_Dynamics/1', 'v/1');
L('Longitudinal_Dynamics/2', 'x/1');
L('Longitudinal_Dynamics/3', 'a/1');
L('ESC_Brake_Arbitration/3', 'a_cmd/1');
L('ESC_Brake_Arbitration/4', 'a_acc_used/1');

save_system(mdl, fullfile(here, [mdl '.slx']));
fprintf('build_vehicle: saved %s.slx\n', mdl);
slb_link_from_map(here, vehicle_trace_map());
end
