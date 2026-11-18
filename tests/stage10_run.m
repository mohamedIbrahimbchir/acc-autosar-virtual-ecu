function stage10_run(ids, out_sub)
% STAGE10_RUN  MIL tests of FCW / AEB (aeb_controller) with ACC v2 (acc_aeb_harness).
%   1. Unit tests: aeb_threat, aeb_input_check, aeb_deactivation, chart FCW time
%   2. UN R152 car-to-car points (M1, §5.2.1.4 table, §6.4 / §6.5): ACC off, driver
%      passive, stationary target 10..60 km/h and moving target 20 km/h
%   3. Stage 9 scenarios with AEB present (S1-S7, T1-T7), S7 per AEB-010
%   4. False activation (target leaves the lane, adjacent-lane car, steady following
%      at 1.0 s), driver interruption (kick-down, indicator), driver braking during
%      AEB, failure warning (AEB-009), deactivation, ACC-V-004 (ACC forced to -9),
%      unanticipated cut-in
%   5. AEB state-machine transition coverage, traceability (3 trace maps)
% Outputs in results/: stage10_<id>.csv/.png, stage10_summary.csv,
%   stage10_unit_tests.csv, figures/stage10_r152.png
%
%   stage10_run            all tests
%   stage10_run({'R_42'})  only the listed scenario ids (unit tests always run)
% Usage:  matlab -batch "addpath('tests'); stage10_run"

%   stage10_run({}, 'stage11a')  all tests, results in results/stage11a/ (regression runs)
% Plant: base variable PLANT_MODEL (1 KINEMATIC, 2 DYNAMIC); DYNAMIC if not set.
if nargin < 1
  ids = {};
end
if nargin < 2
  out_sub = '';
end
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'simulink'), fullfile(root, 'tests'));
res_dir = fullfile(root, 'results', out_sub);
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
set_plant_defaults();
fig_dir = fullfile(res_dir, 'figures');
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end
P = aeb_params();

% --- 1. Unit tests ------------------------------------------------------------
U = unit_tests(P, root);
writetable(struct2table(U), fullfile(res_dir, 'stage10_unit_tests.csv'));
fprintf('\n=== Unit tests ===\n');
for i = 1:numel(U)
  fprintf('%-52s %-4s %s\n', U(i).test, passfail(U(i).pass), U(i).detail);
end

% --- 2.-4. Scenarios ------------------------------------------------------------
S = [r152_scenarios(), regression_scenarios(), aeb_scenarios()];
if ~isempty(ids)
  S = S(ismember({S.id}, ids));
end
mdl = 'acc_aeb_harness';
load_system(mdl);
rows = {};
covered = [];
r152 = zeros(0, 3);
for i = 1:numel(S)
  s = S(i);
  fprintf('\n--- %s: %s ---\n', s.id, s.desc);
  Y = run_sim(mdl, s);
  M = metrics(Y, s, P);
  covered = union(covered, M.aeb_trans);
  rows(end+1, :) = {s.id, s.desc, M.collision, M.impact_kmh, s.e.limit_kmh, M.fcw_first, ...
    M.brake_first, M.fcw_lead, M.min_aeb_req, M.max_decel, strjoin(string(M.aeb_states), ' '), ...
    M.failure_s, M.extra, s.info, M.pass}; %#ok<AGROW>
  if startsWith(s.id, 'R_')
    r152(end+1, :) = [s.v_rel_kmh, M.impact_kmh, s.e.limit_kmh]; %#ok<AGROW>
  end
  save_run(Y, s, M, res_dir);
  fprintf('%s  collision %d (impact %.1f km/h, limit %s), FCW %.2f s before braking, min AEB demand %.1f, %s\n', ...
          passfail(M.pass), M.collision, M.impact_kmh, num2str(s.e.limit_kmh), M.fcw_lead, ...
          M.min_aeb_req, M.extra);
end
close_system(mdl, 0);

R = cell2table(rows, 'VariableNames', {'id', 'description', 'collision', 'impact_kmh', ...
  'impact_limit_kmh', 'fcw_first_s', 'aeb_brake_first_s', 'fcw_before_brake_s', ...
  'min_aeb_demand_mps2', 'max_decel_mps2', 'aeb_states', 'failure_warning_s', 'extra_check', ...
  'informational', 'pass'});
writetable(R, fullfile(res_dir, 'stage10_summary.csv'));

fprintf('\n=== Summary ===\n');
disp(R(:, {'id', 'collision', 'impact_kmh', 'impact_limit_kmh', 'fcw_before_brake_s', ...
           'min_aeb_demand_mps2', 'max_decel_mps2', 'pass'}));
gate = ~R.informational;
fprintf('%d / %d scenarios pass (informational, not counted: %s -> %s)\n', sum(R.pass(gate)), sum(gate), ...
        strjoin(R.id(~gate), ' '), strjoin(arrayfun(@passfail, R.pass(~gate), 'UniformOutput', false), ' '));
missing = setdiff(1:13, covered);
fprintf('AEB transition coverage: %d / 13 (%s)', numel(intersect(1:13, covered)), strjoin(string(covered), ' '));
if isempty(missing)
  fprintf(' -> all transitions covered\n');
else
  fprintf(' -> MISSING: %s\n', strjoin(string(missing), ' '));
end
if ~isempty(r152)
  plot_r152(r152, fig_dir);
end

% --- 5. Traceability ----------------------------------------------------------------
check_traceability(@acc2_trace_map);
check_traceability(@aeb_trace_map);
check_traceability(@vehicle_trace_map);
end

% =========================================================================
% Scenarios
% =========================================================================
function S = r152_scenarios()
% UN R152 §5.2.1.4 (M1), tests §6.4 (stationary) and §6.5 (moving target 20 km/h).
% ACC off, driver passive at constant speed, start at TTC 4.5 s (>= 4 s required).
S = empty_scenarios();
for v = [10 15 20 25 30 35 40 42 45 50 55 60]
  S(end+1) = r152_case(sprintf('R_%d', v), sprintf('R152 stationary target, %d km/h', v), v, 0); %#ok<AGROW>
end
for v = [30 60]
  S(end+1) = r152_case(sprintf('R_M%d', v), sprintf('R152 moving target 20 km/h, subject %d km/h', v), v, 20); %#ok<AGROW>
end
end

function s = r152_case(id, desc, v_kmh, vt_kmh)
v_rel = (v_kmh - vt_kmh) / 3.6;
d0 = 4.5 * v_rel;
T = d0 / v_rel + 4;
G = drv_inputs('grid', T, 15);
e = expect('table', 'yes', 'yes');
e.limit_kmh = r152_limit(v_kmh - vt_kmh);
e.fcw_lead_min = 0.8;
s = scenario(id, desc, T, v_kmh / 3.6, d0, [0 vt_kmh / 3.6; 1 vt_kmh / 3.6], [0 0; 1 0], G, e);
s.v_rel_kmh = v_kmh - vt_kmh;
end

function lim = r152_limit(v_rel_kmh)
% Maximum relative impact speed, M1, stricter of the two mass columns (§5.2.1.4):
% no impact up to 42 km/h (mass in running order), then 15 / 25 / 30 / 35 km/h.
rel = [42 45 50 55 60];
imp = [0 15 25 30 35];
k = find(rel >= v_rel_kmh - 1e-9, 1);
if isempty(k)
  lim = NaN;                     % above the R152 table: mitigation only, no limit
else
  lim = imp(k);
end
end

function S = regression_scenarios()
% Stage 9 scenarios, ACC v2 + AEB. Expected: no AEB braking where ACC alone copes.
S9 = stage9_scenarios();
S = empty_scenarios();
for i = 1:numel(S9)
  s9 = S9(i);
  G = drv_inputs('pad', s9.drv, 15);
  switch s9.id
    case 'S2'
      % Lead brakes at -5 m/s^2 > ACC authority 3.5: under the worst-case lead prediction
      % (lead brakes to a stop) the risk is real, so FCW and AEB partial braking are allowed
      % (SOTIF TC-01, not a false activation under AEB-007). No collision, no full braking.
      e = expect('none', 'any', 'any');  e.extra = 'S2_partial';
    case 'S7'
      e = expect('none', 'no', 'yes');  e.extra = 'AEB-010';
    case 'S6_10'
      e = expect('none', 'no', 'no');   e.extra = 'AEB-011';
    case 'T6'
      e = expect('none', 'any', 'any');
    case 'T7'
      e = expect('none', 'any', 'yes');
    otherwise
      e = expect('none', 'no', 'any');
  end
  desc = strrep(s9.desc, ' (no AEB yet)', ', with AEB');
  s = scenario(s9.id, desc, s9.T, s9.v_ego0, s9.d0, s9.lead_profile, [0 0; 1 0], G, e);
  s.drv_react = s9.drv_react;  s.brake_decel = s9.brake_decel;  s.accel_drv = s9.accel_drv;
  S(end+1) = s; %#ok<AGROW>
end
end

function S = aeb_scenarios()
S = empty_scenarios();
L = @(G, c, a, b, v) drv_inputs('level', G, c, a, b, v);
B = @(G, c, t) drv_inputs('press', G, c, t);
none = [0 0; 1 0];

% F1: slower car leaves the lane before it becomes critical
G = drv_inputs('grid', 10, 15);
S(end+1) = scenario('F1', 'False activation: slower car (10 m/s) leaves the lane', 10, 25, 80, ...
  [0 10; 1 10], [0 0; 0.5 0; 2.5 3.5; 10 3.5], G, expect('none', 'no', 'no'));
% F2: stationary car in the adjacent lane
G = drv_inputs('grid', 8, 15);
S(end+1) = scenario('F2', 'False activation: stationary car in the adjacent lane', 8, 25, 100, ...
  [0 0; 1 0], [0 3.5; 1 3.5], G, expect('none', 'no', 'no'));
% F3: steady following at 1.0 s, ACC off (AEB-011)
G = drv_inputs('grid', 20, 15);
e = expect('none', 'no', 'no');  e.extra = 'AEB-011';
S(end+1) = scenario('F3', 'Steady following at 1.0 s time gap, ACC off', 20, 25, 25, [0 25; 1 25], none, G, e);

% I1: kick-down during FCW, then lane change
G = drv_inputs('grid', 12, 15);
e = expect('none', 'any', 'yes');  e.extra = 'kickdown';
s = scenario('I1', 'Kick-down during FCW interrupts AEB, driver changes lane', 12, 50 / 3.6, 4.5 * 50 / 3.6, ...
  [0 0; 1 0], none, G, e);
s.drv_mode = 1;
S(end+1) = s;
% I2: indicator during AEB braking, then lane change
e = expect('none', 'yes', 'yes');  e.extra = 'indicator';
s = scenario('I2', 'Indicator during AEB braking interrupts AEB, driver changes lane', 12, 50 / 3.6, 4.5 * 50 / 3.6, ...
  [0 0; 1 0], none, G, e);
s.drv_mode = 2;
S(end+1) = s;
% I3 / I4: driver brakes while AEB brakes (weaker / stronger): AEB not cancelled
e = expect('none', 'yes', 'yes');  e.extra = 'driver_brake';
s = scenario('I3', 'Driver brakes -3 m/s^2 during AEB braking (AEB keeps braking)', 12, 40 / 3.6, 4.5 * 40 / 3.6, ...
  [0 0; 1 0], none, G, e);
s.drv_mode = 3;  s.drv_brake_on_aeb = -3;
S(end+1) = s;
s = scenario('I4', 'Driver brakes -9 m/s^2 during AEB braking (driver takes over via min)', 12, 40 / 3.6, 4.5 * 40 / 3.6, ...
  [0 0; 1 0], none, G, e);
s.drv_mode = 3;  s.drv_brake_on_aeb = -9;
S(end+1) = s;

% X1: AEB sensor failure, then stale measurements (failure warning, AEB-009)
G = drv_inputs('grid', 14, 15);
G = L(G, 14, 3, 6, 1);
G = L(G, 10, 9, 11, 2);
e = expect('none', 'no', 'no');  e.extra = 'failure';
S(end+1) = scenario('X1', 'AEB sensor failure and stale data: failure warning, no braking', 14, 25, 1000, ...
  [0 30; 1 30], none, G, e);

% D1: deactivation refused above 10 km/h, accepted below with two actions
G = drv_inputs('grid', 16, 15);
G = B(G, 13, 1.0);  G = B(G, 13, 1.5);
G = L(G, 8, 3, 11, 1);
G = B(G, 13, 12.0); G = B(G, 13, 12.5);
e = expect('none', 'no', 'no');  e.extra = 'deactivation';
S(end+1) = scenario('D1', 'Deactivation: refused at 90 km/h, accepted below 10 km/h (2 presses)', 16, 25, 1000, ...
  [0 30; 1 30], none, G, e);

% V1: ACC output forced to -9 m/s^2 while following (ACC-V-004 / C-01)
G = drv_inputs('grid', 20, 15);
G = L(G, 1, 0, 20, 1);
G = B(G, 2, 0.1);
G = L(G, 15, 10, 12, 1);
e = expect('none', 'any', 'any');  e.extra = 'acc_v_004';
S(end+1) = scenario('V1', 'ACC-V-004: ACC request forced to -9 m/s^2, achieved >= -5', 20, 25, 60, ...
  [0 20; 1 20], none, G, e);

% --- AEB-004 activation speed with hysteresis (8 km/h on / 6 km/h off, Stage 11a) -------------
% R_8: R152-type stationary target at the activation threshold itself
S(end+1) = r152_case('R_8', 'AEB-004: stationary target at 8 km/h (activation threshold)', 8, 0);
% H1: AEB armed at 12 km/h, driver brakes to ~7 km/h (between V_OFF and V_ON), then rolls
%     towards a stationary target: AEB must stay able to brake (hysteresis)
G = drv_inputs('grid', 20, 15);
G = L(G, 8, 1, 1.46, 1);                         % brake pedal 0.46 s at -3 m/s^2 -> -1.38 m/s
e = expect('none', 'yes', 'yes');  e.extra = 'hysteresis';
S(end+1) = scenario('H1', 'AEB-004 hysteresis: armed at 12 km/h, slowed to 7 km/h, stationary target', ...
  20, 12 / 3.6, 30, [0 0; 1 0], none, G, e);
% F4: stop-and-go queue 5-15 km/h, ACC off, driver follows at a normal gap: no AEB braking
G = drv_inputs('grid', 60, 15);
e = expect('none', 'no', 'no');  e.extra = 'stop_and_go';
s = scenario('F4', 'False activation: stop-and-go 5-15 km/h, driver follows at 3 m + 1.5 s', 60, 10 / 3.6, ...
  3 + 1.5 * 10 / 3.6, [0 10; 5 10; 10 15; 20 15; 25 5; 32 5; 37 12; 45 12; 50 5; 56 5; 60 10] .* [1 1 / 3.6], ...
  none, G, e);
s.drv_mode = 4;
S(end+1) = s;

% C1: cut-in with the Euro NCAP v1.2 lane-change shape (Safe Driving VA §2.1.4: full lane
%     change 3.5 m, constant lateral acceleration in two turning arcs). Lateral acceleration
%     1.5 m/s^2 (the more severe of the two protocol rows) -> 2 * sqrt(3.5 / 1.5) = 3.06 s,
%     30.6 m at 10 m/s. As in the protocol, the TTC is taken at the end of the lane change:
%     same end state as the instant-jump version (car 15 m ahead, closing 15 m/s, TTC 1.0 s).
%     Limit: R152 table at 54 km/h relative speed (30 km/h), as before.
A_LAT = 1.5;  T_LC = 2 * sqrt(3.5 / A_LAT);  T0 = 0.5;  T_END = T0 + T_LC;
T = T_END + 7;
G = drv_inputs('grid', T, 15);
e = expect('table', 'yes', 'any');
e.limit_kmh = r152_limit(54);
S(end+1) = scenario('C1', sprintf('Cut-in, Euro NCAP lane-change shape (a_lat %.1f m/s^2, %.2f s): car at 10 m/s ends 15 m ahead of the ego at 25 m/s', ...
  A_LAT, T_LC), T, 25, 15 + 15 * T_END, [0 10; 1 10], lane_change(T0, A_LAT, 3.5, T), G, e);
% C1_jump (informational, SOTIF TC-04 evidence): the car jumps into the lane at once 15 m
%     ahead (unanticipated cut-in, no lateral motion: a radar needs confirmation time)
G = drv_inputs('grid', 8, 15);
e = expect('table', 'yes', 'yes');  e.extra = 'unanticipated';
e.limit_kmh = r152_limit(54);
s = scenario('C1_jump', 'Unanticipated cut-in (instant jump): car at 10 m/s appears 15 m ahead (ego 25 m/s)', 8, 25, 30, ...
  [0 10; 1 10], [0 3.5; 0.99 3.5; 1.0 0; 8 0], G, e);
s.info = true;
S(end+1) = s;
end

function lat = lane_change(t0, a, w, T)
% Lateral offset [t y] of a full lane change from y = w to 0 starting at t0 with constant
% lateral acceleration a in two arcs (accelerate, then decelerate): duration 2 sqrt(w / a).
tl = 2 * sqrt(w / a);
t = (0:0.02:T)';
tau = min(max(t - t0, 0), tl);
y = w - 0.5 * a * tau.^2;
k = tau > tl / 2;
y(k) = 0.5 * a * (tl - tau(k)).^2;
lat = [t, y];
end

function e = expect(collision, aeb_brake, fcw)
% collision: 'none' | 'table' (impact <= R152 limit); aeb_brake / fcw: 'yes' | 'no' | 'any'
e = struct('collision', collision, 'aeb_brake', aeb_brake, 'fcw', fcw, 'limit_kmh', NaN, ...
           'fcw_lead_min', NaN, 'extra', '');
end

function s = scenario(id, desc, T, v_ego0, d0, lead, lat, drv, e)
s = struct('id', id, 'desc', desc, 'T', T, 'v_ego0', v_ego0, 'd0', d0, 'lead_profile', lead, ...
           'lead_lat', lat, 'drv', drv, 'drv_react', 0, 'brake_decel', -3, 'accel_drv', 1.5, ...
           'drv_mode', 0, 'drv_brake_on_aeb', -3, 'e', e, 'v_rel_kmh', NaN, ...
           'obj2_profile', [0 0; 1 0], 'obj2_lat', [0 3.5; 1 3.5], 'obj2_d0', 1000, 'obj2_on', 0, ...
           'radar_blank_profile', [0 0; 1 0], 'info', false);
end

function S = empty_scenarios()
S = scenario('', '', 0, 0, 0, [], [], [], expect('none', 'any', 'any'));
S = S([]);
end

% =========================================================================
% Simulation and checks
% =========================================================================
function Y = run_sim(mdl, s)
vars = {'drv', 'lead_profile', 'lead_lat', 'v_ego0', 'd0', 'drv_react', 'brake_decel', ...
        'accel_drv', 'drv_mode', 'drv_brake_on_aeb', 'obj2_profile', 'obj2_lat', 'obj2_d0', ...
        'obj2_on', 'radar_blank_profile'};
for i = 1:numel(vars)
  assignin('base', vars{i}, s.(vars{i}));
end
out = sim(mdl, 'StopTime', num2str(s.T));
L = out.aeblog;
names = {'v_ego', 'v_lead', 'd', 'a_ego', 'a_acc', 'acc_state', 'v_set', 't_gap', 'target_disp', ...
         'tor', 'brake_light', 'acc_fault', 'acc_trans', 'sm02', 'brake_pedal', 'accel_pedal', ...
         'a_plant', 'acc_valid', 'aeb_a_req', 'aeb_state', 'fcw', 'failure_warning', ...
         'deact_warning', 'aeb_trans', 'ttc', 'a_need', 'in_path', 'a_acc_used', ...
         'v_ego_meas', 'in_path_true'};
Y = array2table([L.time, L.signals.values], 'VariableNames', [{'t'}, names]);
Y.acc_force = interp1(s.drv(:, 1), s.drv(:, 16), Y.t, 'previous', 'extrap');
end

function M = metrics(Y, s, P)
e = s.e;
% Collision with an in-path target: first sample with d <= 0 while the target is in the
% ego lane (truth lateral position; the sensor in-path flag is not used for the oracle)
hit = find(Y.d <= 0 & Y.in_path_true > 0.5, 1);
M.collision = ~isempty(hit);
if M.collision
  M.impact_kmh = 3.6 * max(Y.v_ego(hit) - Y.v_lead(hit), 0);
else
  M.impact_kmh = 0;
end
M.fcw_first = first_t(Y, Y.fcw > 0.5);
M.brake_first = first_t(Y, Y.aeb_a_req < 0);
M.fcw_lead = M.brake_first - M.fcw_first;
M.min_aeb_req = min(Y.aeb_a_req);
M.max_decel = max(0, -min(Y.a_ego));
M.aeb_states = unique(Y.aeb_state)';
tr = Y.aeb_trans;
M.aeb_trans = unique(tr(tr > 0))';
M.failure_s = P.DT * sum(Y.failure_warning > 0.5);

ok = true;
switch e.collision
  case 'none'
    ok = ok && ~M.collision;
  case 'table'
    if ~isnan(e.limit_kmh)
      ok = ok && M.impact_kmh <= e.limit_kmh + 0.5;   % 0.5 km/h numerical tolerance
    end
end
ok = ok && check_yes_no(e.aeb_brake, ~isnan(M.brake_first));
ok = ok && check_yes_no(e.fcw, ~isnan(M.fcw_first));
if ~isnan(e.fcw_lead_min) && ~isnan(M.brake_first)
  ok = ok && M.fcw_lead >= e.fcw_lead_min - 1e-6;
end
if strcmp(e.aeb_brake, 'yes')
  ok = ok && M.min_aeb_req <= -5 + 1e-9;              % R152 §5.2.1.2
end
[M.extra, xok] = extra_check(Y, s, M);
M.pass = ok && xok;
end

function ok = check_yes_no(want, got)
switch want
  case 'yes', ok = got;
  case 'no',  ok = ~got;
  otherwise,  ok = true;
end
end

function t = first_t(Y, mask)
k = find(mask, 1);
if isempty(k), t = NaN; else, t = Y.t(k); end
end

function [txt, ok] = extra_check(Y, s, M)
at = @(t) find(Y.t >= t - 1e-9, 1);
switch s.e.extra
  case 'AEB-010'
    thw = Y.d ./ max(Y.v_ego, 0.1);
    t05 = first_t(Y, thw < 0.5 & Y.in_path > 0.5);
    ok = ~isnan(M.fcw_first) && (isnan(t05) || M.fcw_first < t05) && isnan(M.brake_first) && ~M.collision;
    txt = sprintf('AEB-010: FCW at %.2f s, time gap < 0.5 s at %.2f s, AEB braking: %s, collision %d: %s', ...
                  M.fcw_first, t05, yesno(~isnan(M.brake_first)), M.collision, passfail(ok));
  case 'S2_partial'
    ok = M.min_aeb_req >= -5 - 1e-9 && ~M.collision;
    txt = sprintf('S2: AEB %s (min demand %.1f m/s^2, partial only), no collision: %s', ...
                  ternary(isnan(M.brake_first), 'not triggered', 'partial braking'), M.min_aeb_req, passfail(ok));
  case 'AEB-011'
    ok = isnan(M.fcw_first);
    txt = sprintf('AEB-011: no FCW in steady following at 1.0 s (min time gap %.2f s): %s', ...
                  min(Y.d(Y.v_ego > 1) ./ Y.v_ego(Y.v_ego > 1)), passfail(ok));
  case 'kickdown'
    ok = ismember(8, M.aeb_trans) && ~any(Y.aeb_a_req(Y.aeb_state == 4) < 0);
    txt = sprintf('FCW -> INTERRUPTED (A08) by kick-down, no braking while interrupted: %s', passfail(ok));
  case 'indicator'
    ok = ismember(9, M.aeb_trans) && ~any(Y.aeb_a_req(Y.aeb_state == 4) < 0);
    txt = sprintf('BRAKING -> INTERRUPTED (A09) by indicator: %s', passfail(ok));
  case 'driver_brake'
    k = Y.brake_pedal > 0.5 & Y.aeb_a_req < 0;
    ok = ~any(Y.aeb_state == 4) && any(k) && all(Y.a_plant(k) <= min(Y.aeb_a_req(k), s.drv_brake_on_aeb) + 1e-9);
    txt = sprintf('driver brakes %.0f m/s^2: AEB not interrupted, plant request = min(AEB, driver): %s', ...
                  s.drv_brake_on_aeb, passfail(ok));
  case 'failure'
    ok = Y.failure_warning(at(3.2)) > 0.5 && Y.aeb_state(at(3.2)) == 5 && ...
         Y.failure_warning(at(7)) < 0.5 && Y.failure_warning(at(9.2)) > 0.5 && ...
         ismember(11, M.aeb_trans) && ismember(12, M.aeb_trans);
    txt = sprintf('failure warning during both faults, FAULT <-> OPERATIONAL: %s', passfail(ok));
  case 'deactivation'
    ok = all(Y.aeb_state(Y.t < 12) ~= 6) && Y.aeb_state(at(13)) == 6 && Y.deact_warning(at(13)) > 0.5 && ...
         Y.v_ego(at(12)) < 10 / 3.6;
    txt = sprintf('refused at %.0f km/h, accepted at %.1f km/h, warning on: %s', ...
                  3.6 * Y.v_ego(at(1.5)), 3.6 * Y.v_ego(at(12.5)), passfail(ok));
  case 'acc_v_004'
    k = Y.acc_force > 0.5;
    ok = all(Y.a_acc_used(k) >= -5 - 1e-9) && min(Y.a_ego(k)) >= -5 - 1e-6;
    txt = sprintf('ACC forced to -9: arbitration output min %.2f, achieved min %.2f m/s^2 (>= -5): %s', ...
                  min(Y.a_acc_used(k)), min(Y.a_ego(k)), passfail(ok));
  case 'hysteresis'
    P = aeb_params();
    k = Y.t > 1.6 & Y.t < max(M.fcw_first, 1.6);
    v_lo = min([Y.v_ego(k); NaN]);  v_fcw = NaN;
    if ~isnan(M.fcw_first), v_fcw = Y.v_ego(at(M.fcw_first)); end
    ok = ~isnan(v_lo) && ~isnan(v_fcw) && v_lo > P.V_OFF && v_fcw < P.V_ON && ~isnan(M.brake_first) && ~M.collision;
    txt = sprintf('speed before the threat %.2f km/h (between %.0f and %.0f), FCW at %.2f km/h, AEB braking: %s', ...
                  3.6 * v_lo, 3.6 * P.V_OFF, 3.6 * P.V_ON, 3.6 * v_fcw, passfail(ok));
  case 'stop_and_go'
    P = aeb_params();
    thw = Y.d ./ max(Y.v_ego, 0.1);
    ok = min(Y.v_ego) < P.V_OFF && max(Y.v_ego) > P.V_ON && isnan(M.brake_first) && ~M.collision;
    txt = sprintf('ego %.1f-%.1f km/h (crosses %.0f / %.0f), min gap %.1f m, min time gap %.2f s, FCW %s, AEB braking %s: %s', ...
                  3.6 * min(Y.v_ego), 3.6 * max(Y.v_ego), 3.6 * P.V_OFF, 3.6 * P.V_ON, min(Y.d), min(thw), ...
                  yesno(~isnan(M.fcw_first)), yesno(~isnan(M.brake_first)), passfail(ok));
  case 'unanticipated'
    ok = ismember(2, M.aeb_trans) && ~isnan(M.fcw_first) && M.fcw_first <= M.brake_first + 1e-9;
    txt = sprintf('ARMED -> FULL (A02), FCW at braking start (%.2f / %.2f s): %s', ...
                  M.fcw_first, M.brake_first, passfail(ok));
  otherwise
    ok = true;
    txt = '-';
end
end

% =========================================================================
% Unit tests
% =========================================================================
function U = unit_tests(P, root)
U = struct('test', {}, 'pass', {}, 'detail', {});

z6 = zeros(6, 1);
% Threat: target not in path -> nothing
[f, pb, fb] = aeb_threat(25, 0, 20, 1, 0, z6);
U(end+1) = ut('Threat: stationary car 20 m ahead, not in path', ~f && ~pb && ~fb, 'no FCW, no braking');
% Threat: 42 km/h towards stationary car, distances around the triggers
v = 42 / 3.6;
d_pb = P.D_MARGIN + v * P.TAU_BRAKE + v^2 / (2 * P.A_PB);
[~, pb1] = aeb_threat(v, 0, d_pb + 0.5, 1, 1, z6);
[~, pb2] = aeb_threat(v, 0, d_pb - 0.5, 1, 1, z6);
U(end+1) = ut('Threat: partial-braking trigger distance at 42 km/h', ~pb1 && pb2, sprintf('trigger at %.1f m', d_pb));
[f3] = aeb_threat(v, 0, d_pb + v * P.T_FCW_LEAD - 0.5, 1, 1, z6);
U(end+1) = ut('Threat: FCW about T_FCW_LEAD before partial braking', f3, sprintf('FCW at %.1f m', d_pb + v * P.T_FCW_LEAD));
% Brake-lag credit: same situation, but the ego already decelerates at 4 m/s^2
st_b = [0; 0; 0; 1; v + 4 * P.DT; -4];             % ego decel. estimate -4 m/s^2
[~, pb3, ~, ~, ~, a_brk] = aeb_threat(v, 0, d_pb - 0.5, 1, 1, st_b);
[~, ~, ~, ~, ~, a_cst] = aeb_threat(v, 0, d_pb - 0.5, 1, 1, z6);
U(end+1) = ut('Threat: brake lag credited when the ego already brakes', ~pb3 && a_brk < a_cst, ...
              sprintf('a_need %.2f (ego braking) vs %.2f (constant speed)', a_brk, a_cst));
% AEB-011: steady following at 1.0 s -> no FCW; closing at 0.55 s -> FCW
f4 = aeb_threat(25, 25, 25, 1, 1, z6);
f5 = aeb_threat(25, 24, 13.75, 1, 1, z6);
U(end+1) = ut('AEB-011: no FCW at 1.0 s steady following', ~f4, 'no FCW');
U(end+1) = ut('AEB-011: FCW at 0.55 s while closing 1 m/s', f5, 'FCW');
% Input check: debounce
st = zeros(6, 1); fl = false(1, 4);
for k = 1:4
  [fl(k), ~, st] = aeb_input_check(25, 0, 50, 1, 1, 1, 1, st);
end
[fl5, ok5, ~] = aeb_input_check(25, 0, 50, 1, 1, 0, 1, st);
U(end+1) = ut('Input check: sensor failure after 3 samples, cleared', isequal(fl, [false false true true]) && ~fl5 && ok5, ...
              sprintf('%d %d %d %d / %d', fl, fl5));
% Input check: implausible sample blocks at once (before the failure debounce)
st = zeros(6, 1);
[~, ~, st] = aeb_input_check(25, 0, 50, 1, 1, 0, 1, st);
[fj, okj, ~] = aeb_input_check(99, 0, 50, 1, 1, 0, 1, st);
[~, okr, ~] = aeb_input_check(27, 0, 50, 1, 1, 0, 1, st);       % +2 m/s in 20 ms = 100 m/s^2
U(end+1) = ut('Input check: out-of-range / speed-jump sample not ok at once', ~fj && ~okj && ~okr, ...
              'sample_ok = false on the first bad sample, no failure yet');
% Stage 11b: stationary target with noise; debounce per new radar scan
st = zeros(6, 1);  f = false;  okall = true;
for k = 1:12
  [fk, ok, st] = aeb_input_check(25, -0.3, 50, 1, 1, 0, double(mod(k, 4) == 1), st);
  f = f || fk;  okall = okall && ok;
end
U(end+1) = ut('Input check: stationary target, v_target -0.3 m/s (>= -0.5 tolerance)', ~f && okall, ...
              sprintf('fault %d, all samples ok %d', f, okall));
st = zeros(6, 1);  fl = false(1, 12);  okk = false(1, 12);
for k = 1:12
  [fl(k), okk(k), st] = aeb_input_check(25, -0.6, 50, 1, 1, 0, double(mod(k, 4) == 1), st);
end
U(end+1) = ut('Input check: failure after 3 bad NEW scans (not 3 steps); bad scan held as not ok', ...
              ~any(fl(1:8)) && fl(9) && ~any(okk), sprintf('failure at step %d (scans at steps 1, 5, 9)', find(fl, 1)));
st = zeros(6, 1);  f = false;
v = 25 - 0.17 * (0:20);  v(6) = v(6) - 0.2;                 % braking 8.5 m/s^2, one noisy step
for k = 1:numel(v)
  [fk, ~, st] = aeb_input_check(v(k), 0, 50, 1, 1, 0, 1, st);  f = f || fk;
end
U(end+1) = ut('Input check: ego-speed rate over the elapsed time, one noisy step while braking does not latch', ~f, sprintf('failure %d', f));
% Deactivation
st = zeros(3, 1); r = false;
seq = [1 0 0 1 0];                               % two presses at 25 m/s
for k = 1:numel(seq)
  [rk, st] = aeb_deactivation(seq(k), 25, st);  r = r || rk;
end
U(end+1) = ut('Deactivation refused above 10 km/h', ~r, 'no request');
st = zeros(3, 1); r = false;
for k = 1:numel(seq)
  [rk, st] = aeb_deactivation(seq(k), 2, st);  r = r || rk;
end
U(end+1) = ut('Deactivation: two presses below 10 km/h', r, 'request');
st = zeros(3, 1); r = false;
[~, st] = aeb_deactivation(1, 2, st);
for k = 1:round((P.DEACT_WINDOW + 0.5) / P.DT)
  [~, st] = aeb_deactivation(0, 2, st);
end
[rk, ~] = aeb_deactivation(1, 2, st);  r = r || rk;
U(end+1) = ut('Deactivation: presses more than 3 s apart', ~r, 'no request');
% Chart FCW time literal equals the parameter
load_system(fullfile(root, 'simulink', 'aeb_controller.slx'));
% AEB-004: activation relay thresholds equal the parameters (8 km/h on, 6 km/h off)
rl = 'aeb_controller/Speed_Range/hyst';
on = str2double(get_param(rl, 'OnSwitchValue'));  off = str2double(get_param(rl, 'OffSwitchValue'));
U(end+1) = ut('AEB-004: activation 8 km/h rising, 6 km/h falling', on == P.V_ON && off == P.V_OFF, ...
              sprintf('on %.2f km/h, off %.2f km/h', 3.6 * on, 3.6 * off));
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', 'aeb_controller/AEB_StateMachine');
t4 = find(ch, '-isa', 'Stateflow.Transition');
lbl = t4(contains({t4.LabelString}, 'trans_id = 4;')).LabelString;
U(end+1) = ut('Chart: FCW >= T_FCW_MIN before partial braking', contains(lbl, sprintf('t_fcw >= %g', P.T_FCW_MIN)), lbl);
close_system('aeb_controller', 0);
end

function u = ut(name, ok, detail)
u = struct('test', name, 'pass', logical(ok), 'detail', detail);
end

% =========================================================================
% Plots
% =========================================================================
function save_run(Y, s, M, res_dir)
writetable(Y, fullfile(res_dir, ['stage10_' s.id '.csv']));
f = figure('Visible', 'off', 'Position', [100 100 900 1050]);
tl = tiledlayout(f, 5, 1, 'TileSpacing', 'compact');
title(tl, sprintf('Stage 10 %s: %s  [%s]', s.id, strrep(s.desc, '_', '\_'), passfail(M.pass)), 'FontWeight', 'bold');
ax = nexttile(tl);
plot(ax, Y.t, Y.v_ego, Y.t, Y.v_lead, 'LineWidth', 1.4);
ylabel(ax, 'Speed (m/s)'); grid(ax, 'on'); legend(ax, 'ego', 'target', 'Location', 'eastoutside');
ax = nexttile(tl);
plot(ax, Y.t, Y.d, 'LineWidth', 1.4); hold(ax, 'on');
stairs(ax, Y.t, 10 * Y.in_path, ':');  yline(ax, 0, 'r:');
ylabel(ax, 'Distance (m)'); grid(ax, 'on'); legend(ax, 'd', 'in path (x10)', 'Location', 'eastoutside');
ylim(ax, [min(-2, min(Y.d)), min(max(Y.d), 150) + 5]);
ax = nexttile(tl);
plot(ax, Y.t, Y.a_acc_used, Y.t, Y.aeb_a_req, Y.t, Y.a_plant, Y.t, Y.a_ego, 'LineWidth', 1.2);
ylabel(ax, 'Accel (m/s^2)'); grid(ax, 'on'); ylim(ax, [-10 3.5]);
legend(ax, 'ACC (after arbitration limit)', 'AEB demand', 'final request', 'ego accel.', 'Location', 'eastoutside');
ax = nexttile(tl);
stairs(ax, Y.t, Y.aeb_state, 'LineWidth', 1.4);
yticks(ax, 0:6); yticklabels(ax, {'ARMED', 'FCW', 'PARTIAL', 'FULL', 'INTERRUPTED', 'FAULT', 'DEACTIVATED'});
ylim(ax, [-0.3 6.3]); grid(ax, 'on'); legend(ax, 'AEB state', 'Location', 'eastoutside');
ax = nexttile(tl);
stairs(ax, Y.t, Y.fcw + 6, 'LineWidth', 1.2); hold(ax, 'on');
stairs(ax, Y.t, Y.failure_warning + 4, 'LineWidth', 1.2);
stairs(ax, Y.t, Y.deact_warning + 2, 'LineWidth', 1.2);
stairs(ax, Y.t, max(Y.brake_pedal, 0.5 * Y.accel_pedal), 'LineWidth', 1.2);
yticks(ax, [0 2 4 6]); yticklabels(ax, {'pedals', 'deact.', 'failure', 'FCW'}); ylim(ax, [-0.3 7.3]);
xlabel(ax, 'Time (s)'); grid(ax, 'on');
legend(ax, 'FCW', 'failure warning', 'deactivation warning', 'brake (1) / accel (0.5)', 'Location', 'eastoutside');
exportgraphics(f, fullfile(res_dir, ['stage10_' s.id '.png']), 'Resolution', 110);
close(f);
end

function plot_r152(r, fig_dir)
% Impact speed vs relative speed, with the R152 §5.2.1.4 limit (M1, stricter column).
[~, k] = sort(r(:, 1));
r = r(k, :);
f = figure('Visible', 'off', 'Units', 'centimeters', 'Position', [2 2 17 10], 'Color', 'w');
ax = axes(f); hold(ax, 'on');
rel = [10 40 42 42 45 45 50 50 55 55 60];
lim = [0 0 0 15 15 25 25 30 30 35 35];
plot(ax, rel, lim, '-', 'Color', [0.32 0.32 0.31], 'LineWidth', 1.2);
plot(ax, r(:, 1), r(:, 2), 'o', 'MarkerSize', 7, 'MarkerFaceColor', [0.165 0.471 0.839], ...
     'MarkerEdgeColor', 'w', 'LineWidth', 1);
xlabel(ax, 'Relative speed (km/h)'); ylabel(ax, 'Relative impact speed (km/h)');
title(ax, 'AEB: UN R152 car-to-car points (M1) vs. maximum relative impact speed');
legend(ax, {'R152 §5.2.1.4 limit (stricter mass column)', 'ACC v2 + AEB (MIL)'}, 'Location', 'northwest');
grid(ax, 'on'); ax.GridAlpha = 0.12; box(ax, 'off'); xlim(ax, [5 65]); ylim(ax, [-2 40]);
exportgraphics(f, fullfile(fig_dir, 'stage10_r152.png'), 'Resolution', 300, 'BackgroundColor', 'white');
close(f);
end

function s = passfail(b)
if b, s = 'PASS'; else, s = 'FAIL'; end
end

function s = yesno(b)
if b, s = 'yes'; else, s = 'no'; end
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
