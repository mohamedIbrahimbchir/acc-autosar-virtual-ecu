function stage9_run(ids)
% STAGE9_RUN  MIL tests of the ACC v2 controller (no Webots / ROS 2).
%   1. Unit tests of the safety-mechanism functions (SM-01..SM-04, takeover)
%   2. v1 regression scenarios S1-S7 on acc_v2_harness (driver passive)
%   3. Override / transition / fault tests T1-T7
%   4. Checks: ISO limits never exceeded (ACC-F-020/021/022), no unexpected
%      collision, takeover request raised whenever needed (ACC-F-023), every
%      state-machine transition T01..T10 covered, SM-02 interventions = 0 in
%      every nominal run (only fault-injection tests may trigger SM-02)
%   5. v1 vs v2 on S7 (cut-in): acc_test_harness (v1) vs acc_v2_harness (v2)
% Outputs in results/: stage9_<id>.csv/.png, stage9_summary.csv,
%   stage9_unit_tests.csv, stage9_S7_v1_vs_v2.png
%
%   stage9_run            all tests
%   stage9_run({'S2'})    only the listed scenario ids (unit tests always run)
% Usage:  matlab -batch "addpath('tests'); stage9_run"

if nargin < 1
  ids = {};
end
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'simulink'), fullfile(root, 'tests'));
res_dir = fullfile(root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
P = acc2_params();

% --- 1. Unit tests ------------------------------------------------------------
U = unit_tests(P);
writetable(struct2table(U), fullfile(res_dir, 'stage9_unit_tests.csv'));
fprintf('\n=== Unit tests ===\n');
for i = 1:numel(U)
  fprintf('%-40s %-4s %s\n', U(i).test, passfail(U(i).pass), U(i).detail);
end

% --- 2./3. Scenarios ------------------------------------------------------------
S = [regression_scenarios(P), override_tests(P)];
if ~isempty(ids)
  S = S(ismember({S.id}, ids));
end
mdl = 'acc_v2_harness';
load_system(mdl);
rows = {};
covered = [];
logs = struct();
for i = 1:numel(S)
  s = S(i);
  fprintf('\n--- %s: %s ---\n', s.id, s.desc);
  Y = run_v2(mdl, s);
  logs.(matlab.lang.makeValidName(s.id)) = Y;
  M = metrics(Y, s, P);
  covered = union(covered, M.transitions);
  rows(end+1, :) = {s.id, s.desc, s.expect_collision, M.collision, M.min_d, M.max_decel, ...
    M.decel_ok, M.max_accel, M.accel_ok, M.jerk_ratio, M.jerk_ok, M.tor_needed_s, ...
    M.tor_raised_s, M.tor_misses, M.fault_injection, M.sm02_steps, M.sm02_ok, strjoin(string(M.states), ' '), ...
    strjoin(string(M.transitions), ' '), M.extra, M.pass}; %#ok<AGROW>
  save_run(Y, s, M, P, res_dir);
  fprintf('%s  collision %d (expected %d), min d %.1f m, max decel %.2f, jerk ratio %.2f, TOR misses %d, %s\n', ...
          passfail(M.pass), M.collision, s.expect_collision, M.min_d, M.max_decel, M.jerk_ratio, ...
          M.tor_misses, M.extra);
end

R = cell2table(rows, 'VariableNames', {'id', 'description', 'collision_expected', 'collision', ...
  'min_distance_m', 'max_decel_mps2', 'decel_limit_ok', 'max_accel_mps2', 'accel_limit_ok', ...
  'max_jerk_ratio', 'jerk_limit_ok', 'tor_needed_s', 'tor_raised_s', 'tor_misses', ...
  'fault_injection', 'sm02_interventions', 'sm02_ok', 'states_visited', 'transitions', 'extra_check', 'pass'});
writetable(R, fullfile(res_dir, 'stage9_summary.csv'));

% --- 4. Transition coverage ------------------------------------------------------
fprintf('\n=== Summary ===\n');
disp(R(:, {'id', 'collision_expected', 'collision', 'min_distance_m', 'max_decel_mps2', ...
           'max_jerk_ratio', 'tor_raised_s', 'tor_misses', 'fault_injection', ...
           'sm02_interventions', 'sm02_ok', 'pass'}));
missing = setdiff(1:10, covered);
fprintf('Transition coverage: %d / 10 covered (%s)', numel(intersect(1:10, covered)), ...
        strjoin(string(covered), ' '));
if isempty(missing)
  fprintf(' -> all transitions covered\n');
else
  fprintf(' -> MISSING: %s\n', strjoin(string(missing), ' '));
end

% --- 5. v1 vs v2 on S7 -----------------------------------------------------------
if isfield(logs, 'S7')
  compare_s7(logs.S7, S(strcmp({S.id}, 'S7')), P, res_dir);
end
fprintf('\nResults in %s\n', res_dir);

% --- 6. Traceability (errors if a model link points to the wrong requirement) ----
close_system(mdl, 0);
check_traceability(@acc2_trace_map);
end

% =========================================================================
% Scenario definitions
% =========================================================================
function S = regression_scenarios(P)
% v1 scenarios S1-S7 (tests/stage6_scenarios.m), driver passive. v_set rounded to
% the 5 km/h grid of the v2 HMI; t_gap mapped to the nearest selectable value.
S6 = stage6_scenarios();
S = empty_scenarios();
for i = 1:numel(S6)
  s6 = S6(i);
  T = s6.duration;
  G = drv_grid(T);
  G = level(G, 1, 0, T, 1);                         % main switch on
  G = press(G, 2, 0.1);                             % SET
  v_set = acc2_vset_from_speed(s6.v_ego0);
  t_next = 1.0;
  for k = 1:size(s6.v_set_profile, 1)
    if k > 1 && s6.v_set_profile(k, 2) == s6.v_set_profile(k - 1, 2)
      continue;
    end
    target = 5 * round(s6.v_set_profile(k, 2) * 3.6 / 5) / 3.6;
    t0 = max(t_next, s6.v_set_profile(k, 1));
    [G, v_set] = press_to_vset(G, v_set, target, t0);
  end
  tg_req = s6.t_gap_profile(1, 2);
  [~, idx] = min(abs(P.GAPS - tg_req));
  G = press_n(G, 7, 0.2, gap_presses(idx, P));
  desc = s6.name;
  if abs(P.GAPS(idx) - tg_req) > 1e-9
    desc = sprintf('%s (t_gap %.1f s -> %.1f s, v2 set)', s6.name, tg_req, P.GAPS(idx));
  end
  id = s6.id;
  S(end+1) = scenario(id, desc, T, s6.v_ego0, s6.gap0, s6.lead_profile, G, 0, -3, 1.5, false); %#ok<AGROW>
end
end

function S = override_tests(P)
S = empty_scenarios();
far = [0 30; 1 30];

% T1: OFF -> STANDBY -> ACTIVE (SET), speed +/-, CANCEL, RESUME, gap, main off, OFF<->STANDBY
G = drv_grid(22);
G = level(G, 1, 0.5, 16, 1);  G = level(G, 1, 18, 19, 1);
G = press(G, 2, 1.0);
G = press(G, 5, 3.0);  G = press(G, 5, 3.4);  G = press(G, 6, 5.0);
G = press(G, 4, 8.0);  G = press(G, 3, 11.0);
G = press(G, 7, 13.0); G = press(G, 7, 13.4);
S(end+1) = scenario('T1', 'Activation, SET/+/-/CANCEL/RESUME, gap, main switch', 22, 25, 1000, far, G, 0, -3, 1.5, false);

% T2: SET inhibited below v_low, driver accelerates, SET accepted above v_low
G = drv_grid(22);
G = level(G, 1, 0.2, 22, 1);
G = press(G, 2, 1.0);
G = level(G, 9, 2, 12, 1);
G = press(G, 2, 13.0);
S(end+1) = scenario('T2', 'LSRA: SET below v_low inhibited, accepted above', 22, 6, 1000, far, G, 0, -3, 1.5, false);

% T3: brake override while ACC brakes (ramp-out) and while ACC accelerates (immediate removal)
G = drv_grid(25);
G = level(G, 1, 0, 25, 1);
G = press(G, 2, 0.1);
G = level(G, 8, 3.0, 3.5, 1);   G = press(G, 3, 6.0);
G = level(G, 8, 13.0, 13.5, 1); G = press(G, 3, 17.0);
S(end+1) = scenario('T3', 'Brake override (braking and accelerating ACC), RESUME', 25, 25, 60, ...
                    [0 20; 10 20; 13 26; 25 26], G, 0, -3, 1.5, false);

% T4: accelerator override while following a decelerating lead
G = drv_grid(30);
G = level(G, 1, 0, 30, 1);
G = press(G, 2, 0.1);
G = press_to_vset(G, acc2_vset_from_speed(20), 90 / 3.6, 1.0);
G = level(G, 9, 4, 8, 1);
S(end+1) = scenario('T4', 'Accelerator override: no ACC braking while pressed', 30, 20, 41, ...
                    [0 20; 5 20; 10 15; 30 15], G, 0, -3, 1.0, false);

% T5: SM-01 faults (out-of-range ego speed, stale data) while ACTIVE -> OFF, TOR, ramp
G = drv_grid(26);
G = level(G, 1, 0, 26, 1);
G = press(G, 2, 0.1);
G = level(G, 10, 10, 11, 1);
G = press(G, 2, 15.0);
G = level(G, 10, 20, 21, 2);
S(end+1) = scenario('T5', 'SM-01 faults while ACTIVE (range, freshness)', 26, 25, 60, [0 20; 1 20], G, 0, -3, 1.5, false);

% T6 / T7: lead emergency braking -8 m/s^2 to standstill, beyond ACC authority
G = drv_grid(25);
G = level(G, 1, 0, 25, 1);
G = press(G, 2, 0.1);
lead = [0 25; 5 25; 5 + 25 / 8, 0; 25 0];
S(end+1) = scenario('T6', 'Lead brakes -8 m/s^2 to stop, driver reacts to TOR after 1.0 s', 25, 25, 50, lead, G, 1, -3, 1.5, false);
S(end+1) = scenario('T7', 'Lead brakes -8 m/s^2 to stop, driver passive (no AEB yet)', 25, 25, 50, lead, G, 0, -3, 1.5, true);
end

function s = scenario(id, desc, T, v_ego0, d0, lead, drv, react, brake_decel, accel_drv, expect_collision)
s = struct('id', id, 'desc', desc, 'T', T, 'v_ego0', v_ego0, 'd0', d0, 'lead_profile', lead, ...
           'drv', drv, 'drv_react', react, 'brake_decel', brake_decel, 'accel_drv', accel_drv, ...
           'expect_collision', expect_collision);
end

function S = empty_scenarios()
S = struct('id', {}, 'desc', {}, 'T', {}, 'v_ego0', {}, 'd0', {}, 'lead_profile', {}, ...
           'drv', {}, 'drv_react', {}, 'brake_decel', {}, 'accel_drv', {}, 'expect_collision', {});
end

% --- driver input matrix helpers: columns t, main, set, resume, cancel, up, down,
%     gap, brake, accel, fault_mode -----------------------------------------------
function G = drv_grid(T)
t = (0:0.02:T)';
G = [t, zeros(numel(t), 10)];
end

function G = level(G, col, t1, t2, val)
k = G(:, 1) >= t1 - 1e-9 & G(:, 1) < t2 - 1e-9;
G(k, col + 1) = val;
end

function G = press(G, col, t)
G = level(G, col, t, t + 0.1, 1);
end

function G = press_n(G, col, t0, n)
for k = 1:n
  G = press(G, col, t0 + 0.2 * (k - 1));
end
end

function [G, v_set] = press_to_vset(G, v_set, target, t0)
k = 0;
while abs(v_set - target) > 1e-6 && k < 40
  dirn = sign(target - v_set);
  G = press(G, 5 + (dirn < 0), t0 + 0.2 * k);
  v_set = acc2_vset_step(v_set, dirn);
  k = k + 1;
end
end

function n = gap_presses(idx, P)
n = mod(idx - P.GAP_DEFAULT, numel(P.GAPS));
end

% =========================================================================
% Simulation and checks
% =========================================================================
function Y = run_v2(mdl, s)
assignin('base', 'drv', s.drv);
assignin('base', 'lead_profile', s.lead_profile);
assignin('base', 'v_ego0', s.v_ego0);
assignin('base', 'd0', s.d0);
assignin('base', 'drv_react', s.drv_react);
assignin('base', 'brake_decel', s.brake_decel);
assignin('base', 'accel_drv', s.accel_drv);
out = sim(mdl, 'StopTime', num2str(s.T));
L = out.v2log;
v = L.signals.values;
names = {'v_ego', 'v_lead', 'd', 'a_ego', 'a_req', 'state', 'v_set', 't_gap', 'target_disp', ...
         'tor', 'brake_light', 'fault', 'trans_id', 'sm02_limited', 'brake_pedal', 'accel_pedal', ...
         'a_plant', 'target_valid'};
Y = array2table([L.time, v], 'VariableNames', [{'t'}, names]);
fm = interp1(s.drv(:, 1), s.drv(:, 11), Y.t, 'previous', 'extrap');
Y.fault_mode = fm;
end

function M = metrics(Y, s, P)
n = height(Y);
[amin, amax, jmax] = arrayfun(@acc2_limits, Y.v_ego);
% ISO limits on the ACC output (a_req)
M.max_decel = max(0, -min(Y.a_req));
M.decel_ok  = all(Y.a_req >= amin - 1e-6);
M.max_accel = max(Y.a_req);
M.accel_ok  = all(Y.a_req <= amax + 1e-6);
da = diff(Y.a_req) / P.DT;
neg = Y.a_req(2:end) < 0 | Y.a_req(1:end-1) < 0;
ratio = abs(da(neg)) ./ jmax([false; neg]);
if isempty(ratio), ratio = 0; end
M.jerk_ratio = max(ratio);
M.jerk_ok = M.jerk_ratio <= 1 + 1e-6;
% Collision
M.collision = any(Y.d <= 0);
M.min_d = min(Y.d);
% Takeover request needed (independent recomputation from the logged signals)
active = Y.state >= 2;
in_range = Y.target_valid > 0.5 & Y.d < P.D_RANGE_ON;
v_rel = Y.v_ego - Y.v_lead;
a_need = zeros(n, 1);
k = in_range & v_rel > 0;
a_need(k) = v_rel(k).^2 ./ (2 * max(Y.d(k) - P.D_MIN, 0.5));
need = active & Y.fault_mode == 0 & ((in_range & a_need > P.TOR_FACTOR * abs(amin)) | Y.v_ego < P.V_LOW);
M.tor_needed_s = P.DT * sum(need);
M.tor_raised_s = P.DT * sum(Y.tor > 0.5);
M.tor_misses = sum(need & Y.tor < 0.5);
M.sm02_steps = sum(Y.sm02_limited > 0.5);
% SM-02 is a safety net: in nominal runs the control path already respects the
% limits (bumpless transfer), so only fault-injection runs may trigger it.
M.fault_injection = any(s.drv(:, 11) > 0);
M.sm02_ok = M.fault_injection || M.sm02_steps == 0;
M.states = unique(Y.state)';
tid = Y.trans_id;
M.transitions = unique(tid(tid > 0))';
[M.extra, extra_ok] = extra_check(Y, s, P);
M.pass = M.decel_ok && M.accel_ok && M.jerk_ok && (M.collision == s.expect_collision) ...
         && M.tor_misses == 0 && M.sm02_ok && extra_ok;
end

function [txt, ok] = extra_check(Y, s, P)
at = @(t) find(Y.t >= t - 1e-9, 1);
switch s.id
  case 'T1'
    ok = Y.state(at(0.4)) == 0 && Y.state(at(0.8)) == 1 && Y.state(at(1.3)) == 2 && ...
         abs(Y.v_set(at(4)) * 3.6 - 100) < 0.1 && abs(Y.v_set(at(6)) * 3.6 - 95) < 0.1 && ...
         Y.state(at(8.3)) == 1 && Y.state(at(11.3)) >= 2 && abs(Y.t_gap(at(14)) - 1.0) < 1e-9 && ...
         Y.state(at(16.3)) == 0 && Y.state(at(18.3)) == 1 && Y.state(at(19.3)) == 0;
    txt = sprintf('state sequence / v_set 90->100->95 km/h / gap 1.8->2.2->1.0: %s', passfail(ok));
  case 'T2'
    ok = Y.state(at(1.5)) == 1 && Y.state(at(13.3)) >= 2;
    txt = sprintf('SET at %.1f m/s inhibited, SET at %.1f m/s accepted: %s', ...
                  Y.v_ego(at(1.0)), Y.v_ego(at(13.0)), passfail(ok));
  case 'T3'
    kb = find(Y.brake_pedal > 0.5);
    kb = kb(kb + 2 <= height(Y));
    ok = all(Y.a_req(kb + 1) <= 1e-6) && all(Y.state(kb + 2) <= 1);
    txt = sprintf('brake -> STANDBY next step, no positive request (max %.2f): %s', ...
                  max(Y.a_req(kb + 1)), passfail(ok));
  case 'T4'
    ka = find(Y.accel_pedal > 0.5);
    ka = ka(Y.t(ka) >= Y.t(ka(1)) + 0.5);
    ok = all(Y.a_req(ka) >= -1e-6) && all(Y.state(ka) >= 2);
    txt = sprintf('accel pedal: ACTIVE, min a_req %.2f (>= 0 after 0.5 s): %s', min(Y.a_req(ka)), passfail(ok));
  case 'T5'
    ok = Y.state(at(10.2)) == 0 && Y.tor(at(10.2)) > 0.5 && Y.state(at(15.3)) >= 2 && ...
         Y.state(at(20.2)) == 0 && Y.tor(at(20.2)) > 0.5;
    txt = sprintf('range and stale faults -> OFF + TOR, re-activation: %s', passfail(ok));
  case 'T6'
    k_tor = find(Y.tor > 0.5, 1);
    k_brk = find(Y.brake_pedal > 0.5, 1);
    ok = ~isempty(k_tor) && ~isempty(k_brk) && k_tor < k_brk;
    txt = sprintf('TOR at %.2f s, driver brakes at %.2f s: %s', Y.t(k_tor), Y.t(k_brk), passfail(ok));
  case 'T7'
    ok = any(Y.tor > 0.5);
    txt = sprintf('TOR at %.2f s; collision expected without driver / AEB (Stage 10): %s', ...
                  Y.t(find(Y.tor > 0.5, 1)), passfail(ok));
  otherwise
    ok = true;
    txt = '-';
end
end

% =========================================================================
% Unit tests of the safety-mechanism functions
% =========================================================================
function U = unit_tests(P)
U = struct('test', {}, 'pass', {}, 'detail', {});

% SM-02: deceleration clamp + jerk limit, acceleration clamp
a = 0; worst = 0; lim_seen = false;
for k = 1:300
  [a_new, limited] = acc2_sm02_limiter(-9, a, 25);
  worst = max(worst, abs(a_new - a) / P.DT);
  lim_seen = lim_seen || limited;
  a = a_new;
end
ok = abs(a + 3.5) < 1e-9 && worst <= 2.5 + 1e-9 && lim_seen;
U(end+1) = ut('SM-02 request -9 m/s2 at 25 m/s', ok, sprintf('settles at %.2f, max jerk %.2f m/s3', a, worst));
[a2, l2] = acc2_sm02_limiter(5, 0, 25);
U(end+1) = ut('SM-02 request +5 m/s2', abs(a2 - 2) < 1e-9 && l2, sprintf('output %.2f', a2));
[~, ~, j5] = acc2_limits(3);  [m5, ~, ~] = acc2_limits(3);
U(end+1) = ut('Limits at 3 m/s (low speed)', abs(m5 + 5) < 1e-9 && abs(j5 - 5) < 1e-9, sprintf('a_min %.2f, jerk %.2f', m5, j5));

% SM-04: legal sequence, illegal transitions, positive request when not ACTIVE
st = zeros(2, 1); f = false;
for s = [0 1 2 3 2 1 2 0]
  [fk, st] = acc2_sm04_monitor(s, 0, st);
  f = f || fk;
end
U(end+1) = ut('SM-04 legal sequence 0-1-2-3-2-1-2-0', ~f, 'no fault');
illegal = [0 2; 0 3; 1 3; 0 3];
for i = 1:3
  st = [illegal(i, 1); 1];
  [fk, ~] = acc2_sm04_monitor(illegal(i, 2), 0, st);
  U(end+1) = ut(sprintf('SM-04 illegal %d -> %d', illegal(i, 1), illegal(i, 2)), fk, 'fault'); %#ok<AGROW>
end
[fk, ~] = acc2_sm04_monitor(1, 0.5, [1; 1]);
U(end+1) = ut('SM-04 positive request in STANDBY', fk, 'fault');
[fk, ~] = acc2_sm04_monitor(7, 0, [1; 1]);
U(end+1) = ut('SM-04 invalid state code', fk, 'fault');

% SM-01: debounce and recovery
st = zeros(5, 1);
[~, f1, st] = acc2_sm01_plausibility(25, 20, 50, 1, 1, st);
[~, f2, st] = acc2_sm01_plausibility(99, 20, 50, 1, 1, st);
[~, f3, st] = acc2_sm01_plausibility(99, 20, 50, 1, 1, st);
[~, f4, st] = acc2_sm01_plausibility(99, 20, 50, 1, 1, st);
[~, f5, ~]  = acc2_sm01_plausibility(25, 20, 50, 1, 1, st);
U(end+1) = ut('SM-01 range fault debounce (3 samples) + recovery', ~f1 && ~f2 && ~f3 && f4 && ~f5, ...
              sprintf('faults: %d %d %d %d %d', f1, f2, f3, f4, f5));
st = zeros(5, 1);
[~, ~, st] = acc2_sm01_plausibility(25, 20, 50, 1, 1, st);
[~, g, ~] = acc2_sm01_plausibility(26, 20, 50, 1, 1, st);     % +1 m/s in 20 ms = 50 m/s2
U(end+1) = ut('SM-01 rate check (ego speed jump)', ~g, 'single sample not yet a fault (debounce)');

% SM-03: positive removed at once, negative ramped
[a1, ~, ~] = acc2_sm03_degradation(1, false, false, 25, [1; 0]);
[a2, ~, ~] = acc2_sm03_degradation(-3, false, false, 25, [-3; 0]);
[~, t3, ~] = acc2_sm03_degradation(0, false, true, 25, [0; 0]);
U(end+1) = ut('SM-03 positive request removed at once', a1 == 0, sprintf('%.2f', a1));
U(end+1) = ut('SM-03 negative request ramped', abs(a2 - (-3 + 2.5 * P.DT)) < 1e-9, sprintf('%.3f', a2));
U(end+1) = ut('SM-03 TOR on fault', t3, 'takeover request');

% Takeover
[tor, a_need, ~] = acc2_takeover(true, true, 25, 0, 50, false, zeros(4, 1));
U(end+1) = ut('TOR: 25 m/s towards stopped car at 50 m', tor, sprintf('a_need %.2f m/s2', a_need));
[tor, ~, ~] = acc2_takeover(true, true, 25, 24, 50, false, zeros(4, 1));
U(end+1) = ut('No TOR: small closing speed', ~tor, 'no takeover request');
st = [0; 25; 0; 1];                                  % lead was at 25 m/s, now braking at -8
for k = 1:25
  [tor, a_need, st] = acc2_takeover(true, true, 25, 25 - 8 * P.DT * k, 50, false, st);
end
U(end+1) = ut('TOR: lead braking -8 m/s2, 0.5 s after start', tor, ...
              sprintf('a_need %.2f m/s2 (lead decel. estimate %.1f)', a_need, st(3)));
end

function u = ut(name, ok, detail)
u = struct('test', name, 'pass', logical(ok), 'detail', detail);
end

% =========================================================================
% Plots and comparison
% =========================================================================
function save_run(Y, s, M, P, res_dir)
writetable(Y, fullfile(res_dir, ['stage9_' s.id '.csv']));
[amin, amax, ~] = arrayfun(@acc2_limits, Y.v_ego);
d_des = P.D_MIN + Y.t_gap .* Y.v_ego;
f = figure('Visible', 'off', 'Position', [100 100 900 1050]);
tl = tiledlayout(f, 5, 1, 'TileSpacing', 'compact');
title(tl, sprintf('Stage 9 %s: %s  [%s]', s.id, strrep(s.desc, '_', '\_'), passfail(M.pass)), 'FontWeight', 'bold');
ax = nexttile(tl);
plot(ax, Y.t, Y.v_ego, Y.t, Y.v_lead, 'LineWidth', 1.4); hold(ax, 'on');
stairs(ax, Y.t, Y.v_set, 'k--');
yline(ax, P.V_LOW, ':', 'v_{low}');
ylabel(ax, 'Speed (m/s)'); grid(ax, 'on'); legend(ax, 'ego', 'lead', 'v_{set}', 'Location', 'eastoutside');
ax = nexttile(tl);
plot(ax, Y.t, Y.d, 'LineWidth', 1.4); hold(ax, 'on');
plot(ax, Y.t, d_des, '--');  yline(ax, 0, 'r:');
ylabel(ax, 'Distance (m)'); grid(ax, 'on'); legend(ax, 'd', 'd_{des}', 'Location', 'eastoutside');
ylim(ax, [min(0, min(Y.d)) - 2, min(max(Y.d), 300) + 5]);
ax = nexttile(tl);
plot(ax, Y.t, Y.a_req, Y.t, Y.a_ego, 'LineWidth', 1.3); hold(ax, 'on');
plot(ax, Y.t, amin, 'k:', Y.t, amax, 'k:');
ylabel(ax, 'Accel (m/s^2)'); grid(ax, 'on'); legend(ax, 'a_{req} (ACC)', 'a ego', 'ACC limits', 'Location', 'eastoutside');
ax = nexttile(tl);
stairs(ax, Y.t, Y.state, 'LineWidth', 1.4);
yticks(ax, 0:3); yticklabels(ax, {'OFF', 'STANDBY', 'SPEED', 'FOLLOWING'}); ylim(ax, [-0.3 3.3]);
grid(ax, 'on'); legend(ax, 'state', 'Location', 'eastoutside');
ax = nexttile(tl);
stairs(ax, Y.t, Y.tor + 4, 'LineWidth', 1.2); hold(ax, 'on');
stairs(ax, Y.t, Y.fault + 2, 'LineWidth', 1.2);
stairs(ax, Y.t, max(Y.brake_pedal, 0.5 * Y.accel_pedal), 'LineWidth', 1.2);
yticks(ax, [0 2 4]); yticklabels(ax, {'pedals', 'fault', 'TOR'}); ylim(ax, [-0.3 5.3]);
xlabel(ax, 'Time (s)'); grid(ax, 'on');
legend(ax, 'takeover request', 'fault', 'brake (1) / accel (0.5)', 'Location', 'eastoutside');
exportgraphics(f, fullfile(res_dir, ['stage9_' s.id '.png']), 'Resolution', 110);
close(f);
end

function compare_s7(Y2, s, P, res_dir)
% Same scenario on the v1 harness (stage 4): v_set 25 m/s, t_gap 1.8 s.
mdl1 = 'acc_test_harness';
load_system(mdl1);
assignin('base', 'v_set', 25);
assignin('base', 't_gap', 1.8);
assignin('base', 'v_ego0', s.v_ego0);
assignin('base', 'd0', s.d0);
assignin('base', 'lead_profile', s.lead_profile);
out = sim(mdl1, 'StopTime', num2str(s.T));
t1 = out.acc_log.time;  V = out.acc_log.signals.values;
v1 = struct('v', V(:, 1), 'd', V(:, 3), 'a_cmd', V(:, 5), 'status', V(:, 6));

jerk = @(a) max([0; abs(diff(a(:))) / P.DT]);
rowsC = {
  'v1 (Stage 6 law, CRITICAL -6 m/s^2)', min(v1.d), -min(v1.a_cmd), jerk(v1.a_cmd), P.DT * sum(v1.status == 2), NaN
  'v2 (ISO limits, no CRITICAL)',        min(Y2.d), -min(Y2.a_req), jerk(Y2.a_req), NaN, P.DT * sum(Y2.tor > 0.5)
  };
C = cell2table(rowsC, 'VariableNames', {'controller', 'min_distance_m', 'max_decel_mps2', ...
  'max_jerk_mps3', 'time_critical_s', 'time_takeover_request_s'});
writetable(C, fullfile(res_dir, 'stage9_S7_v1_vs_v2.csv'));
fprintf('\n=== S7 cut-in: v1 vs v2 ===\n');
disp(C);

f = figure('Visible', 'off', 'Position', [100 100 900 800]);
tl = tiledlayout(f, 3, 1, 'TileSpacing', 'compact');
title(tl, 'S7 cut-in (lead 20 m/s appears 15 m ahead of ego at 25 m/s): v1 vs v2', 'FontWeight', 'bold');
ax = nexttile(tl);
plot(ax, t1, v1.v, Y2.t, Y2.v_ego, 'LineWidth', 1.4); yline(ax, 20, 'k:');
ylabel(ax, 'Ego speed (m/s)'); grid(ax, 'on'); legend(ax, 'v1', 'v2', 'lead', 'Location', 'eastoutside');
ax = nexttile(tl);
plot(ax, t1, v1.d, Y2.t, Y2.d, 'LineWidth', 1.4); yline(ax, 0, 'r:');
ylabel(ax, 'Distance (m)'); grid(ax, 'on'); legend(ax, 'v1', 'v2', 'Location', 'eastoutside');
ax = nexttile(tl);
plot(ax, t1, v1.a_cmd, Y2.t, Y2.a_req, 'LineWidth', 1.4); hold(ax, 'on');
[amin, ~, ~] = arrayfun(@acc2_limits, Y2.v_ego);
plot(ax, Y2.t, amin, 'k:');
ylabel(ax, 'a_{cmd} (m/s^2)'); xlabel(ax, 'Time (s)'); grid(ax, 'on');
legend(ax, 'v1', 'v2', 'v2 authority', 'Location', 'eastoutside');
xlim(ax, [0 20]);
exportgraphics(f, fullfile(res_dir, 'stage9_S7_v1_vs_v2.png'), 'Resolution', 110);
close(f);
end

function s = passfail(b)
if b, s = 'PASS'; else, s = 'FAIL'; end
end
