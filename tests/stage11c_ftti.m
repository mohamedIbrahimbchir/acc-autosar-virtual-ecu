function stage11c_ftti(parts, seed)
% STAGE11C_FTTI  Stage 11c, phase 1: FTTI per safety goal measured by fault injection on the
% DYNAMIC vehicle model + RADAR sensor model (acc_aeb_harness), and the check that the
% existing safety mechanisms reach their reaction before the FTTI. Harness-level injection
% only (block harness_faults and the sensor_and_faults fault modes): acc_controller_v2 and
% aeb_controller are NOT changed. Method and assumptions: docs/safety_concept.md §3.
%
%   FTTI = t_hazard - t_fault, measured with no driver reaction and AEB not credited
%   (aeb_block, HARA A-04). Hazardous event: collision with the in-path lead (truth oracle),
%   for SG-02 a follower impact above 20 km/h (follower_impact.m: 1.0 s gap, reaction
%   1.0 / 1.5 / 2.0 s, -6 m/s^2; informational: -4 m/s^2, and the tailgater 0.5 s gap /
%   1.5 s reaction at -6 / -4 m/s^2). All impact speeds are reported.
%
%   parts: 'unit' follower model checks
%          'ftti' SG-01 (+3 m/s^2 stuck), SG-02 (-9 -> ESC -5), SG-03 (brake pedal lost to ACC),
%                 SG-04 (ACC OFF after a sensor fault, warning not delivered), SG-05 (loss /
%                 halved / frozen deceleration request during braking), SG-06 (target data
%                 frozen, X3); runs with AEB active as information
%          'sm'   mechanisms that can act on harness-level faults: SM-01 + SM-03 (stale data,
%                 SG-04 / SG-05), SM-01 (+20 m distance jump, SG-06); driver reaction to the
%                 takeover request 1.0 / 1.5 / 2.0 s (sensitivity)
%   seed : radar noise seed (default 1)
% Outputs: results/stage11c/ftti_summary.csv, sm_summary.csv, unit_tests.csv, runs/<id>.csv,
%   figures/<id>.png
% Usage: matlab -batch "addpath('tests'); stage11c_ftti"
if nargin < 1 || isempty(parts)
  parts = {'unit', 'ftti', 'sm'};
end
if nargin < 2
  seed = 1;
end
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'simulink'), fullfile(root, 'tests'));
res_dir = fullfile(root, 'results', 'stage11c');
run_dir = fullfile(res_dir, 'runs');
fig_dir = fullfile(res_dir, 'figures');
cellfun(@(d) exist(d, 'dir') || mkdir(d), {res_dir, run_dir, fig_dir});
set_plant_defaults();
assignin('base', 'PLANT_MODEL', 2);
assignin('base', 'SENSOR_MODEL', 2);
mdl = 'acc_aeb_harness';
load_system(mdl);
V_LIST = [80 100 130];
T_R = [1.0 1.5 2.0];
ftti = struct();

% ---------------------------------------------------------------------------------------
if any(strcmp(parts, 'unit'))
  U = follower_unit_tests();
  writetable(struct2table(U), fullfile(res_dir, 'unit_tests.csv'));
  fprintf('\n=== Unit tests (follower model) ===\n');
  for i = 1:numel(U)
    fprintf('%-50s %-4s %s\n', U(i).test, passfail(U(i).pass), U(i).detail);
  end
end

% ---------------------------------------------------------------------------------------
if any(strcmp(parts, 'ftti')) || any(strcmp(parts, 'sm'))
  rows = {};
  T_F = 10;                                   % fault time in the following scenarios
  % --- SG-01: ACC request stuck at +3 m/s^2 (powertrain maximum) while following at 1.0 s
  for V = V_LIST
    for aeb = [1 0]
      c = following_case(sprintf('SG01_%d%s', V, aeb_sfx(aeb)), V, T_F + 20);
      c.hf = hf_step(T_F, [1 3 0 0], aeb);
      Y = run_and_save(mdl, c, seed, run_dir, fig_dir);
      [t_c, dv] = collision(Y);
      rows(end+1, :) = {c.id, 'SG-01', V, 'ACC request stuck at +3 m/s^2', T_F, t_c, t_c - T_F, ...
        hazard_txt(t_c, dv), aeb == 0}; %#ok<AGROW>
    end
  end
  % --- SG-02: ACC request -9 m/s^2 (ESC limits to -5) without reason, follower behind
  for V = V_LIST
    v = V / 3.6;
    c = following_case(sprintf('SG02_%d', V), V, T_F + v / 5 + 5);
    c.hf = hf_step(T_F, [1 -9 0 0], 1);
    Y = run_and_save(mdl, c, seed, run_dir, fig_dir);
    % follower cases [gap_s reaction_s a_fol informational]: typical (FT-A2) 1.0 s gap at
    % -6 m/s^2 with reaction 1.0 / 1.5 / 2.0 s (gating); -4 m/s^2 follower and the worst
    % credible tailgater (0.5 s gap, 1.5 s reaction, -6 / -4 m/s^2) as information
    fc = [1.0 T_R(1) -6 0; 1.0 T_R(2) -6 0; 1.0 T_R(3) -6 0; ...
          1.0 T_R(1) -4 1; 1.0 T_R(2) -4 1; 1.0 T_R(3) -4 1; ...
          0.5 1.5 -6 1; 0.5 1.5 -4 1];
    for j = 1:size(fc, 1)
      [gp, tr, a_fol, info] = deal(fc(j, 1), fc(j, 2), fc(j, 3), fc(j, 4) > 0.5);
      F = follower_impact(Y.t, Y.v_ego, Y.a_plant, T_F, gp, tr, a_fol);
      hz = F.dv_kmh > 20;
      t_h = NaN;  if hz, t_h = F.t_impact; end
      txt = sprintf('follower (%.1f s gap, %.1f s, %g m/s^2): ', gp, tr, a_fol);
      if isnan(F.t_impact)
        txt = [txt sprintf('no impact, min gap %.1f m', F.min_gap_m)]; %#ok<AGROW>
      else
        txt = [txt sprintf('impact %.1f km/h at %.2f s', F.dv_kmh, F.t_impact)]; %#ok<AGROW>
      end
      rows(end+1, :) = {sprintf('%s_g%.1f_r%.1f_f%g', c.id, gp, tr, -a_fol), 'SG-02', V, ...
        'ACC request -9 m/s^2 (ESC: -5)', T_F, t_h, t_h - T_F, txt, info}; %#ok<AGROW>
    end
  end
  % --- SG-03: brake-pedal signal to ACC lost; driver brakes -3 m/s^2 for 1.5 s and releases
  for pb = [0 1]
    c = following_case(sprintf('SG03_100%s', ternary(pb, '', '_ref')), 100, 25);
    c.drv = drv_inputs('level', c.drv, 8, T_F + 0.5, T_F + 2.0, 1);
    c.hf = hf_step(T_F, [0 0 0 pb], 1);
    Y = run_and_save(mdl, c, seed, run_dir, fig_dir);
    k_br = Y.t >= T_F + 0.6 & Y.t < T_F + 2.0;
    k_af = Y.t >= T_F + 2.1 & Y.t < T_F + 10;
    st = mode(Y.acc_state(Y.t >= T_F + 2.1 & Y.t < T_F + 2.5));
    txt = sprintf(['state after release %s; ESC command while braking %.2f..%.2f m/s^2 ' ...
      '(brake priority); max ACC request after release %.2f m/s^2; min gap %.1f m'], ...
      state_name(st), min(Y.a_plant(k_br)), max(Y.a_plant(k_br)), max(Y.a_acc(k_af)), min(Y.d));
    [t_c, ~] = collision(Y);
    rows(end+1, :) = {c.id, 'SG-03', 100, ternary(pb, 'brake pedal lost to ACC', 'reference, no fault'), ...
      T_F, t_c, t_c - T_F, txt, pb == 0}; %#ok<AGROW>
  end
  % --- SG-04: approach 130 -> 80 km/h; sensor stale at the start of ACC braking -> ACC OFF,
  %     warning (takeover request) not delivered to the driver
  c = approach_case('SG04_ref', 45);
  Y = run_and_save(mdl, c, seed, run_dir, fig_dir);
  t_on4 = first_t(Y.t, Y.a_acc < -0.3);
  c = approach_case('SG04', 45);
  c.fault = [t_on4, c.T + 1, 2];
  c.hf = hf_step(t_on4, [0 0 1 0], 1);
  Y = run_and_save(mdl, c, seed, run_dir, fig_dir);
  [t_c, dv] = collision(Y);
  ftti.SG04 = t_c - t_on4;
  rows(end+1, :) = {c.id, 'SG-04', 130, 'stale sensor at ACC braking onset, warning not shown', ...
    t_on4, t_c, ftti.SG04, hazard_txt(t_c, dv), false}; %#ok<AGROW>
  % --- SG-05 / SG-06: following at 1.0 s, lead brakes -3 m/s^2 at 10 s by 50 km/h (min 30)
  for V = V_LIST
    c = lead_braking_case(sprintf('SG05_%d_ref', V), V);
    Y = run_and_save(mdl, c, seed, run_dir, fig_dir);
    t_on = first_t(Y.t, Y.t > 5 & Y.a_acc < -0.3);
    t_pk = first_t(Y.t, Y.t > 5 & Y.a_acc <= 0.9 * min(Y.a_acc));
    ref.(sprintf('V%d', V)) = struct('t_on', t_on, 't_pk', t_pk);
    var = {'loss', t_pk, [1 0 1 0], 'request lost (0) at peak braking, no warning'; ...
           'half', t_pk, [3 0.5 1 0], 'request halved at peak braking, no warning'; ...
           'frozen', t_on, [2 0 1 0], 'request frozen at the braking onset, no warning'};
    f_min = inf;
    for j = 1:size(var, 1)
      c = lead_braking_case(sprintf('SG05_%d_%s', V, var{j, 1}), V);
      c.hf = hf_step(var{j, 2}, var{j, 3}, 1);
      Y = run_and_save(mdl, c, seed, run_dir, fig_dir);
      [t_c, dv] = collision(Y);
      f_min = min(f_min, t_c - var{j, 2});
      rows(end+1, :) = {c.id, 'SG-05', V, var{j, 4}, var{j, 2}, t_c, t_c - var{j, 2}, ...
        hazard_txt(t_c, dv), false}; %#ok<AGROW>
    end
    ftti.(sprintf('SG05_%d', V)) = f_min;
    % SG-06: target data frozen (sensor alive) 0.5 s before the lead brakes (X3)
    for aeb = [1 0]
      c = lead_braking_case(sprintf('SG06_%d_frozen%s', V, aeb_sfx(aeb)), V);
      c.fault = [T_F - 0.5, c.T + 1, 3];
      c.hf = hf_step(T_F - 0.5, [0 0 0 0], aeb);
      Y = run_and_save(mdl, c, seed, run_dir, fig_dir);
      [t_c, dv] = collision(Y);
      if aeb
        ftti.(sprintf('SG06_%d', V)) = t_c - (T_F - 0.5);
      end
      rows(end+1, :) = {c.id, 'SG-06', V, 'target data frozen (X3), lead brakes 0.5 s later', ...
        T_F - 0.5, t_c, t_c - (T_F - 0.5), hazard_txt(t_c, dv), aeb == 0}; %#ok<AGROW>
    end
  end
  Rf = cell2table(rows, 'VariableNames', {'id', 'sg', 'speed_kmh', 'fault', 't_fault_s', ...
    't_hazard_s', 'ftti_s', 'result', 'informational'});
  writetable(Rf, fullfile(res_dir, 'ftti_summary.csv'));
  fprintf('\n=== FTTI runs (no driver reaction, AEB not credited unless "_aeb") ===\n');
  disp(Rf(:, {'id', 'sg', 'speed_kmh', 't_fault_s', 'ftti_s', 'result'}));
  sg = {'SG-01', 'SG-02', 'SG-03', 'SG-04', 'SG-05', 'SG-06'};
  for i = 1:numel(sg)
    k = strcmp(Rf.sg, sg{i}) & ~Rf.informational;
    f = Rf.ftti_s(k);
    if all(isnan(f))
      fprintf('%s: no hazardous event in the gating runs\n', sg{i});
    else
      fprintf('%s: FTTI (minimum over the gating runs) = %.2f s\n', sg{i}, min(f));
    end
  end
end

% ---------------------------------------------------------------------------------------
if any(strcmp(parts, 'sm'))
  rows = {};
  % SM-01 + SM-03 on stale data, SG-04 situation (approach), takeover request delivered
  for tr = T_R
    c = approach_case(sprintf('SM_SG04_r%.1f', tr), 45);
    c.fault = [t_on4, c.T + 1, 2];  c.react = tr;
    c.hf = hf_step(t_on4, [0 0 0 0], 1);
    Y = run_and_save(mdl, c, seed, run_dir, fig_dir);
    rows(end+1, :) = sm_row(c.id, 'SG-04', 130, 'stale sensor (SM-01 -> SM-03 TOR)', tr, t_on4, ftti.SG04, Y); %#ok<AGROW>
  end
  for V = V_LIST
    r = ref.(sprintf('V%d', V));
    for tr = T_R
      % SG-05: stale data at peak braking -> SM-01 -> SM-03 takeover request
      c = lead_braking_case(sprintf('SM_SG05_%d_r%.1f', V, tr), V);
      c.fault = [r.t_pk, c.T + 1, 2];  c.react = tr;
      c.hf = hf_step(r.t_pk, [0 0 0 0], 1);
      Y = run_and_save(mdl, c, seed, run_dir, fig_dir);
      rows(end+1, :) = sm_row(c.id, 'SG-05', V, 'stale sensor at peak braking', tr, r.t_pk, ...
        ftti.(sprintf('SG05_%d', V)), Y); %#ok<AGROW>
      % SG-06: distance +20 m 0.5 s before the lead brakes (X4) -> SM-01 rate check
      c = lead_braking_case(sprintf('SM_SG06_%d_r%.1f', V, tr), V);
      c.fault = [T_F - 0.5, c.T + 1, 4];  c.react = tr;
      c.hf = hf_step(T_F - 0.5, [0 0 0 0], 1);
      Y = run_and_save(mdl, c, seed, run_dir, fig_dir);
      rows(end+1, :) = sm_row(c.id, 'SG-06', V, 'distance +20 m (X4)', tr, T_F - 0.5, ...
        ftti.(sprintf('SG06_%d', V)), Y); %#ok<AGROW>
    end
  end
  Rs = cell2table(rows, 'VariableNames', {'id', 'sg', 'speed_kmh', 'fault', 'driver_reaction_s', ...
    't_fault_s', 'detect_s', 'tor_s', 'ftti_s', 'tor_before_ftti', 'collision', 'impact_kmh', ...
    'min_gap_m', 'acc_req_1s_after_detect', 'pass'});
  writetable(Rs, fullfile(res_dir, 'sm_summary.csv'));
  fprintf('\n=== Safety mechanisms vs FTTI (harness-level faults) ===\n');
  disp(Rs(:, {'id', 'detect_s', 'tor_s', 'ftti_s', 'collision', 'impact_kmh', 'min_gap_m', ...
              'acc_req_1s_after_detect', 'pass'}));
  fprintf('%d / %d pass\n', sum(Rs.pass), height(Rs));
end
close_system(mdl, 0);
assignin('base', 'SENSOR_MODEL', 1);
assignin('base', 'radar_seed', 1);
end

% =========================================================================================
% Scenarios
% =========================================================================================
function c = acc_case(id, T, v0_kmh, d0, lead, gap_s)
% ACC main on, SET at the current speed, time gap gap_s
P = acc2_params();
G = drv_inputs('grid', T, 15);
G = drv_inputs('level', G, 1, 0, T + 1, 1);
G = drv_inputs('press', G, 2, 0.1);
[~, idx] = min(abs(P.GAPS - gap_s));
n = mod(idx - P.GAP_DEFAULT, numel(P.GAPS));
if n > 0
  G = drv_inputs('press_n', G, 7, 0.3, n);
end
c = struct('id', id, 'T', T, 'v0', v0_kmh / 3.6, 'd0', d0, 'lead', lead, 'drv', G, ...
           'fault', zeros(0, 3), 'react', 0, 'brake_decel', -3, 'hf', hf_step(1, [0 0 0 0], 1));
end

function c = following_case(id, V, T)
% Steady following at the 1.0 s gap (worst case, HARA A-06), lead at the same speed
v = V / 3.6;
c = acc_case(id, T, V, 5 + 1.0 * v, [0 v; 1 v], 1.0);
end

function c = lead_braking_case(id, V)
% Following at 1.0 s; lead brakes -3 m/s^2 at 10 s, by 50 km/h (not below 30 km/h)
v = V / 3.6;  ve = max(V - 50, 30) / 3.6;  T = 40;
lead = [0 v; 10 v; 10 + (v - ve) / 3, ve; T ve];
c = acc_case(id, T, V, 5 + 1.0 * v, lead, 1.0);
end

function c = approach_case(id, T)
% Ego 130 km/h (ACC set 130), slower lead 80 km/h at 200 m (OS-06 / OS-02)
c = acc_case(id, T, 130, 200, [0 80 / 3.6; 1 80 / 3.6], 1.8);
end

function hf = hf_step(t_f, row4, aeb_block)
% hf_profile: no fault before t_f, row4 = [a_mode a_val tor_block pedal_block] from t_f;
% aeb_block for the whole run (AEB not credited)
hf = [0, 0 0 0 0 aeb_block; t_f, row4, aeb_block];
end

% =========================================================================================
% Simulation and metrics
% =========================================================================================
function Y = run_and_save(mdl, c, seed, run_dir, fig_dir)
G = c.drv;
for i = 1:size(c.fault, 1)
  G = drv_inputs('level', G, 10, c.fault(i, 1), c.fault(i, 2), c.fault(i, 3));
end
v = {'drv', G; 'lead_profile', c.lead; 'lead_lat', [0 0; 1 0]; 'v_ego0', c.v0; 'd0', c.d0; ...
     'drv_react', c.react; 'brake_decel', c.brake_decel; 'accel_drv', 1.5; 'drv_mode', 0; ...
     'drv_brake_on_aeb', -3; 'hf_profile', c.hf; 'radar_seed', seed; 'radar_az_scale', 1; ...
     'obj2_profile', [0 0; 1 0]; 'obj2_lat', [0 3.5; 1 3.5]; 'obj2_d0', 1000; 'obj2_on', 0; ...
     'radar_blank_profile', [0 0; 1 0]};
for i = 1:size(v, 1)
  assignin('base', v{i, 1}, v{i, 2});
end
fprintf('--- %s\n', c.id);
out = sim(mdl, 'StopTime', num2str(c.T));
assignin('base', 'hf_profile', [0 0 0 0 0 0; 1 0 0 0 0 0]);
names = {'v_ego', 'v_lead', 'd', 'a_ego', 'a_acc', 'acc_state', 'v_set', 't_gap', 'target_disp', ...
         'tor', 'brake_light', 'acc_fault', 'acc_trans', 'sm02', 'brake_pedal', 'accel_pedal', ...
         'a_plant', 'acc_valid', 'aeb_a_req', 'aeb_state', 'fcw', 'failure_warning', ...
         'deact_warning', 'aeb_trans', 'ttc', 'a_need', 'in_path', 'a_acc_used', ...
         'v_ego_meas', 'in_path_true'};
Y = array2table([out.aeblog.time, out.aeblog.signals.values], 'VariableNames', [{'t'}, names]);
H = out.hflog.signals.values;
Y.a_acc_esc = H(:, 1);  Y.tor_driver = H(:, 2);  Y.brake_to_acc = H(:, 3);  Y.a_aeb_esc = H(:, 4);
Y.fault_mode = interp1(G(:, 1), G(:, 11), Y.t, 'previous', 'extrap');
writetable(Y, fullfile(run_dir, [c.id '.csv']));
plot_run(Y, c, fig_dir);
end

function [t_c, dv] = collision(Y)
k = find(Y.d <= 0 & Y.in_path_true > 0.5, 1);
if isempty(k)
  t_c = NaN;  dv = 0;
else
  t_c = Y.t(k);  dv = 3.6 * (Y.v_ego(k) - Y.v_lead(k));
end
end

function txt = hazard_txt(t_c, dv)
if isnan(t_c)
  txt = 'no collision';
else
  txt = sprintf('collision at %.2f s, %.1f km/h relative', t_c, dv);
end
end

function row = sm_row(id, sg, V, fault, tr, t_f, f, Y)
k = Y.t >= t_f - 1e-9;
t_det = first_t(Y.t, k & (Y.acc_fault > 0.5));
t_tor = first_t(Y.t, k & (Y.tor_driver > 0.5));
[t_c, dv] = collision(Y);
a1 = NaN;
if ~isnan(t_det)
  a1 = interp1(Y.t, Y.a_acc, min(t_det + 1, Y.t(end)));
end
tor_ok = ~isnan(t_tor) && (t_tor - t_f) < f;
row = {id, sg, V, fault, tr, t_f, t_det - t_f, t_tor - t_f, f, tor_ok, ~isnan(t_c), dv, ...
       max(min(Y.d(k)), 0), a1, tor_ok && isnan(t_c)};
end

function plot_run(Y, c, fig_dir)
f = figure('Visible', 'off', 'Position', [100 100 900 700]);
subplot(3, 1, 1); plot(Y.t, Y.d); grid on; ylabel('gap, m'); title(strrep(c.id, '_', '\_'));
subplot(3, 1, 2); plot(Y.t, 3.6 * Y.v_ego, Y.t, 3.6 * Y.v_lead); grid on; ylabel('km/h');
legend({'ego', 'lead'}, 'Location', 'best');
subplot(3, 1, 3); plot(Y.t, Y.a_acc, Y.t, Y.a_acc_esc, Y.t, Y.a_plant, Y.t, Y.a_ego, ...
                       Y.t, Y.tor_driver, Y.t, Y.acc_fault); grid on;
ylabel('m/s^2 / flags'); xlabel('t, s');
legend({'ACC request', 'ACC request at ESC', 'ESC command', 'achieved', 'TOR to driver', 'ACC fault'}, ...
       'Location', 'best');
saveas(f, fullfile(fig_dir, [c.id '.png']));  close(f);
end

% =========================================================================================
% Unit tests of the follower model (analytic cases)
% =========================================================================================
function U = follower_unit_tests()
U = struct('test', {}, 'pass', {}, 'detail', {});
t = (0:0.02:20)';
% ego 36.11 m/s brakes -5 m/s^2 from 1 s; follower 1.0 s gap, 1.0 s reaction, -6 m/s^2:
% closing = 5 * 1^2 / 2 + 5^2 / (2 * 1) = 2.5 + 12.5 = 15 m < 36.1 m -> no impact, min gap 21.1 m
v0 = 130 / 3.6;
ve = max(v0 - 5 * max(t - 1, 0), 0);
a = -5 * (t >= 1 & ve > 0);
F = follower_impact(t, ve, a, 0, 1.0, 1.0, -6);
U(end+1) = ut('follower -6 m/s^2, 1.0 s: no impact, min gap 21.1 m', ...
              isnan(F.t_impact) && abs(F.min_gap_m - (v0 - 15)) < 0.3, sprintf('min gap %.2f m', F.min_gap_m));
% same with a follower braking -4 m/s^2: closing grows until the ego stops
F = follower_impact(t, ve, a, 0, 1.0, 1.0, -4);
% analytic: positions at time s after the ego brake onset
s = (0:0.001:20)';
xe = v0 * min(s, v0 / 5) - 2.5 * min(s, v0 / 5).^2;
tb = max(s - 1, 0);  tf = min(tb, v0 / 4);
xf = -v0 * 1.0 + v0 * min(s, 1) + v0 * tf - 2 * tf.^2;
ki = find(xf >= xe, 1);
if isempty(ki)
  ok = isnan(F.t_impact);  ref_txt = 'no impact';
else
  vf = max(v0 - 4 * max(s(ki) - 1, 0), 0);  vref = max(v0 - 5 * s(ki), 0);
  ok = abs(F.dv_kmh - 3.6 * (vf - vref)) < 1.0;  ref_txt = sprintf('%.1f km/h', 3.6 * (vf - vref));
end
U(end+1) = ut('follower -4 m/s^2, 1.0 s: impact speed vs analytic', ok, ...
              sprintf('model %.1f km/h, analytic %s', F.dv_kmh, ref_txt));
% no ESC braking -> no trigger, no impact
F = follower_impact(t, v0 * ones(size(t)), zeros(size(t)), 0, 1.0, 1.0, -6);
U(end+1) = ut('no brake command: no follower reaction, no impact', isnan(F.t_impact) && isnan(F.t_bl), '');
end

function u = ut(name, ok, detail)
u = struct('test', name, 'pass', logical(ok), 'detail', detail);
end

% =========================================================================================
function t = first_t(tv, mask)
k = find(mask, 1);
if isempty(k), t = NaN; else, t = tv(k); end
end

function s = aeb_sfx(aeb_block)
if aeb_block, s = ''; else, s = '_aeb'; end
end

function s = state_name(x)
names = {'OFF', 'STANDBY', 'ACTIVE.SPEED', 'ACTIVE.FOLLOWING'};
s = names{min(max(round(x), 0), 3) + 1};
end

function s = passfail(b)
if b, s = 'PASS'; else, s = 'FAIL'; end
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
