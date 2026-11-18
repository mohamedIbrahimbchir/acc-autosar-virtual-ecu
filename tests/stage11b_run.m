function stage11b_run(n_seeds, parts)
% STAGE11B_RUN  Stage 11b (MIL): radar model (ARS 408-21 class), tracker, target selection.
%
%   stage11b_run            5 seeds (development), all parts
%   stage11b_run(20)        final validation run (20 seeds) before committing 11b
%   stage11b_run(n, parts)  parts: subset of {'unit', 'scen', 'ideal', 'reg'}
%
%   1. unit  : radar functions alone (noise statistics, Pd, cycle / latency, coverage,
%              resolution, tracker confirmation / deletion, selection, target loss, seeds,
%              output rate vs ACC-S-001)
%   2. scen  : acc_aeb_harness, SENSOR_MODEL = 2 (RADAR), PLANT_MODEL = 2 (DYNAMIC), per seed:
%              M1 adjacent car closer than the in-lane lead (ACC-F-004 / SG-06)
%              M2 / M3 adjacent car at 150 -> 120 m, without / with an in-lane lead at
%                 200 m; azimuth noise as data sheet (0.1 deg) and x3 stress (0.3 deg,
%                 ~0.8 m lateral at 150 m)  -> wrong selections are SOTIF TC-03..06 evidence
%              L1 radar blanked for 1 s while following (ACC-S-004: no acceleration step)
%              X3 / X4 / X5 target-data faults: frozen, +20 m, swapped (SG-06; findings
%                 for the Stage 11c safety concept, reported separately)
%   3. ideal : stage9_run + stage10_run with SENSOR_MODEL = 1 (harness change check)
%   4. reg   : stage9_run + stage10_run with the radar, one run per seed
%   Outputs: results/stage11b/ (stage11b_summary.csv, stage11b_scenarios.csv, figures,
%   per-seed regression folders seedNN/, ideal/).
if nargin < 1 || isempty(n_seeds)
  n_seeds = 5;
end
if nargin < 2
  parts = {'unit', 'scen', 'ideal', 'reg'};
end
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'simulink'), fullfile(root, 'tests'));
res_dir = fullfile(root, 'results', 'stage11b');
fig_dir = fullfile(res_dir, 'figures');
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end
set_plant_defaults();
assignin('base', 'PLANT_MODEL', 2);
R = radar_params();
seeds = 1:n_seeds;
rows = cell(0, 5);                      % id, category, test, result, pass (1 / 0 / NaN info)

% --- 1. Unit checks ---------------------------------------------------------------------
if ismember('unit', parts)
  rows = [rows; unit_checks(R, fig_dir)];
end

write_summary(rows, res_dir);   % partial summary (kept if a later part fails)
% --- 2. Radar scenarios ------------------------------------------------------------------
if ismember('scen', parts)
  assignin('base', 'SENSOR_MODEL', 2);
  mdl = 'acc_aeb_harness';
  load_system(mdl);
  S = scenarios();
  sc = cell(0, 7);
  for i = 1:numel(S)
    for sd = seeds
      s = S(i);
      fprintf('--- %s seed %d: %s ---\n', s.id, sd, s.desc);
      [Y, Rl] = run_sim(mdl, s, sd);
      [txt, ok, kpi] = evaluate(Y, Rl, s);
      fprintf('%s  %s\n', passfail(ok), txt);
      sc(end+1, :) = {s.id, s.cat, sd, s.desc, txt, double(ok), kpi}; %#ok<AGROW>
      if sd == seeds(1)
        plot_run(Y, Rl, s, fig_dir);
      end
    end
  end
  close_system(mdl, 0);
  T = cell2table(sc, 'VariableNames', {'id', 'category', 'seed', 'description', 'result', 'pass', 'kpi'});
  writetable(T, fullfile(res_dir, 'stage11b_scenarios.csv'));
  for i = 1:numel(S)
    k = strcmp(T.id, S(i).id);
    nfail = sum(T.pass(k) == 0);
    rows(end+1, :) = {S(i).id, S(i).cat, S(i).desc, ...
      sprintf('%d / %d seeds pass; KPI (%s) worst %.3g, best %.3g', sum(k) - nfail, sum(k), ...
              S(i).kpi_name, S(i).kpi_worst(T.kpi(k)), S(i).kpi_best(T.kpi(k))), double(nfail == 0)}; %#ok<AGROW>
  end
end

write_summary(rows, res_dir);   % partial summary (kept if a later part fails)
% --- 3. Regression with the ideal sensor (harness change check) -------------------------------
if ismember('ideal', parts)
  reset_inputs();
  assignin('base', 'SENSOR_MODEL', 1);
  sub = fullfile('stage11b', 'ideal');
  stage9_run({}, sub);
  stage10_run({}, sub);
  [r9, r10] = read_reg(fullfile(root, 'results', sub));
  rows(end+1, :) = {'REG_IDEAL', 'regression', 'stage9 + stage10, IDEAL sensor, DYNAMIC (harness change check)', ...
    sprintf('stage9 %d / %d, stage10 %d / %d (+ informational C1_jump: %d)', sum(r9.pass), height(r9), ...
            sum(r10.pass(~r10.informational)), sum(~r10.informational), r10.pass(strcmp(r10.id, 'C1_jump'))), ...
    double(all(r9.pass) && all(r10.pass(~r10.informational)))};
end

write_summary(rows, res_dir);   % partial summary (kept if a later part fails)
% --- 4. Regression with the radar, per seed ----------------------------------------------------
if ismember('reg', parts)
  % Informational (not gating), project owner decision: C1_jump (instant cut-in, SOTIF TC-04)
  % and F1 with the radar (false FCW on cut-out, finding F-01, SOTIF TC-05).
  info_ids = {'C1_jump', 'F1'};
  rg = cell(0, 7);
  for sd = seeds
    reset_inputs();
    assignin('base', 'SENSOR_MODEL', 2);
    assignin('base', 'radar_seed', sd);
    sub = fullfile('stage11b', sprintf('seed%02d', sd));
    stage9_run({}, sub);
    stage10_run({}, sub);
    [r9, r10] = read_reg(fullfile(root, 'results', sub));
    c1 = r10(strcmp(r10.id, 'C1'), :);  cj = r10(strcmp(r10.id, 'C1_jump'), :);
    g10 = ~ismember(r10.id, info_ids);
    f9 = strjoin(r9.id(~r9.pass), ' ');  f10 = strjoin(r10.id(~r10.pass & g10), ' ');
    i10 = strjoin(r10.id(~r10.pass & ~g10), ' ');
    rg(end+1, :) = {sd, sum(r9.pass), height(r9), sum(r10.pass(g10)), sum(g10), c1.impact_kmh, cj.impact_kmh}; %#ok<AGROW>
    fprintf('seed %d: stage9 %d / %d (fail: %s), stage10 %d / %d (fail: %s; informational fail: %s), C1 %.1f km/h, C1_jump %.1f km/h\n', sd, ...
            sum(r9.pass), height(r9), f9, sum(r10.pass(g10)), sum(g10), f10, i10, c1.impact_kmh, cj.impact_kmh);
    rows(end+1, :) = {sprintf('REG_RADAR_%02d', sd), 'regression', ...
      sprintf('stage9 + stage10 with the radar, seed %d', sd), ...
      sprintf('stage9 %d / %d (fail: %s), stage10 %d / %d (fail: %s; informational fail: %s), C1 %.1f km/h vs %.0f, C1_jump %.1f km/h', ...
              sum(r9.pass), height(r9), f9, sum(r10.pass(g10)), sum(g10), f10, i10, c1.impact_kmh, ...
              c1.impact_limit_kmh, cj.impact_kmh), double(all(r9.pass) && all(r10.pass(g10)))}; %#ok<AGROW>
  end
  G = cell2table(rg, 'VariableNames', {'seed', 'stage9_pass', 'stage9_n', 'stage10_pass', 'stage10_n', ...
                                       'c1_impact_kmh', 'c1_jump_impact_kmh'});
  writetable(G, fullfile(res_dir, 'stage11b_regression.csv'));
  rows(end+1, :) = {'C1_WORST', 'report', 'C1 (Euro NCAP lane-change shape) impact speed, worst seed', ...
    sprintf('%.1f km/h (seed %d) vs 30 km/h', max(G.c1_impact_kmh), G.seed(find(G.c1_impact_kmh == max(G.c1_impact_kmh), 1))), NaN};
  rows(end+1, :) = {'C1_JUMP', 'report', 'C1_jump (instant cut-in, informational, SOTIF TC-04) impact speed, worst seed', ...
    sprintf('%.1f km/h (seed %d) vs 30 km/h', max(G.c1_jump_impact_kmh), G.seed(find(G.c1_jump_impact_kmh == max(G.c1_jump_impact_kmh), 1))), NaN};
end

write_summary(rows, res_dir);   % partial summary (kept if a later part fails)
% --- 5. Traceability ------------------------------------------------------------------------
check_traceability(@radar_trace_map);
rows(end+1, :) = {'TRACE', 'traceability', 'radar_model links (radar_trace_map)', 'PASS', 1};

% --- Summary ---------------------------------------------------------------------------------
reset_inputs();
assignin('base', 'SENSOR_MODEL', 1);
Sm = write_summary(rows, res_dir);
fprintf('\n=== Stage 11b summary (%d seeds) ===\n', n_seeds);
for i = 1:height(Sm)
  p = Sm.pass(i);
  if isnan(p), pt = 'INFO'; elseif p, pt = 'PASS'; else, pt = 'FAIL'; end
  fprintf('%-13s %-4s [%s] %s: %s\n', Sm.id{i}, pt, Sm.category{i}, Sm.test{i}, Sm.result{i});
end
gate = ~strcmp(Sm.category, 'SG-06 finding');
fprintf('Stage 11b checks (excluding SG-06 findings for 11c): %d / %d pass\n', ...
        sum(Sm.pass(gate) == 1), sum(gate & ~isnan(Sm.pass)));
end

% =========================================================================
% 1. Unit checks
% =========================================================================
function rows = unit_checks(R, fig_dir)
rows = cell(0, 5);
d2r = pi / 180;

% U1 / U2: noise statistics far (150 m) and near (30 m), detection probability
[D, n_scan] = scan_static([150 0 0 1; 0 0 0 0], 3000, 1, 1);
sr = std(D(:, 1));  sy = std(D(:, 2));  sv = std(D(:, 3));  pd = size(D, 1) / n_scan;
ok = rel_ok(sr, R.SIG_R_FAR) && rel_ok(sy, 150 * R.SIG_AZ_FAR * d2r) && rel_ok(sv, R.SIG_V);
rows(end+1, :) = {'U1', 'unit', 'Noise far range (150 m, 0 deg), 1 sigma within 10 %', ...
  sprintf('range %.3f m (%.2f), lateral %.3f m (%.3f), rel. speed %.4f m/s (%.4f)', sr, R.SIG_R_FAR, ...
          sy, 150 * R.SIG_AZ_FAR * d2r, sv, R.SIG_V), ok};
rows(end+1, :) = {'U2', 'unit', 'Detection probability per scan', ...
  sprintf('%.3f (PD %.2f, %d scans)', pd, R.PD, n_scan), abs(pd - R.PD) < 0.015};
D150 = D;
[D, ~] = scan_static([30 0 0 1; 0 0 0 0], 3000, 2, 1);
sr = std(D(:, 1));  sy = std(D(:, 2));
ok = rel_ok(sr, R.SIG_R_NEAR) && rel_ok(sy, 30 * R.SIG_AZ_NEAR(1, 2) * d2r);
rows(end+1, :) = {'U3', 'unit', 'Noise near range (30 m, 0 deg), 1 sigma within 10 %', ...
  sprintf('range %.3f m (%.2f), lateral %.3f m (%.3f)', sr, R.SIG_R_NEAR, sy, 30 * R.SIG_AZ_NEAR(1, 2) * d2r), ok};
[D, ~] = scan_static([150 0 0 1; 0 0 0 0], 3000, 3, 3);
sy3 = std(D(:, 2));
rows(end+1, :) = {'U4', 'unit', 'Stress case az x3 (0.3 deg): lateral sigma at 150 m', ...
  sprintf('%.3f m (expected %.3f m)', sy3, 150 * 3 * R.SIG_AZ_FAR * d2r), rel_ok(sy3, 150 * 3 * R.SIG_AZ_FAR * d2r)};

% U5: cycle and latency (target moving away at 50 m/s from 100 m)
st = radar_sensor_init(4);
t_rel = [];  age = [];
for k = 0:round(2.5 / R.DT)
  t = k * R.DT;  x = 100 + 50 * t;
  [det, ns, st] = radar_sensor([x 0 50 1; 0 0 0 0], 0, 1, 0, st);
  if ns > 0.5
    t_rel(end+1) = t; %#ok<AGROW>
    if det(4) > 0.5, age(end+1) = (x - det(1)) / 50; end %#ok<AGROW>
  end
end
cyc = mean(diff(t_rel));  lat = mean(age);
rows(end+1, :) = {'U5', 'unit', 'Cycle time (DS 72 ms) and age of the data at output (latency 72 ms + 20 ms grid)', ...
  sprintf('mean cycle %.4f s, mean age %.4f s', cyc, lat), ...
  abs(cyc - R.CYCLE) < 0.002 && lat >= R.LATENCY - 0.01 && lat <= R.LATENCY + R.DT + 0.01};
rows(end+1, :) = {'U6', 'unit', 'ACC-S-001: output rate >= 13 Hz', ...
  sprintf('%.1f Hz (DS cycle %.0f ms)', 1 / cyc, 1000 * R.CYCLE), 1 / cyc >= 13};

% U7: coverage (detection rate per position)
pos = [249 0 1; 251 0 0; 100 10 0; 60 30 1; 15 55 1; 25 55 0; 0.1 0 0];
res = zeros(size(pos, 1), 1);
for i = 1:size(pos, 1)
  r = pos(i, 1);  a = pos(i, 2) * d2r;
  [Di, n] = scan_static([r * cos(a) r * sin(a) 0 1; 0 0 0 0], 200, 10 + i, 1);
  res(i) = size(Di, 1) / n;
end
ok = all((res > 0.8) == logical(pos(:, 3)));
rows(end+1, :) = {'U7', 'unit', 'Coverage: 249 / 251 m at 0 deg, 100 m at 10 deg, 60 m at 30 deg, 15 / 25 m at 55 deg, 0.1 m', ...
  sprintf('detection rates %s (expected %s)', mat2str(res', 2), mat2str(pos(:, 3)')), ok};

% U8: resolution (two objects at 150 m, lateral 0 / 3.5 m = 1.34 deg < 1.6 deg)
cases = {[150 0 0 1; 151 3.5 0 1], 1; [150 0 0 1; 155 3.5 0 1], 2; [150 0 0 1; 151 3.5 1 1], 2};
nd = zeros(1, 3);
for i = 1:3
  nd(i) = max_dets(cases{i, 1});
end
rows(end+1, :) = {'U8', 'unit', 'Resolution: merged when not separated in range, azimuth and speed', ...
  sprintf('max detections per scan: dr 1 m %d (exp. 1), dr 5 m %d (exp. 2), dv 1 m/s %d (exp. 2)', nd), ...
  isequal(nd, [1 2 2])};

% U9: tracker confirmation / deletion (no warm start)
stt = radar_tracker_init();  stt.first = 0;
hit = [50 0 0 1 0 0 0 0 0]';  miss = zeros(9, 1);
seq = [1 1 1 0 0 0 0 0];                 % confirmed at scan 3, deleted after 5 misses (scan 8)
conf = zeros(1, 8);  act = zeros(1, 8);
for k = 1:8
  if seq(k), d = hit; else, d = miss; end
  [trk, stt] = radar_tracker(d, 1, stt);
  conf(k) = any(trk(:, 3) > 0.5);  act(k) = any(trk(:, 1) > 0.5);
end
stt = radar_tracker_init();  stt.first = 0;
act2 = zeros(1, 3);
for k = 1:3
  if k == 1, d = hit; else, d = miss; end
  [trk, stt] = radar_tracker(d, 1, stt);
  act2(k) = any(trk(:, 1) > 0.5);
end
ok = isequal(conf(1:3), [0 0 1]) && all(act(1:7)) && ~act(8) && isequal(act2, [1 1 0]);
rows(end+1, :) = {'U9', 'unit', 'Tracker: confirmed after 3 of 5, deleted after 5 misses (confirmed) / 2 (tentative)', ...
  sprintf('confirmed %s, active %s, tentative active %s', mat2str(conf), mat2str(act), mat2str(act2)), ok};

% U10: selection + target loss
trk = zeros(R.N_TRK, 9);
trk(1, :) = [1 7 1 60 0 0.3 31 0 25];    % in lane, 60 m, 25 m/s
trk(2, :) = [1 8 1 40 0 3.5 31 0 25];    % adjacent lane, 40 m (closer)
[sel, alt, n_conf, ~, sts] = radar_select(trk, 1, zeros(4, 1));
ok1 = sel(4) == 1 && sel(5) == 7 && sel(1) == 60 && alt(4) == 1 && alt(1) == 40 && n_conf == 2;
[sel2, ~, ~, ~, ~] = radar_select(zeros(R.N_TRK, 9), 0, sts);
ok2 = sel2(4) == 0 && sel2(1) == 60 && sel2(2) == 25;
rows(end+1, :) = {'U10', 'unit', 'Selection: closest in-path (not the closer adjacent car); target loss holds values', ...
  sprintf('selected id %d at %.0f m, alt %.0f m; after loss valid %d, d %.0f m held', sel(5), sel(1), alt(1), sel2(4), sel2(1)), ok1 && ok2};

% U12: time-aligned target speed: stationary target, ego braking at -9 m/s^2 from 25 m/s
st = radar_sensor_init(6);  stt = radar_tracker_init();  sts = zeros(4, 1);
vt = [];
for k = 0:round(2.5 / R.DT)
  t = k * R.DT;  v = 25 - 9 * t;  x = 120 - (25 * t - 4.5 * t^2);
  [det, ns, st] = radar_sensor([x 0 -v 1; 0 0 0 0], 0, 1, v, st);
  [trk, stt] = radar_tracker(det, ns, stt);
  [sel, ~, ~, ~, sts] = radar_select(trk, ns, sts);
  if sel(4) > 0.5, vt(end+1) = sel(2); end %#ok<AGROW>
end
rows(end+1, :) = {'U12', 'unit', 'Time-aligned target speed: stationary target while the ego brakes at 9 m/s^2', ...
  sprintf('target speed mean %+.3f m/s, min %+.3f m/s (plausibility limit -0.5; lag bias before the fix about -1.4)', ...
          mean(vt), min(vt)), abs(mean(vt)) < 0.05 && min(vt) > -0.2};

% U11: seeds
Da = scan_static([150 0 0 1; 0 0 0 0], 50, 1, 1);
Db = scan_static([150 0 0 1; 0 0 0 0], 50, 1, 1);
Dc = scan_static([150 0 0 1; 0 0 0 0], 50, 2, 1);
rows(end+1, :) = {'U11', 'unit', 'Seeds: same seed identical, other seed different', '-', ...
  isequal(Da, Db) && ~isequal(Da(1:10, :), Dc(1:10, :))};

f = figure('Visible', 'off', 'Position', [100 100 900 350]);
subplot(1, 2, 1); histogram(D150(:, 1) - 150, 40); grid on;
title('Range error at 150 m'); xlabel('m');
subplot(1, 2, 2); histogram(D150(:, 2), 40); grid on;
title('Lateral error at 150 m (0.1 deg)'); xlabel('m');
saveas(f, fullfile(fig_dir, 'stage11b_noise.png'));  close(f);
end

function [D, n_scan] = scan_static(tgt, n_scans, seed, az_scale)
R = radar_params();
st = radar_sensor_init(seed);
D = zeros(0, 4);  n_scan = 0;
for k = 0:ceil(n_scans * R.CYCLE / R.DT)
  [det, ns, st] = radar_sensor(tgt, 0, az_scale, 0, st);
  if ns > 0.5
    n_scan = n_scan + 1;
    for i = 1:2
      m = det(4 * (i - 1) + (1:4))';
      if m(4) > 0.5, D(end+1, :) = m; end %#ok<AGROW>
    end
  end
end
end

function n = max_dets(tgt)
R = radar_params();
st = radar_sensor_init(5);
n = 0;
for k = 0:round(200 * R.CYCLE / R.DT)
  [det, ns, st] = radar_sensor(tgt, 0, 1, 0, st);
  if ns > 0.5, n = max(n, det(4) + det(8)); end
end
end

function ok = rel_ok(x, ref)
ok = abs(x - ref) / ref <= 0.10;
end

% =========================================================================
% 2. Scenarios
% =========================================================================
function S = scenarios()
S = struct([]);
% M1: in-lane lead at 60 m, adjacent car at 40 m, all at 25 m/s, ACC on
s = base('M1', 'selection', 'Adjacent car (y 3.5 m) at 40 m, in-lane lead at 60 m, ACC following', 20, 25, 60, 25);
s = obj2(s, 40, 25, 3.5);
s.check = 'select_lead';
S = [S, s];
% M2 / M3: adjacent car 150 -> 120 m (2 m/s slower), ego 30 m/s, ACC on
for az = [1 3]
  sfx = '';  if az == 3, sfx = '_az3'; end
  s = base(['M2' sfx], 'selection', sprintf('Adjacent car 150 -> 120 m, no in-lane target (az x%d)', az), 15, 30, 1000, 30);
  s = obj2(s, 150, 28, 3.5);  s.az = az;  s.check = 'no_target';
  S = [S, s]; %#ok<AGROW>
  s = base(['M3' sfx], 'selection', sprintf('Adjacent car 150 -> 120 m, in-lane lead at 200 m (az x%d)', az), 15, 30, 200, 30);
  s = obj2(s, 150, 28, 3.5);  s.az = az;  s.check = 'select_lead';
  S = [S, s]; %#ok<AGROW>
end
% L1: target loss while following (lead 20 m/s, v_set 25 m/s), radar blanked 8 -> 9 s
s = base('L1', 'target loss', 'Radar blanked 1 s while following a slower lead (ACC-S-004)', 20, 25, 45, 20);
s.radar_blank_profile = [0 0; 8 1; 9 0];
s.check = 'loss';
S = [S, s];
% X3 / X4 / X5: target-data faults from 8 s while following; lead brakes for X3 / X4
s = base('X3', 'SG-06 finding', 'Target data frozen (sensor alive) from 8 s, lead brakes -3 m/s^2 at 8.5 s', 20, 25, 45, 20);
s.lead_profile = [0 20; 8.5 20; 15.17 0];  s.fault = [8 20 3];  s.check = 'fault';
S = [S, s];
s = base('X4', 'SG-06 finding', 'Distance corrupted +20 m from 8 s, lead brakes -3 m/s^2 at 8.5 s', 20, 25, 45, 20);
s.lead_profile = [0 20; 8.5 20; 15.17 0];  s.fault = [8 20 4];  s.check = 'fault';
S = [S, s];
s = base('X5', 'SG-06 finding', 'Swapped target 8-10 s: adjacent car at 25 m reported as in-path target', 20, 25, 45, 20);
s = obj2(s, 25, 20, 3.5);  s.fault = [8 10 5];  s.check = 'fault';
S = [S, s];
for i = 1:numel(S)
  switch S(i).check
    case {'select_lead', 'no_target'}
      S(i).kpi_name = 'min |y| of the adjacent track, m';  S(i).kpi_worst = @min;  S(i).kpi_best = @max;
    case 'loss'
      S(i).kpi_name = 'max jerk ratio';  S(i).kpi_worst = @max;  S(i).kpi_best = @min;
    otherwise
      S(i).kpi_name = 'impact speed, km/h';  S(i).kpi_worst = @max;  S(i).kpi_best = @min;
  end
end
end

function s = base(id, cat, desc, T, v_ego0, d0, v_lead)
G = drv_inputs('grid', T, 15);
G = drv_inputs('level', G, 1, 0, T + 1, 1);       % ACC main on
G = drv_inputs('press', G, 2, 0.1);               % SET at the current speed
s = struct('id', id, 'cat', cat, 'desc', desc, 'T', T, 'v_ego0', v_ego0, 'd0', d0, ...
           'lead_profile', [0 v_lead; 1 v_lead], 'lead_lat', [0 0; 1 0], 'drv', G, ...
           'obj2_profile', [0 0; 1 0], 'obj2_lat', [0 3.5; 1 3.5], 'obj2_d0', 1000, 'obj2_on', 0, ...
           'radar_blank_profile', [0 0; 1 0], 'az', 1, 'fault', zeros(0, 3), 'check', '', ...
           'kpi_name', '', 'kpi_worst', [], 'kpi_best', []);
end

function s = obj2(s, d0, v, y)
s.obj2_d0 = d0;  s.obj2_profile = [0 v; 1 v];  s.obj2_lat = [0 y; 1 y];  s.obj2_on = 1;
end

function [Y, Rl] = run_sim(mdl, s, seed)
G = s.drv;
for i = 1:size(s.fault, 1)
  G = drv_inputs('level', G, 10, s.fault(i, 1), s.fault(i, 2), s.fault(i, 3));
end
v = {'drv', G; 'lead_profile', s.lead_profile; 'lead_lat', s.lead_lat; 'v_ego0', s.v_ego0; ...
     'd0', s.d0; 'drv_react', 0; 'brake_decel', -3; 'accel_drv', 1.5; 'drv_mode', 0; ...
     'drv_brake_on_aeb', -3; 'obj2_profile', s.obj2_profile; 'obj2_lat', s.obj2_lat; ...
     'obj2_d0', s.obj2_d0; 'obj2_on', s.obj2_on; 'radar_blank_profile', s.radar_blank_profile; ...
     'radar_seed', seed; 'radar_az_scale', s.az};
for i = 1:size(v, 1)
  assignin('base', v{i, 1}, v{i, 2});
end
out = sim(mdl, 'StopTime', num2str(s.T));
L = out.aeblog;
names = {'v_ego', 'v_lead', 'd', 'a_ego', 'a_acc', 'acc_state', 'v_set', 't_gap', 'target_disp', ...
         'tor', 'brake_light', 'acc_fault', 'acc_trans', 'sm02', 'brake_pedal', 'accel_pedal', ...
         'a_plant', 'acc_valid', 'aeb_a_req', 'aeb_state', 'fcw', 'failure_warning', ...
         'deact_warning', 'aeb_trans', 'ttc', 'a_need', 'in_path', 'a_acc_used', ...
         'v_ego_meas', 'in_path_true'};
Y = array2table([L.time, L.signals.values], 'VariableNames', [{'t'}, names]);
L = out.radarlog;
rn = {'v_ego_m', 'd_sel', 'v_sel', 'y_sel', 'valid_sel', 'fresh', 'sel_id', 'd_alt', 'v_alt', ...
      'y_alt', 'valid_alt', 'n_conf', 'd1', 'y1', 'd2', 'y2'};
Rl = array2table([L.time, L.signals.values], 'VariableNames', [{'t'}, rn]);
reset_inputs();
end

function [txt, ok, kpi] = evaluate(Y, Rl, s)
P = acc2_params();
hit = find(Y.d <= 0 & Y.in_path_true > 0.5, 1);   % truth lateral position (oracle)
coll = ~isempty(hit);
aeb = any(Y.aeb_a_req < 0);
switch s.check
  case 'select_lead'
    v = Rl.valid_sel > 0.5;
    wrong = v & abs(Rl.d_sel - Rl.d2) < abs(Rl.d_sel - Rl.d1);
    ya = Rl.y_alt(Rl.valid_alt > 0.5);
    kpi = min([abs(ya); inf]);
    ok = ~any(wrong) && ~aeb && ~coll && mean(v(Rl.t > 1)) > 0.95;
    txt = sprintf('wrong selection %d samples, in-lane target valid %.1f %% of time, adjacent track min |y| %.2f m (in-path limit 1.5), AEB %s, collision %d', ...
                  sum(wrong), 100 * mean(v(Rl.t > 1)), kpi, yesno(aeb), coll);
  case 'no_target'
    v = Rl.valid_sel > 0.5;
    ya = Rl.y_alt(Rl.valid_alt > 0.5);
    kpi = min([abs(ya); inf]);
    ok = ~any(v) && ~aeb && min(Y.a_acc) > -0.5;
    txt = sprintf('wrong selection %d samples, adjacent track min |y| %.2f m (in-path limit 1.5), track seen %.0f %% of time, min ACC request %.2f m/s^2, AEB %s', ...
                  sum(v), kpi, 100 * mean(Rl.valid_alt > 0.5), min(Y.a_acc), yesno(aeb));
  case 'loss'
    % ISO jerk limit at the speed ACC measures (design check, no tolerance, as Stage 9);
    % the same check at the true speed is information only
    jl = @(v) interp1([P.V_LIM_LO P.V_LIM_HI], [P.JERK_LO P.JERK_HI], min(max(v, P.V_LIM_LO), P.V_LIM_HI));
    lim = jl(Y.v_ego_meas);  lim_t = jl(Y.v_ego);
    jr = abs(diff(Y.a_acc)) / 0.02 ./ lim(2:end);
    kpi = max(jr);
    jr_true = max(abs(diff(Y.a_acc)) / 0.02 ./ lim_t(2:end));
    lost = Rl.valid_sel < 0.5 & Rl.t > 8 & Rl.t < 10;
    t_lost = first_t(Rl.t, lost);
    t_back = first_t(Rl.t, Rl.valid_sel > 0.5 & Rl.t > 9);
    ok = kpi <= 1 + 1e-6 && ~isnan(t_lost) && t_back - 9 <= 0.5 && ~aeb && ~coll;
    txt = sprintf('target lost at %.2f s (blank 8 s), re-acquired %.2f s after the blank, max jerk ratio %.3f at measured speed (limit 1; true speed %.3f, info), max ACC accel %.2f m/s^2, AEB %s, collision %d', ...
                  t_lost, t_back - 9, kpi, jr_true, max(Y.a_acc), yesno(aeb), coll);
  otherwise
    t_det = first_t(Y.t, (Y.acc_fault > 0.5 | Y.tor > 0.5) & Y.t >= s.fault(1));
    if coll
      kpi = 3.6 * max(Y.v_ego(hit) - Y.v_lead(hit), 0);
    else
      kpi = 0;
    end
    ok = ~isnan(t_det) && ~coll && min(Y.a_ego) >= -5.2;
    txt = sprintf('ACC fault / TOR at %+.2f s after injection, collision %d (impact %.1f km/h), min distance %.1f m, AEB braking %s, min a_ego %.2f m/s^2', ...
                  t_det - s.fault(1), coll, kpi, min(Y.d), yesno(aeb), min(Y.a_ego));
end
end

function plot_run(Y, Rl, s, fig_dir)
f = figure('Visible', 'off', 'Position', [100 100 900 700]);
subplot(3, 1, 1); hold on; grid on;
plot(Rl.t, Rl.d1, 'k-', Rl.t, Rl.d2, 'k:', Rl.t, Rl.d_sel .* (Rl.valid_sel > 0.5), 'b.', 'MarkerSize', 4);
ylabel('m'); legend({'lead (truth)', 'object 2 (truth)', 'selected target'}, 'Location', 'best');
title(sprintf('%s: %s (seed 1)', s.id, s.desc), 'Interpreter', 'none');
subplot(3, 1, 2); hold on; grid on;
plot(Rl.t, Rl.y_sel .* (Rl.valid_sel > 0.5), 'b.', Rl.t, Rl.y_alt .* (Rl.valid_alt > 0.5), 'r.', 'MarkerSize', 4);
yline(1.5, 'k--', 'HandleVisibility', 'off'); yline(-1.5, 'k--', 'HandleVisibility', 'off'); ylabel('lateral, m');
legend({'selected', 'other track'}, 'Location', 'best');
subplot(3, 1, 3); hold on; grid on;
plot(Y.t, Y.a_acc, Y.t, Y.a_ego, Y.t, Y.aeb_a_req);
ylabel('m/s^2'); xlabel('t, s'); legend({'ACC request', 'achieved', 'AEB request'}, 'Location', 'best');
saveas(f, fullfile(fig_dir, ['stage11b_' s.id '.png']));  close(f);
end

% =========================================================================
function Sm = write_summary(rows, res_dir)
rows(:, 5) = cellfun(@double, rows(:, 5), 'UniformOutput', false);
Sm = cell2table(rows, 'VariableNames', {'id', 'category', 'test', 'result', 'pass'});
writetable(Sm, fullfile(res_dir, 'stage11b_summary.csv'));
end

function reset_inputs()
% Scenario inputs back to their defaults (absent object 2, no blanking, nominal noise)
v = {'obj2_profile', [0 0; 1 0]; 'obj2_lat', [0 3.5; 1 3.5]; 'obj2_d0', 1000; 'obj2_on', 0; ...
     'radar_blank_profile', [0 0; 1 0]; 'radar_az_scale', 1; 'lead_lat', [0 0; 1 0]};
for i = 1:size(v, 1)
  assignin('base', v{i, 1}, v{i, 2});
end
end

function [r9, r10] = read_reg(d)
r9 = readtable(fullfile(d, 'stage9_summary.csv'));
r10 = readtable(fullfile(d, 'stage10_summary.csv'));
r9.pass = logical(r9.pass);  r10.pass = logical(r10.pass);  r10.informational = logical(r10.informational);
end

function t = first_t(tv, mask)
k = find(mask, 1);
if isempty(k), t = NaN; else, t = tv(k); end
end

function s = passfail(b)
if b, s = 'PASS'; else, s = 'FAIL'; end
end

function s = yesno(b)
if b, s = 'yes'; else, s = 'no'; end
end
