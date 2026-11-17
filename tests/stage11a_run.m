function stage11a_run()
% STAGE11A_RUN  Stage 11a: dynamic vehicle model (vehicle_model.slx), MIL.
%   1. Plant checks on vehicle_model alone (external inputs), against hand calculations:
%      P1 coast-down, P2 full braking (dead time, lag, 9 m/s^2), P3 full throttle
%      (force and power limit), P4 AEB -9 m/s^2 path unlimited, P5 5 % slope with
%      a_cmd = 0 (ESC feed-forward holds the speed)
%   2. C-01 / ACC-V-004 on acc_aeb_harness (DYNAMIC): ACC active, ACC output forced to
%      -9 m/s^2 at 50, 90, 130 km/h; ACHIEVED deceleration (vehicle model output a):
%      <= 5.0 m/s^2 averaged over 0.5 s and <= 5.2 m/s^2 instantaneous.
%      Informative: 130 km/h with a degraded ESC road-load estimate (50 % and 0 %).
%   3. Full regression on DYNAMIC: stage9_run + stage10_run (results in
%      results/stage11a/), traceability; C1 impact speed reported (no tuning).
% Outputs: results/stage11a/stage11a_summary.csv, plant_checks.png, c01_decel.png
% Usage:  matlab -batch "addpath('tests'); stage11a_run"

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'simulink'), fullfile(root, 'tests'));
res_dir = fullfile(root, 'results', 'stage11a');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
V = vehicle_params();
assignin('base', 'PLANT_MODEL', 2);
assignin('base', 'slope_profile', [0 0; 1 0]);
assignin('base', 'veh_est_aero', 1);
assignin('base', 'veh_est_roll', 1);

rows = {};
f = figure('Visible', 'off', 'Position', [100 100 1000 900]);
tl = tiledlayout(f, 3, 2, 'TileSpacing', 'compact');
title(tl, 'Stage 11a plant checks (vehicle\_model, DYNAMIC)', 'FontWeight', 'bold');

% --- P1 coast-down from 100 km/h (no ESC feed-forward, a_cmd = 0) ----------------------
v0 = 100 / 3.6;  T = 20;
[t, Y] = run_plant(T, v0, @(t) zeros(1, 8), [0 0]);
v_ref = v0;  vr = zeros(size(t));  vr(1) = v0;
for k = 2:numel(t)                                    % independent Euler integration
  a_k = -(0.5 * V.RHO * V.CDA * v_ref^2 + V.CRR * V.M * V.G) / V.M;
  v_ref = max(v_ref + a_k * V.DT, 0);
  vr(k) = v_ref;
end
err = max(abs(Y(:, 1) - vr));
a0 = (0.5 * V.RHO * V.CDA * v0^2 + V.CRR * V.M * V.G) / V.M;
rows(end+1, :) = {'P1', 'Coast-down from 100 km/h', sprintf('decel at start %.3f m/s^2 (hand calc. %.3f), max |v - v_ref| %.4f m/s over %g s', ...
                  -Y(2, 3), a0, err, T), err < 0.01 && abs(-Y(2, 3) - a0) < 0.01};
ax = nexttile(tl);  plot(ax, t, Y(:, 1) * 3.6, t, vr * 3.6, '--', 'LineWidth', 1.3);
title(ax, 'P1 coast-down'); ylabel(ax, 'v (km/h)'); legend(ax, 'model', 'hand calc.'); grid(ax, 'on');

% --- P2 full braking from 100 km/h (driver brake -9 m/s^2 at t = 0.5 s) -------------------
v0 = 100 / 3.6;  T = 6;  t_cmd = 0.5;
[t, Y] = run_plant(T, v0, @(t) [0 0 t >= t_cmd 0 -9 0 0 0], [1 1]);
k_cmd = find(t >= t_cmd - 1e-9, 1);
k_on = find(Y(:, 3) < -0.5, 1);
dead = t(k_on) - t_cmd;
peak = -min(Y(:, 3));
k_stop = find(Y(:, 1) <= 1e-3, 1);
s_stop = Y(k_stop, 2) - Y(k_cmd, 2);
s_hand = v0 * (V.T_DEAD_BR + V.TAU_BR) + v0^2 / (2 * V.A_BR_MAX);
ok = dead >= V.T_DEAD_BR - 1e-9 && dead <= V.T_DEAD_BR + 0.1 && abs(peak - V.A_BR_MAX) < 0.1 && ...
     abs(s_stop - s_hand) / s_hand < 0.05;
rows(end+1, :) = {'P2', 'Full braking from 100 km/h', sprintf(['response after %.2f s (dead time %.2f s), peak %.2f m/s^2, ' ...
                  'stopping distance %.1f m (hand calc. %.1f m)'], dead, V.T_DEAD_BR, peak, s_stop, s_hand), ok};
ax = nexttile(tl);  plot(ax, t, Y(:, 3), 'LineWidth', 1.3); hold(ax, 'on'); xline(ax, t_cmd, 'k:');
title(ax, 'P2 full braking'); ylabel(ax, 'a (m/s^2)'); grid(ax, 'on');

% --- P3 full throttle from 20 km/h (driver accelerator, demand above the limits) ----------
v0 = 20 / 3.6;  T = 40;
[t, Y] = run_plant(T, v0, @(t) [0 0 0 1 0 5 0 0], [1 1]);
chk = [10 30];
dev = zeros(size(chk));
for i = 1:numel(chk)
  k = find(Y(:, 1) >= chk(i), 1);
  v = Y(k, 1);
  a_hand = (min(V.F_MAX, V.P_MAX / v) - 0.5 * V.RHO * V.CDA * v^2 - V.CRR * V.M * V.G) / V.M;
  dev(i) = abs(Y(k, 3) - a_hand) / a_hand;
  hand(i) = a_hand; got(i) = Y(k, 3); %#ok<AGROW>
end
rows(end+1, :) = {'P3', 'Full throttle from 20 km/h (force / power limit)', sprintf(['a at 10 m/s: %.2f (hand calc. %.2f, force limit); ' ...
                  'a at 30 m/s: %.2f (hand calc. %.2f, power limit)'], got(1), hand(1), got(2), hand(2)), all(dev < 0.03)};
ax = nexttile(tl);  plot(ax, Y(:, 1) * 3.6, Y(:, 3), 'LineWidth', 1.3);
title(ax, 'P3 full throttle'); xlabel(ax, 'v (km/h)'); ylabel(ax, 'a (m/s^2)'); grid(ax, 'on');

% --- P4 AEB path unlimited: a_aeb = -9 m/s^2 at 90 km/h ------------------------------------
v0 = 90 / 3.6;  T = 5;
[t, Y] = run_plant(T, v0, @(t) [0 -9 * (t >= 0.5) 0 0 0 0 0 0], [1 1]);
peak = -min(Y(:, 3));
rows(end+1, :) = {'P4', 'AEB request -9 m/s^2 (not limited by the ESC)', sprintf('peak achieved %.2f m/s^2', peak), peak > 8.9};
ax = nexttile(tl);  plot(ax, t, Y(:, 3), 'LineWidth', 1.3);
title(ax, 'P4 AEB -9 m/s^2'); ylabel(ax, 'a (m/s^2)'); grid(ax, 'on');

% --- P5 5 % slope step at 90 km/h with a_cmd = 0 -------------------------------------------
% The ESC feed-forward adds the grade force at once, but it reaches the wheels through the
% powertrain lag: speed loss = g sin(theta) tau_pt (no speed feedback with a_cmd = 0).
v0 = 90 / 3.6;  T = 15;  th = atan(0.05);
[t, Y] = run_plant(T, v0, @(t) [0 0 0 0 0 0 0 th * (t >= 1)], [1 1]);
dv = max(v0 - Y(:, 1));
dv_hand = V.G * sin(th) * V.TAU_PT;
dv_pre = max(abs(Y(t < 1, 1) - v0));
rows(end+1, :) = {'P5', '5 % uphill slope step, ACC request 0 (ESC feed-forward through the powertrain lag)', ...
                  sprintf('speed loss %.3f m/s (hand calc. g sin(th) tau_pt = %.3f m/s), deviation before the step %.4f m/s', ...
                          dv, dv_hand, dv_pre), abs(dv - dv_hand) / dv_hand <= 0.10 && dv_pre < 1e-3};
ax = nexttile(tl);  plot(ax, t, Y(:, 1) * 3.6, 'LineWidth', 1.3);
title(ax, 'P5 5 % slope'); ylabel(ax, 'v (km/h)'); xlabel(ax, 'Time (s)'); grid(ax, 'on');
exportgraphics(f, fullfile(res_dir, 'plant_checks.png'), 'Resolution', 110);
close(f);

% --- 2. C-01 / ACC-V-004: ACC forced to -9 m/s^2, achieved deceleration -------------------
mdl = 'acc_aeb_harness';
load_system(mdl);
f = figure('Visible', 'off', 'Position', [100 100 900 500]);
ax = axes(f); hold(ax, 'on');
cases = {50, [1 1], 'nominal'; 90, [1 1], 'nominal'; 130, [1 1], 'nominal'; ...
         130, [0.5 0.5], 'estimate 50 % (informative)'; 130, [0 0], 'no estimate (informative)'};
c01_ok = true;
for i = 1:size(cases, 1)
  v_kmh = cases{i, 1};  est = cases{i, 2};
  assignin('base', 'veh_est_aero', est(1));
  assignin('base', 'veh_est_roll', est(2));
  Y = run_c01(mdl, v_kmh / 3.6);
  k = Y.t >= 5 & Y.t <= 8.5;
  a_inst = -min(Y.a(k));
  a_avg = -min(movmean(Y.a(k), round(0.5 / V.DT)));
  ok = a_avg <= 5.0 + 1e-6 && a_inst <= 5.2 + 1e-6;
  informative = contains(cases{i, 3}, 'informative');
  if ~informative
    c01_ok = c01_ok && ok;
  end
  rows(end+1, :) = {sprintf('C01_%d%s', v_kmh, ternary(informative, sprintf('_est%.0f', 100 * est(1)), '')), ...
    sprintf('ACC forced to -9 m/s^2 at %d km/h, %s', v_kmh, cases{i, 3}), ...
    sprintf('achieved: max %.2f m/s^2 instantaneous, %.2f m/s^2 over 0.5 s; ESC output min %.2f', ...
            a_inst, a_avg, min(Y.a_acc_used(k))), ternary(informative, NaN, ok)}; %#ok<AGROW>
  plot(ax, Y.t, Y.a, 'LineWidth', 1.2, 'DisplayName', sprintf('%d km/h, %s', v_kmh, cases{i, 3}));
end
assignin('base', 'veh_est_aero', 1);
assignin('base', 'veh_est_roll', 1);
yline(ax, -5.0, 'k--', 'DisplayName', '-5.0 (0.5 s average limit)');
yline(ax, -5.2, 'k:', 'DisplayName', '-5.2 (instantaneous limit)');
xlim(ax, [4 9.5]); grid(ax, 'on'); legend(ax, 'Location', 'southwest');
xlabel(ax, 'Time (s)'); ylabel(ax, 'Achieved acceleration (m/s^2)');
title(ax, 'C-01 / ACC-V-004: ACC request forced to -9 m/s^2 from t = 5 s to 8 s');
exportgraphics(f, fullfile(res_dir, 'c01_decel.png'), 'Resolution', 110);
close(f);
close_system(mdl, 0);

rows(:, 4) = cellfun(@double, rows(:, 4), 'UniformOutput', false);   % 1 pass, 0 fail, NaN info
S = cell2table(rows, 'VariableNames', {'id', 'test', 'result', 'pass'});
fprintf('\n=== Stage 11a plant and C-01 checks ===\n');
for i = 1:height(S)
  p = S.pass(i);
  if isnan(p), ptxt = 'INFO'; elseif p, ptxt = 'PASS'; else, ptxt = 'FAIL'; end
  fprintf('%-14s %-4s %s: %s\n', S.id{i}, ptxt, S.test{i}, S.result{i});
end
fprintf('C-01 (nominal estimate, 50 / 90 / 130 km/h): %s\n', ternary(c01_ok, 'PASS', 'FAIL'));

% --- 3. Full regression on DYNAMIC --------------------------------------------------------
stage9_run({}, 'stage11a');
stage10_run({}, 'stage11a');
R9 = readtable(fullfile(res_dir, 'stage9_summary.csv'));
R10 = readtable(fullfile(res_dir, 'stage10_summary.csv'));
c1 = R10(strcmp(R10.id, 'C1'), :);
fprintf('\n=== Stage 11a regression (DYNAMIC) ===\n');
fprintf('stage9_run : %d / %d pass\n', sum(R9.pass), height(R9));
fprintf('stage10_run: %d / %d pass\n', sum(R10.pass), height(R10));
fprintf('C1 re-check: relative impact speed %.1f km/h vs limit %.0f km/h (Stage 10, kinematic: 29.3 km/h) -> margin %.1f km/h\n', ...
        c1.impact_kmh, c1.impact_limit_kmh, c1.impact_limit_kmh - c1.impact_kmh);
fprintf('(C1 is reported only; no tuning in this step.)\n');

S(end+1, :) = {'REG9', 'stage9_run on DYNAMIC', sprintf('%d / %d pass', sum(R9.pass), height(R9)), double(all(R9.pass))};
S(end+1, :) = {'REG10', 'stage10_run on DYNAMIC', sprintf('%d / %d pass', sum(R10.pass), height(R10)), double(all(R10.pass))};
S(end+1, :) = {'C1', 'C1 impact speed re-check (report)', sprintf('%.1f km/h vs %.0f km/h', c1.impact_kmh, c1.impact_limit_kmh), NaN};
writetable(S, fullfile(res_dir, 'stage11a_summary.csv'));
end

% =========================================================================
function [t, Y] = run_plant(T, v0, u_fun, est)
% Simulate vehicle_model alone; u_fun(t) -> 1x8 inputs
% [a_acc a_aeb brake_pedal accel_pedal a_brake a_accel acc_force slope].
V = vehicle_params();
t = (0:V.DT:T)';
U = zeros(numel(t), 8);
for k = 1:numel(t)
  U(k, :) = u_fun(t(k));
end
in = Simulink.SimulationInput('vehicle_model');
in = in.setExternalInput([t U]);
in = in.setModelParameter('StopTime', num2str(T), 'SaveOutput', 'on', 'OutputSaveName', 'yout', ...
                          'SaveFormat', 'Array', 'SaveTime', 'on', 'TimeSaveName', 'tout');
in = in.setVariable('v_ego0', v0);
in = in.setVariable('veh_est_aero', est(1));
in = in.setVariable('veh_est_roll', est(2));
out = sim(in);
t = out.tout;
Y = out.yout;                     % v x a a_cmd a_acc_used
end

function Y = run_c01(mdl, v0)
% ACC active cruising (no target), ACC output forced to -9 m/s^2 from 5 s to 8 s.
T = 10;
G = drv_inputs('grid', T, 15);
G = drv_inputs('level', G, 1, 0, T, 1);
G = drv_inputs('press', G, 2, 0.1);
G = drv_inputs('level', G, 15, 5, 8, 1);
vars = struct('drv', G, 'lead_profile', [0 40; 1 40], 'lead_lat', [0 0; 1 0], 'v_ego0', v0, ...
              'd0', 1000, 'drv_react', 0, 'brake_decel', -3, 'accel_drv', 1.5, 'drv_mode', 0, ...
              'drv_brake_on_aeb', -3);
fn = fieldnames(vars);
for i = 1:numel(fn)
  assignin('base', fn{i}, vars.(fn{i}));
end
out = sim(mdl, 'StopTime', num2str(T));
L = out.aeblog;
Y = table(L.time, L.signals.values(:, 1), L.signals.values(:, 4), L.signals.values(:, 28), ...
          'VariableNames', {'t', 'v', 'a', 'a_acc_used'});
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
