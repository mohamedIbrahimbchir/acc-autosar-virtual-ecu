function stage6_report()
% STAGE6_REPORT  Plots and summary of the Stage 6 runs.
%   For every scenario of stage6_scenarios that has results/<log_name>.csv:
%     results/<log_name>.png  (speeds + v_set, distance vs d_des, accel, mode)
%   S6 runs (different t_gap) are also compared on results/stage6_S6_tgap_compare.png
%   results/stage6_summary.csv, one row per run:
%     collision        any d <= 0
%     min_distance_m   min d
%     max_gap_error_m  max(d_des - d) while FOLLOW/CRITICAL (> 0: closer than desired)
%     max_decel_mps2   -min(a_ego)
%     max_v_over_set   max(v_ego - v_set), ignoring 5 s after any v_set decrease
%     t_speed_s, t_follow_s, t_critical_s, t_waiting_s   time per mode
%     t_exit_critical_s  time CRITICAL ended (NaN if never CRITICAL)
%     t_follow_after_crit_s  first FOLLOW sample after CRITICAL ended (recovery)
%     settling_time_s  end of the last interval out of the steady band
%                      (SPEED: |v_ego - v_set| > 0.3 m/s; FOLLOW: |d - d_des| > 1 m
%                      or |v_ego - v_lead| > 0.3 m/s); NaN = not settled at the end
%     cmd_valid_pct    steps with a fresh /acc/command
%     run_valid        cmd_valid_pct >= 99 (otherwise the metrics are not meaningful)

D_MIN = 5;  D_DETECT = 150;  V_TOL = 0.3;  D_TOL = 1.0;
VSET_DROP_IGNORE = 5;   % s, ignored in max_v_over_set after a v_set decrease
MIN_VALID_PCT = 99;

root    = fileparts(fileparts(mfilename('fullpath')));
res_dir = fullfile(root, 'results');
S = stage6_scenarios();

rows = {};
s6 = {};
for i = 1:numel(S)
  s = S(i);
  csv_file = fullfile(res_dir, [s.log_name '.csv']);
  if ~exist(csv_file, 'file')
    fprintf('stage6_report: %s skipped (no %s)\n', s.id, [s.log_name '.csv']);
    continue;
  end
  T = readtable(csv_file);
  t = T.t;
  dt = median(diff(t));
  v_set = hold_profile(s.v_set_profile, t);
  t_gap = hold_profile(s.t_gap_profile, t);
  d_des = D_MIN + t_gap .* T.v_ego;
  st = T.status;

  % --- Metrics ------------------------------------------------------------
  following = st >= 1;
  if any(following)
    gap_err = max(d_des(following) - T.distance(following));
  else
    gap_err = NaN;
  end
  out_band = (~following & abs(T.v_ego - v_set) > V_TOL) | ...
             (following & (abs(T.distance - d_des) > D_TOL | abs(T.v_ego - T.v_lead) > V_TOL));
  last_out = find(out_band, 1, 'last');
  if isempty(last_out)
    settle = 0;
  elseif last_out == numel(t)
    settle = NaN;
  else
    settle = t(last_out + 1);
  end

  P = s.v_set_profile;
  keep = true(size(t));
  for td = P(find(diff(P(:, 2)) < 0) + 1, 1)'
    keep(t >= td & t < td + VSET_DROP_IGNORE) = false;
  end
  v_over = max(T.v_ego(keep) - v_set(keep));

  last_crit = find(st == 2, 1, 'last');
  if isempty(last_crit)
    t_exit_crit = NaN;
    t_follow_after = NaN;
  else
    t_exit_crit = t(min(last_crit + 1, numel(t)));
    k = find(st == 1 & (1:numel(t))' > last_crit, 1);
    if isempty(k)
      t_follow_after = NaN;
    else
      t_follow_after = t(k);
    end
  end

  valid_pct = 100 * mean(T.cmd_valid);
  rows(end+1, :) = {s.id, s.name, s.t_gap_profile(1, 2), any(T.distance <= 0), ...
    min(T.distance), gap_err, -min(T.a_ego), v_over, ...
    dt * sum(st == 0), dt * sum(st == 1), dt * sum(st == 2), dt * sum(st == -1), ...
    t_exit_crit, t_follow_after, settle, valid_pct, valid_pct >= MIN_VALID_PCT}; %#ok<AGROW>

  % --- Per-scenario plot -----------------------------------------------------
  f = figure('Visible', 'off', 'Position', [100 100 900 950]);
  subplot(4, 1, 1);
  plot(t, T.v_ego, 'LineWidth', 1.5); hold on;
  plot(t, T.v_lead, 'LineWidth', 1.5);
  plot(t, v_set, 'k--');
  grid on; ylabel('Speed (m/s)'); legend('v\_ego', 'v\_lead', 'v\_set', 'Location', 'best');
  title(sprintf('%s: %s', s.id, strrep(s.name, '_', '\_')));

  subplot(4, 1, 2);
  plot(t, T.distance, 'LineWidth', 1.5); hold on;
  plot(t, d_des, '--', 'LineWidth', 1.2);
  plot(t, 0.5 * d_des, ':', 'LineWidth', 1.0);
  yline(D_DETECT, 'k:'); yline(0, 'r:');
  grid on; ylabel('Distance (m)');
  legend('d', 'd\_des', 'CRITICAL (0.5 d\_des)', 'detection 150 m', 'Location', 'best');
  % Always show the detection line; cap far-away leads at 2x the range
  ylim([0, min(1.1 * max([T.distance; D_DETECT]), 2 * D_DETECT)]);

  subplot(4, 1, 3);
  plot(t, T.a_cmd, 'LineWidth', 1.5); hold on;
  plot(t, T.a_ego, 'LineWidth', 1.2);
  grid on; ylabel('Accel (m/s^2)'); legend('a\_cmd', 'a\_ego', 'Location', 'best');

  subplot(4, 1, 4);
  stairs(t, st, 'LineWidth', 1.5);
  grid on; ylim([-1.2 2.2]); yticks([-1 0 1 2]);
  yticklabels({'WAITING', 'SPEED', 'FOLLOW', 'CRITICAL'}); xlabel('Time (s)');

  exportgraphics(f, fullfile(res_dir, [s.log_name '.png']), 'Resolution', 110);
  close(f);

  if strcmp(s.group, 'S6')
    s6(end+1, :) = {s.t_gap_profile(1, 2), t, T.v_ego, T.distance, d_des}; %#ok<AGROW>
  end
end

if isempty(rows)
  fprintf('stage6_report: no logs found in %s\n', res_dir);
  return;
end

% --- Summary CSV -----------------------------------------------------------
R = cell2table(rows, 'VariableNames', {'scenario', 'description', 't_gap_s', 'collision', ...
  'min_distance_m', 'max_gap_error_m', 'max_decel_mps2', 'max_v_over_set', ...
  't_speed_s', 't_follow_s', 't_critical_s', 't_waiting_s', 't_exit_critical_s', ...
  't_follow_after_crit_s', 'settling_time_s', 'cmd_valid_pct', 'run_valid'});
writetable(R, fullfile(res_dir, 'stage6_summary.csv'));
disp(R(:, [1 3:end]));
fprintf('stage6_report: summary -> %s\n', fullfile(res_dir, 'stage6_summary.csv'));

% --- S6 t_gap comparison ----------------------------------------------------
if size(s6, 1) >= 2
  f = figure('Visible', 'off', 'Position', [100 100 900 700]);
  subplot(2, 1, 1); hold on;
  for i = 1:size(s6, 1)
    plot(s6{i, 2}, s6{i, 3}, 'LineWidth', 1.5, 'DisplayName', sprintf('t\\_gap = %.1f s', s6{i, 1}));
  end
  grid on; ylabel('v\_ego (m/s)'); legend('Location', 'best');
  title('S6: constant lead 20 m/s, different time gaps');

  subplot(2, 1, 2); hold on;
  ax = gca;
  for i = 1:size(s6, 1)
    c = ax.ColorOrder(mod(i - 1, size(ax.ColorOrder, 1)) + 1, :);
    plot(s6{i, 2}, s6{i, 4}, 'Color', c, 'LineWidth', 1.5, ...
         'DisplayName', sprintf('d, t\\_gap = %.1f s', s6{i, 1}));
    plot(s6{i, 2}, s6{i, 5}, '--', 'Color', c, 'LineWidth', 1.0, ...
         'DisplayName', sprintf('d\\_des, t\\_gap = %.1f s', s6{i, 1}));
  end
  grid on; ylabel('Distance (m)'); xlabel('Time (s)'); legend('Location', 'best');
  exportgraphics(f, fullfile(res_dir, 'stage6_S6_tgap_compare.png'), 'Resolution', 110);
  close(f);
end
end

function v = hold_profile(P, t)
% Piecewise-constant profile (same semantics as the Simulink Flat lookup).
k = discretize(t, [P(:, 1); inf]);
k(isnan(k)) = 1;
v = P(k, 2);
end
