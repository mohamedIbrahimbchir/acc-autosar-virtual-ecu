% STAGE4_RUN  Run acc_test_harness (Simulink only) on 3 scenarios, save CSV
% logs and plots to results/, and print collision / overshoot / oscillation
% metrics.
%   (a) no lead (lead far away), v_set = 25
%   (b) lead constant 15 m/s, ego starts at 25 m/s, 80 m behind
%   (c) lead at 20 m/s brakes at -4 m/s^2 down to 5 m/s
%
% Usage (from the project folder):  matlab -batch "run('tests/stage4_run.m')"

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'simulink'));
res_dir = fullfile(root, 'results');
if ~exist(res_dir, 'dir')
  mkdir(res_dir);
end

mdl   = 'acc_test_harness';
T_END = 60;
D_MIN = 5;
load_system(mdl);

% t_brake = 10 s, 20 -> 5 m/s at -4 m/s^2 takes 3.75 s
sc = struct( ...
  'name',  {'stage4_a_no_lead', 'stage4_b_slow_lead', 'stage4_c_lead_brakes'}, ...
  'title', {'(a) no lead, v\_set = 25 m/s', ...
            '(b) lead 15 m/s, ego 25 m/s, 80 m behind', ...
            '(c) lead 20 m/s brakes at -4 m/s^2 to 5 m/s'}, ...
  'v_set', {25, 25, 25}, ...
  't_gap', {1.8, 1.8, 1.8}, ...
  'v_ego0',{20, 25, 20}, ...
  'd0',    {1000, 80, D_MIN + 1.8*20}, ...
  'lead_profile', {[0 30; T_END 30], ...
                   [0 15; T_END 15], ...
                   [0 20; 10 20; 13.75 5; T_END 5]});

fprintf('\n%-22s %8s %8s %10s %10s %9s %8s %8s\n', 'scenario', 'collide', 'd_min', ...
        'v_overshoot', 'gap_under', 'a_sign_chg', 'mode_chg', 'crit_s');

for i = 1:numel(sc)
  s = sc(i);
  in = Simulink.SimulationInput(mdl);
  in = in.setModelParameter('StopTime', num2str(T_END));
  in = in.setVariable('v_set', s.v_set);
  in = in.setVariable('t_gap', s.t_gap);
  in = in.setVariable('v_ego0', s.v_ego0);
  in = in.setVariable('d0', s.d0);
  in = in.setVariable('lead_profile', s.lead_profile);
  out = sim(in);
  if ~isempty(out.ErrorMessage)
    error('stage4_run: %s failed: %s', s.name, out.ErrorMessage);
  end

  t = out.acc_log.time;
  Y = out.acc_log.signals.values;
  v_ego = Y(:,1); v_lead = Y(:,2); d = Y(:,3); a_ego = Y(:,4); a_cmd = Y(:,5); status = Y(:,6);
  d_des = D_MIN + s.t_gap * v_ego;

  % --- Metrics ------------------------------------------------------------
  collision  = any(d <= 0);
  v_over     = max(v_ego) - s.v_set;               % > 0 means speed overshoot
  follow     = status >= 1;
  if any(follow)
    gap_under = max(d_des(follow) - d(follow));    % > 0 means closer than d_des
  else
    gap_under = NaN;
  end
  sig = sign(a_cmd(abs(a_cmd) > 0.05));
  a_sign_chg = sum(diff(sig) ~= 0);                % braking <-> accelerating reversals
  mode_chg   = sum(diff(status) ~= 0);
  crit_time  = sum(status == 2) * 0.02;

  fprintf('%-22s %8d %8.2f %10.2f %10.2f %9d %8d %8.2f\n', s.name, collision, min(d), ...
          v_over, gap_under, a_sign_chg, mode_chg, crit_time);

  % --- CSV ----------------------------------------------------------------
  T = table(t, v_ego, v_lead, d, d_des, a_ego, a_cmd, status);
  writetable(T, fullfile(res_dir, [s.name '.csv']));

  % --- Plot ---------------------------------------------------------------
  f = figure('Visible', 'off', 'Position', [100 100 900 950]);

  subplot(4, 1, 1);
  plot(t, v_ego, 'LineWidth', 1.5); hold on;
  plot(t, v_lead, 'LineWidth', 1.5);
  yline(s.v_set, 'k--');
  grid on; ylabel('Speed (m/s)'); legend('v\_ego', 'v\_lead', 'v\_set', 'Location', 'best');
  title(s.title);

  subplot(4, 1, 2);
  plot(t, d, 'LineWidth', 1.5); hold on;
  plot(t, d_des, '--', 'LineWidth', 1.2);
  yline(0, 'r:');
  grid on; ylabel('Distance (m)'); legend('d', 'd\_des', 'Location', 'best');
  if s.d0 > 150
    ylim([0 200]);   % lead far away: zoom on the detection range
  end

  subplot(4, 1, 3);
  plot(t, a_cmd, 'LineWidth', 1.5); hold on;
  plot(t, a_ego, 'LineWidth', 1.2);
  grid on; ylabel('Accel (m/s^2)'); legend('a\_cmd', 'a\_ego', 'Location', 'best');

  subplot(4, 1, 4);
  stairs(t, status, 'LineWidth', 1.5);
  grid on; ylim([-0.2 2.2]); yticks([0 1 2]); yticklabels({'SPEED', 'FOLLOW', 'CRITICAL'});
  xlabel('Time (s)');

  exportgraphics(f, fullfile(res_dir, [s.name '.png']), 'Resolution', 110);
  close(f);
end

fprintf('\nCSV + PNG saved in %s\n', res_dir);
fprintf('collide: 1 = d <= 0 | v_overshoot: max(v_ego)-v_set | gap_under: max(d_des-d) in FOLLOW/CRITICAL\n');
fprintf('a_sign_chg: sign reversals of a_cmd (|a|>0.05) | mode_chg: status switches | crit_s: time in CRITICAL\n');
