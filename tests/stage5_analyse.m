% STAGE5_ANALYSE  Analyse results/stage5_log.csv (Webots <-> ROS 2 <-> Simulink).
%   Plots speeds, distance vs d_des, a_cmd / a_ego and ACC status, saves
%   results/stage5_analysis.png and prints collision / min distance /
%   steady-state gap checks.

T_GAP  = 1.8;    % s, must match t_gap used in Simulink
D_MIN  = 5;      % m
V_SET  = 25;     % m/s
GAP_TOL = 1.0;   % m,   steady-state |d - d_des|
VEL_TOL = 0.3;   % m/s, steady-state |v_ego - v_lead|

% Steady-state windows: end of each constant-lead phase (20, 25, 15 m/s)
WIN = [15 20; 35 40; 55 60];

root = fileparts(fileparts(mfilename('fullpath')));
res_dir = fullfile(root, 'results');
T = readtable(fullfile(res_dir, 'stage5_log.csv'));

t = T.t;
d_des = D_MIN + T_GAP * T.v_ego;

% --- Plot ----------------------------------------------------------------
f = figure('Visible', 'off', 'Position', [100 100 900 950]);

subplot(4, 1, 1);
plot(t, T.v_ego, 'LineWidth', 1.5); hold on;
plot(t, T.v_lead, 'LineWidth', 1.5);
yline(V_SET, 'k--');
grid on; ylabel('Speed (m/s)'); legend('v\_ego', 'v\_lead', 'v\_set', 'Location', 'best');
title('Stage 5 closed loop: Webots \leftrightarrow ROS 2 \leftrightarrow Simulink');

subplot(4, 1, 2);
plot(t, T.distance, 'LineWidth', 1.5); hold on;
plot(t, d_des, '--', 'LineWidth', 1.2);
yline(0, 'r:');
grid on; ylabel('Distance (m)'); legend('d', 'd\_des', 'Location', 'best');

subplot(4, 1, 3);
plot(t, T.a_cmd, 'LineWidth', 1.5); hold on;
plot(t, T.a_ego, 'LineWidth', 1.2);
grid on; ylabel('Accel (m/s^2)'); legend('a\_cmd', 'a\_ego', 'Location', 'best');

subplot(4, 1, 4);
stairs(t, T.status, 'LineWidth', 1.5); hold on;
stairs(t, T.cmd_valid - 1.5, 'LineWidth', 1);
grid on; ylim([-1.7 2.2]); yticks([-1 0 1 2]);
yticklabels({'WAITING', 'SPEED', 'FOLLOW', 'CRITICAL'});
legend('status', 'cmd\_valid (-0.5 = ok, -1.5 = lost)', 'Location', 'best');
xlabel('Time (s)');

png = fullfile(res_dir, 'stage5_analysis.png');
exportgraphics(f, png, 'Resolution', 110);
close(f);

% --- Checks --------------------------------------------------------------
[dmin, imin] = min(T.distance);
fprintf('\n=== Stage 5 analysis (%d samples, t = %.2f .. %.2f s) ===\n', height(T), t(1), t(end));
fprintf('collision (d <= 0)       : %s\n', yesno(any(T.distance <= 0)));
fprintf('min distance             : %.2f m at t = %.2f s (d_des there %.2f m)\n', ...
        dmin, t(imin), d_des(imin));
fprintf('max d_des - d            : %.2f m\n', max(d_des - T.distance));
fprintf('commands valid           : %.1f %% of steps (lost at %d steps)\n', ...
        100 * mean(T.cmd_valid), sum(T.cmd_valid == 0));
fprintf('time in SPEED/FOLLOW/CRIT: %.1f / %.1f / %.1f s, WAITING (-1): %.1f s\n', ...
        0.02 * sum(T.status == 0), 0.02 * sum(T.status == 1), ...
        0.02 * sum(T.status == 2), 0.02 * sum(T.status == -1));

fprintf('\nsteady-state checks (|d-d_des| < %.1f m, |v_ego-v_lead| < %.1f m/s):\n', GAP_TOL, VEL_TOL);
fprintf('%-12s %8s %10s %10s %8s\n', 'window', 'v_lead', 'd-d_des', 'v_ego-v_l', 'result');
for i = 1:size(WIN, 1)
  k = t >= WIN(i, 1) & t <= WIN(i, 2);
  if ~any(k)
    fprintf('[%2d, %2d] s   no data\n', WIN(i, 1), WIN(i, 2));
    continue;
  end
  gap_err = mean(T.distance(k) - d_des(k));
  dv      = mean(T.v_ego(k) - T.v_lead(k));
  ok = abs(gap_err) < GAP_TOL && abs(dv) < VEL_TOL;
  fprintf('[%2d, %2d] s %8.2f %10.2f %10.2f %8s\n', WIN(i, 1), WIN(i, 2), ...
          mean(T.v_lead(k)), gap_err, dv, passfail(ok));
end
fprintf('\nplot saved: %s\n', png);

function s = yesno(b)
if b, s = 'YES'; else, s = 'no'; end
end

function s = passfail(b)
if b, s = 'PASS'; else, s = 'FAIL'; end
end
