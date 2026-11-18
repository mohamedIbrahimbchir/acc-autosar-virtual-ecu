function F = stage11b_f02_replay()
% STAGE11B_F02_REPLAY  Replay of finding F-02 (Stage 11b, SOTIF TC-06 evidence):
% M3_az3 with radar seed 20 (adjacent car 150 -> 120 m at 28 m/s, in-lane lead at 200 m at
% 30 m/s, ego 30 m/s with ACC on, azimuth noise x3 = 0.3 deg). Same inputs as stage11b_run.
% Logs the measured ACC / AEB response during the wrong target selection.
% Output: results/stage11b/F-02_M3_az3_seed20.csv and .png, struct F with the KPIs.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'simulink'), fullfile(root, 'tests'));
res_dir = fullfile(root, 'results', 'stage11b');
set_plant_defaults();
assignin('base', 'PLANT_MODEL', 2);
assignin('base', 'SENSOR_MODEL', 2);
T = 15;
G = drv_inputs('grid', T, 15);
G = drv_inputs('level', G, 1, 0, T + 1, 1);       % ACC main on
G = drv_inputs('press', G, 2, 0.1);               % SET at the current speed (30 m/s)
v = {'drv', G; 'lead_profile', [0 30; 1 30]; 'lead_lat', [0 0; 1 0]; 'v_ego0', 30; 'd0', 200; ...
     'drv_react', 0; 'brake_decel', -3; 'accel_drv', 1.5; 'drv_mode', 0; 'drv_brake_on_aeb', -3; ...
     'obj2_profile', [0 28; 1 28]; 'obj2_lat', [0 3.5; 1 3.5]; 'obj2_d0', 150; 'obj2_on', 1; ...
     'radar_blank_profile', [0 0; 1 0]; 'radar_seed', 20; 'radar_az_scale', 3};
for i = 1:size(v, 1)
  assignin('base', v{i, 1}, v{i, 2});
end
out = sim('acc_aeb_harness', 'StopTime', num2str(T));
names = {'v_ego', 'v_lead', 'd', 'a_ego', 'a_acc', 'acc_state', 'v_set', 't_gap', 'target_disp', ...
         'tor', 'brake_light', 'acc_fault', 'acc_trans', 'sm02', 'brake_pedal', 'accel_pedal', ...
         'a_plant', 'acc_valid', 'aeb_a_req', 'aeb_state', 'fcw', 'failure_warning', ...
         'deact_warning', 'aeb_trans', 'ttc', 'a_need', 'in_path', 'a_acc_used', ...
         'v_ego_meas', 'in_path_true'};
Y = array2table([out.aeblog.time, out.aeblog.signals.values], 'VariableNames', [{'t'}, names]);
rn = {'v_ego_m', 'd_sel', 'v_sel', 'y_sel', 'valid_sel', 'fresh', 'sel_id', 'd_alt', 'v_alt', ...
      'y_alt', 'valid_alt', 'n_conf', 'd1', 'y1', 'd2', 'y2'};
R = array2table([out.radarlog.time, out.radarlog.signals.values], 'VariableNames', [{'t'}, rn]);
YR = [Y, R(:, 2:end)];
writetable(YR, fullfile(res_dir, 'F-02_M3_az3_seed20.csv'));

wrong = R.valid_sel > 0.5 & abs(R.d_sel - R.d2) < abs(R.d_sel - R.d1);
k = find(wrong);
F.wrong_samples = numel(k);
F.t_wrong = [R.t(k(1)), R.t(k(end))];
F.d_wrong = R.d_sel(k(1));  F.y_wrong = min(abs(R.y_sel(k)));
w = Y.t >= F.t_wrong(1) - 0.02 & Y.t <= F.t_wrong(2) + 1.0;     % window incl. the jerk-limited ramp back
F.a_acc_min_all = min(Y.a_acc);
F.a_acc_min_window = min(Y.a_acc(w));
F.a_plant_min = min(Y.a_plant);
F.a_ego_min = min(Y.a_ego);
F.dv_ego = max(Y.v_ego(w)) - min(Y.v_ego(w));
F.acc_state_window = unique(Y.acc_state(w))';
F.fcw = any(Y.fcw > 0.5);
F.aeb = any(Y.aeb_a_req < 0);
F.tor = any(Y.tor > 0.5);
F.collision = any(Y.d <= 0 & Y.in_path_true > 0.5);
fprintf(['F-02 replay (M3_az3, seed 20): wrong selection %d samples (%.2f-%.2f s), adjacent car at %.1f m ' ...
         'reported at |y| %.2f m\n  ACC request min %.3f m/s^2 in the window (whole run %.3f), ' ...
         'ESC command min %.3f, achieved a min %.3f, ego speed change %.3f m/s, ACC states %s\n' ...
         '  FCW %d, AEB braking %d, takeover request %d, collision %d\n'], ...
        F.wrong_samples, F.t_wrong, F.d_wrong, F.y_wrong, F.a_acc_min_window, F.a_acc_min_all, ...
        F.a_plant_min, F.a_ego_min, F.dv_ego, mat2str(F.acc_state_window), F.fcw, F.aeb, F.tor, F.collision);

f = figure('Visible', 'off', 'Position', [100 100 900 700]);
subplot(3, 1, 1); hold on; grid on;
plot(R.t, R.d1, 'k-', R.t, R.d2, 'k:', R.t, R.d_sel .* (R.valid_sel > 0.5), 'b.', 'MarkerSize', 4);
plot(R.t(k), R.d_sel(k), 'ro', 'MarkerSize', 6);
ylabel('m'); legend({'lead (truth)', 'adjacent car (truth)', 'selected target', 'wrong selection'}, 'Location', 'best');
title('F-02: M3\_az3, radar seed 20 (azimuth noise x3)');
subplot(3, 1, 2); hold on; grid on;
plot(R.t, R.y_sel .* (R.valid_sel > 0.5), 'b.', R.t, R.y_alt .* (R.valid_alt > 0.5), 'r.', 'MarkerSize', 4);
yline(1.5, 'k--', 'HandleVisibility', 'off'); yline(-1.5, 'k--', 'HandleVisibility', 'off');
ylabel('lateral, m'); legend({'selected', 'other track'}, 'Location', 'best');
subplot(3, 1, 3); hold on; grid on;
plot(Y.t, Y.a_acc, Y.t, Y.a_plant, Y.t, Y.a_ego, Y.t, Y.aeb_a_req);
xline(F.t_wrong(1), 'r:', 'HandleVisibility', 'off');
ylabel('m/s^2'); xlabel('t, s');
legend({'ACC request', 'ESC command', 'achieved', 'AEB request'}, 'Location', 'best');
saveas(f, fullfile(res_dir, 'figures', 'F-02_M3_az3_seed20.png'));  close(f);
reset = {'obj2_on', 0; 'obj2_d0', 1000; 'radar_az_scale', 1; 'radar_seed', 1; 'SENSOR_MODEL', 1};
for i = 1:size(reset, 1)
  assignin('base', reset{i, 1}, reset{i, 2});
end
end
