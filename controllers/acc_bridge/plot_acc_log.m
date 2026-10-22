function plot_acc_log(log_file)
% PLOT_ACC_LOG  Plot speeds, distance and accelerations from an acc_bridge CSV log.
% Saves a PNG with the same name next to the CSV.
%   plot_acc_log('results/stage2_log.csv')

T = readtable(log_file);
[folder, name] = fileparts(log_file);

f = figure('Visible', 'off', 'Position', [100 100 900 800]);

subplot(3, 1, 1);
plot(T.t, T.v_lead, 'LineWidth', 1.5); hold on;
plot(T.t, T.v_ego, 'LineWidth', 1.5);
grid on; ylabel('Speed (m/s)'); legend('lead', 'ego', 'Location', 'best');
title(strrep(name, '_', '\_'));

subplot(3, 1, 2);
plot(T.t, T.distance, 'LineWidth', 1.5); hold on;
yline(0, 'r--');
grid on; ylabel('Distance (m)');

subplot(3, 1, 3);
plot(T.t, T.a_lead, 'LineWidth', 1.5); hold on;
plot(T.t, T.a_ego, 'LineWidth', 1.5);
grid on; ylabel('Accel (m/s^2)'); xlabel('Time (s)');
legend('lead', 'ego', 'Location', 'best');

png_file = fullfile(folder, [name '.png']);
exportgraphics(f, png_file, 'Resolution', 120);
close(f);
fprintf('plot_acc_log: saved %s\n', png_file);
end
