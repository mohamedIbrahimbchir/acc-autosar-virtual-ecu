function make_report_figures()
% MAKE_REPORT_FIGURES  Report-quality figures from the validated Stage 6 logs.
%   results/figures/fig_S1_constant_lead.png
%   results/figures/fig_S2_lead_brakes.png
%   results/figures/fig_S4_approach_slower_car.png
%   results/figures/fig_S7_cut_in.png
%   results/figures/fig_S6_time_gap_comparison.png
% 300 dpi PNG, one y-axis per panel, shared time axis, units on every axis.
% Colours: validated categorical palette in fixed order (ego = slot 1,
% lead = slot 2, third series = slot 3); reference lines in neutral ink.
%
% Usage:  matlab -batch "addpath('tests'); make_report_figures"

root    = fileparts(fileparts(mfilename('fullpath')));
res_dir = fullfile(root, 'results');
fig_dir = fullfile(res_dir, 'figures');
if ~exist(fig_dir, 'dir')
  mkdir(fig_dir);
end

S = stage6_scenarios();
get_s = @(id) S(strcmp({S.id}, id));

scenario_figure(get_s('S1'), res_dir, fig_dir, 'fig_S1_constant_lead', ...
  'S1 - Constant lead at 20 m/s, v_{set} = 25 m/s, t_{gap} = 1.8 s');
scenario_figure(get_s('S2'), res_dir, fig_dir, 'fig_S2_lead_brakes', ...
  'S2 - Lead brakes from 25 to 5 m/s at -5 m/s^2');
scenario_figure(get_s('S4'), res_dir, fig_dir, 'fig_S4_approach_slower_car', ...
  'S4 - Approaching a slower car (lead 15 m/s, 200 m ahead)');
scenario_figure(get_s('S7'), res_dir, fig_dir, 'fig_S7_cut_in', ...
  'S7 - Cut-in: lead at 20 m/s appears 15 m ahead (CRITICAL)');
tgap_figure(S(strcmp({S.group}, 'S6')), res_dir, fig_dir, 'fig_S6_time_gap_comparison');

fprintf('make_report_figures: figures saved in %s\n', fig_dir);
end

% =========================================================================
function scenario_figure(s, res_dir, fig_dir, file_name, fig_title)
C = colors();
T = readtable(fullfile(res_dir, [s.log_name '.csv']));
t = T.t;
v_set = hold_profile(s.v_set_profile, t);
d_des = 5 + hold_profile(s.t_gap_profile, t) .* T.v_ego;

f = new_figure(17, 19);
tl = tiledlayout(f, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, fig_title, 'FontWeight', 'bold', 'FontSize', 11);

% Speed
ax = nexttile(tl, [1 1]);
plot(ax, t, T.v_ego,  'Color', C.s1, 'LineWidth', 1.6); hold(ax, 'on');
plot(ax, t, T.v_lead, 'Color', C.s2, 'LineWidth', 1.6);
plot(ax, t, v_set, '--', 'Color', C.ref, 'LineWidth', 1.0);
style_axes(ax, 'Speed (m/s)');
v_all = [T.v_ego; T.v_lead; v_set];
ylim(ax, [floor(min(v_all)) - 1, ceil(max(v_all)) + 1]);   % keep v_set off the frame
legend(ax, {'Ego speed', 'Lead speed', 'Set speed v_{set}'}, 'Location', 'eastoutside');

% Distance
ax = nexttile(tl, [1 1]);
plot(ax, t, T.distance, 'Color', C.s1, 'LineWidth', 1.6); hold(ax, 'on');
plot(ax, t, d_des, '--', 'Color', C.ref, 'LineWidth', 1.0);
plot(ax, t, 0.5 * d_des, ':', 'Color', C.ref, 'LineWidth', 1.2);
leg = {'Distance d', 'Desired d_{des}', 'CRITICAL 0.5 d_{des}'};
if max(T.distance) > 100
  yline(ax, 150, '-.', 'Color', C.ref, 'LineWidth', 0.8);
  leg{end+1} = 'Detection 150 m';
end
style_axes(ax, 'Distance (m)');
ylim(ax, [0, 1.1 * max([T.distance; d_des])]);
legend(ax, leg, 'Location', 'eastoutside');

% Acceleration
ax = nexttile(tl, [1 1]);
plot(ax, t, T.a_cmd, 'Color', C.s1, 'LineWidth', 1.6); hold(ax, 'on');
plot(ax, t, T.a_ego, 'Color', C.s3, 'LineWidth', 1.2);
yline(ax, -6, ':', 'Color', C.ref); yline(ax, 2.5, ':', 'Color', C.ref);
style_axes(ax, 'Accel. (m/s^2)');
ylim(ax, [-6.5 3]);
legend(ax, {'Command a_{cmd}', 'Ego accel. a', 'Limits -6 / +2.5'}, ...
       'Location', 'eastoutside');

% Mode
ax = nexttile(tl, [1 1]);
stairs(ax, t, T.status, 'Color', C.ink, 'LineWidth', 1.4);
style_axes(ax, 'ACC mode');
ylim(ax, [-0.4 2.4]); yticks(ax, [0 1 2]);
yticklabels(ax, {'SPEED', 'FOLLOW', 'CRITICAL'});
xlabel(ax, 'Time (s)');
legend(ax, {'Controller mode'}, 'Location', 'eastoutside');

linkaxes(findobj(f, 'Type', 'axes'), 'x');
xlim(ax, [0 t(end)]);
save_figure(f, fig_dir, file_name);
end

% =========================================================================
function tgap_figure(S6, res_dir, fig_dir, file_name)
C = colors();
cols = {C.s1, C.s2, C.s3};

f = new_figure(17, 13);
tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, {'S6 - Effect of the time gap t_{gap}', ...
           'Constant lead at 20 m/s, ego starts at 25 m/s, 60 m behind'}, ...
      'FontWeight', 'bold', 'FontSize', 11);

ax1 = nexttile(tl); hold(ax1, 'on');
ax2 = nexttile(tl); hold(ax2, 'on');
leg1 = {}; leg2 = {};
for i = 1:numel(S6)
  s = S6(i);
  T = readtable(fullfile(res_dir, [s.log_name '.csv']));
  tg = s.t_gap_profile(1, 2);
  d_des = 5 + tg * T.v_ego;
  plot(ax1, T.t, T.v_ego, 'Color', cols{i}, 'LineWidth', 1.6);
  leg1{end+1} = sprintf('t_{gap} = %.1f s', tg); %#ok<AGROW>
  plot(ax2, T.t, T.distance, 'Color', cols{i}, 'LineWidth', 1.6);
  plot(ax2, T.t, d_des, '--', 'Color', cols{i}, 'LineWidth', 1.0);
  leg2(end+1:end+2) = {sprintf('d, t_{gap} = %.1f s', tg), ...
                       sprintf('d_{des}, t_{gap} = %.1f s', tg)}; %#ok<AGROW>
end
yline(ax1, 20, ':', 'Color', C.ref, 'LineWidth', 1.0);
leg1{end+1} = 'Lead speed 20 m/s';
style_axes(ax1, 'Ego speed (m/s)');
legend(ax1, leg1, 'Location', 'eastoutside');
style_axes(ax2, 'Distance (m)');
xlabel(ax2, 'Time (s)');
legend(ax2, leg2, 'Location', 'eastoutside');
linkaxes([ax1 ax2], 'x');
xlim(ax2, [0 30]);   % all three runs are settled well before 30 s

save_figure(f, fig_dir, file_name);
end

% =========================================================================
function C = colors()
% Validated reference categorical palette (light), fixed order, + neutral inks.
C.s1  = hex2rgb('#2a78d6');   % slot 1 blue   - ego / first series
C.s2  = hex2rgb('#eb6834');   % slot 2 orange - lead / second series
C.s3  = hex2rgb('#1baf7a');   % slot 3 aqua   - third series
C.ink = hex2rgb('#0b0b0b');   % primary ink
C.ref = hex2rgb('#52514e');   % secondary ink - reference lines
end

function rgb = hex2rgb(h)
rgb = sscanf(h(2:end), '%2x%2x%2x', [1 3]) / 255;
end

function f = new_figure(w_cm, h_cm)
f = figure('Visible', 'off', 'Units', 'centimeters', 'Position', [2 2 w_cm h_cm], ...
           'Color', 'w');
end

function style_axes(ax, y_label)
ylabel(ax, y_label);
set(ax, 'FontSize', 9, 'Box', 'off', 'TickDir', 'out', 'LineWidth', 0.6, ...
        'XColor', [0.32 0.32 0.31], 'YColor', [0.32 0.32 0.31]);
grid(ax, 'on');
ax.GridAlpha = 0.12;
end

function save_figure(f, fig_dir, file_name)
out = fullfile(fig_dir, [file_name '.png']);
exportgraphics(f, out, 'Resolution', 300, 'BackgroundColor', 'white');
close(f);
fprintf('  %s\n', out);
end

function v = hold_profile(P, t)
% Piecewise-constant profile (same semantics as the Simulink Flat lookup).
k = discretize(t, [P(:, 1); inf]);
k(isnan(k)) = 1;
v = P(k, 2);
end
