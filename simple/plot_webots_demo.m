function file = plot_webots_demo()
% PLOT_WEBOTS_DEMO  Figure de synthèse de la démo Webots, reconstruite à partir des fichiers
% enregistrés (pas besoin de relancer Webots) :
%   simple/results/webots/demo_full_bridge.csv  (journal du pont, temps Webots)
%   simple/results/webots/summary.csv           (PASS/FAIL par phase)
%   simple/scenarios/demo_full.json             (phases P1-P9)
% 4 graphes : vitesses, distance, accélération, état ; phases P1-P9 en bandes grises/bleues.
% Sortie : simple/results/webots/demo_full.png
% Usage (dans simple/) : plot_webots_demo   (appelé aussi par run_webots_demo)

here = fileparts(mfilename('fullpath'));
scn = jsondecode(fileread(fullfile(here, 'scenarios', 'demo_full.json')));
res = fullfile(here, 'results', 'webots');
T = readtable(fullfile(res, [scn.log_name '_bridge.csv']));
R = readtable(fullfile(res, 'summary.csv'), 'TextType', 'char');
file = fullfile(res, [scn.log_name '.png']);
ph = scn.phases;

% rendu "painters" : l'image exportée en mode batch était noire avec le rendu OpenGL
fig = figure('Visible', 'off', 'Position', [50 50 1400 1000], 'Color', 'w', 'Renderer', 'painters');
n_ok = sum(R.pass);
sgtitle(fig, sprintf('Démo Webots ACC simple AUTOSAR : %d / %d PASS (global + P1-P9)', n_ok, height(R)), ...
  'FontWeight', 'bold');

d = T.distance;  d(T.radar_valid == 0 | d > 250) = NaN;
ylims = {[0 32], [0 130], [-4 2.6], [-0.3 2.6]};
for k = 1:4
  ax = subplot(4, 1, k, 'Parent', fig);
  hold(ax, 'on');  grid(ax, 'on');
  xlim(ax, [0 scn.duration]);  ylim(ax, ylims{k});
  bands(ax, ph, ylims{k});            % bandes d'abord, courbes ensuite (dessinées par-dessus)
  switch k
    case 1
      plot(ax, T.t, T.v_ego, 'b', 'LineWidth', 1.4);
      plot(ax, T.t, T.v_lead, 'r--', 'LineWidth', 1.2);
      plot(ax, T.t, T.set_speed .* T.acc_switch, 'k:', 'LineWidth', 1.2);
      ylabel(ax, 'vitesse (m/s)');
      legend(ax, {'ego', 'cible', 'consigne (ACC ON)'}, 'Location', 'southwest');
      for i = 1:numel(ph)
        ok = R.pass(strcmp(R.phase, ph(i).id));
        text(ax, (ph(i).t0 + ph(i).t1) / 2, ylims{k}(2) - 0.5, sprintf('%s\n%s', ph(i).id, pf(ok)), ...
          'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', 'FontWeight', 'bold', 'FontSize', 9);
      end
    case 2
      plot(ax, T.t, d, 'b', 'LineWidth', 1.4);
      plot(ax, T.t, T.d_des, 'r--', 'LineWidth', 1.2);
      ylabel(ax, 'distance (m)');
      legend(ax, {'distance (radar valide)', 'd_{des} = 5 + 1,8 v'}, 'Location', 'northeast');
    case 3
      plot(ax, T.t, T.accel_request .* (T.status == 2), 'b', 'LineWidth', 1.4);
      plot(ax, T.t, T.a_ego, 'r--', 'LineWidth', 1.2);
      plot(ax, [0 scn.duration], [2.0 2.0], 'k:', [0 scn.duration], [-3.5 -3.5], 'k:');
      ylabel(ax, 'accél. (m/s^2)');
      legend(ax, {'AccelRequest', 'réalisée', 'limites +2,0 / -3,5'}, 'Location', 'southwest');
    case 4
      stairs(ax, T.t, T.status, 'b', 'LineWidth', 1.6);
      stairs(ax, T.t, T.mode_suivi * 1.5, 'm--', 'LineWidth', 1.1);
      stairs(ax, T.t, T.brake * 0.6, 'r', 'LineWidth', 1.1);
      stairs(ax, T.t, (1 - T.radar_valid) * 1.2, 'k-.', 'LineWidth', 1.1);
      yticks(ax, [0 1 2]);  yticklabels(ax, {'OFF', 'STANDBY', 'ACTIVE'});
      xlabel(ax, 'temps Webots (s)');
      legend(ax, {'AccState', 'mode suivi', 'frein', 'radar invalide'}, 'Location', 'southwest');
  end
end
print(fig, file, '-dpng', '-r110');
close(fig);
fprintf('plot_webots_demo: %s\n', file);
end

function bands(ax, ph, yl)
cols = [0.94 0.94 0.94; 0.86 0.92 1.00];
for i = 1:numel(ph)
  patch(ax, [ph(i).t0 ph(i).t1 ph(i).t1 ph(i).t0], [yl(1) yl(1) yl(2) yl(2)], cols(mod(i, 2) + 1, :), ...
    'EdgeColor', 'none', 'HandleVisibility', 'off');
end
end

function s = pf(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
