function R = run_tests()
% RUN_TESTS  Scénarios MIL S1-S4 sur ACC_MIL : PASS/FAIL par scénario + une figure par scénario.
%   S1 : croisière libre jusqu'à 30 m/s
%   S2 : suivi d'une cible plus lente à 20 m/s
%   S3 : la cible freine à -3 m/s² jusqu'à l'arrêt (pas de collision)
%   S4 : radar invalide pendant le suivi -> régulation de vitesse seule ; frein -> STANDBY
% Sorties : simple/results/tests/<S>.png et summary.csv
% Usage (dans simple/) :  run_tests

here = fileparts(mfilename('fullpath'));
addpath(here);
b = fullfile(here, 'build');
if ~exist(b, 'dir'), mkdir(b); end
Simulink.fileGenControl('set', 'CacheFolder', b, 'CodeGenFolder', b, 'createDir', true);
out_dir = fullfile(here, 'results', 'tests');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

mdl = 'ACC_MIL';
load_system(fullfile(here, [mdl '.slx']));
S = scenarios();
R = struct('id', {}, 'description', {}, 'pass', {}, 'details', {});
for i = 1:numel(S)
  s = S(i);
  in = Simulink.SimulationInput(mdl);
  in = in.setVariable('scn', s.scn).setVariable('v0', s.v0).setVariable('vl0', s.vl0) ...
         .setVariable('d0', s.d0).setVariable('T_end', s.T);
  so = sim(in);
  Y = extract(so.logsout, s.T);
  [ok, det] = check(s, Y);
  plot_scenario(s, Y, ok, fullfile(out_dir, [s.id '.png']));
  R(end + 1) = struct('id', s.id, 'description', s.desc, 'pass', ok, 'details', det); %#ok<AGROW>
  fprintf('%-3s %-4s %s | %s\n', s.id, pf(ok), s.desc, det);
end
writetable(struct2table(R), fullfile(out_dir, 'summary.csv'));
fprintf('run_tests: %d / %d PASS\n', sum([R.pass]), numel(R));
end

% -------------------------------------------------------------------------------------
function S = scenarios()
% scn = [t, a_lead (m/s^2), radar valide, v_set (m/s), interrupteur ACC, frein]
S = struct('id', {}, 'desc', {}, 'T', {}, 'v0', {}, 'vl0', {}, 'd0', {}, 'scn', {});
S(end + 1) = struct('id', 'S1', 'desc', 'Croisiere libre 20 -> 30 m/s (pas de cible)', 'T', 40, ...
  'v0', 20, 'vl0', 40, 'd0', 1000, 'scn', [0 0 0 30 0 0; 1 0 0 30 1 0]);
S(end + 1) = struct('id', 'S2', 'desc', 'Suivi d''une cible plus lente a 20 m/s', 'T', 60, ...
  'v0', 25, 'vl0', 20, 'd0', 80, 'scn', [0 0 1 30 0 0; 1 0 1 30 1 0]);
S(end + 1) = struct('id', 'S3', 'desc', 'La cible freine a -3 m/s^2 jusqu''a l''arret', 'T', 40, ...
  'v0', 20, 'vl0', 20, 'd0', 41, 'scn', [0 0 1 30 0 0; 1 0 1 30 1 0; 10 -3 1 30 1 0]);
S(end + 1) = struct('id', 'S4', 'desc', 'Radar invalide 15-18 s puis frein 25-26 s -> STANDBY', 'T', 40, ...
  'v0', 20, 'vl0', 20, 'd0', 41, 'scn', [0 0 1 30 0 0; 1 0 1 30 1 0; 15 0 0 30 1 0; ...
  18 0 1 30 1 0; 25 0 1 30 1 1; 26 0 1 30 1 0]);
end

function Y = extract(logsout, T)
Y.t = (0:0.02:T)';
names = {'EgoSpeed', 'LeadSpeed', 'Distance', 'TargetValid', 'SetSpeed', 'BrakePedal', ...
         'AccelRequest', 'AccState', 'EgoAccel'};
for k = 1:numel(names)
  ts = logsout.get(names{k}).Values;
  Y.(names{k}) = interp1(ts.Time, double(squeeze(ts.Data)), Y.t, 'previous', 'extrap');
end
Y.d_des = 5 + 1.8 * Y.EgoSpeed;
% jerk : sur les échantillons enregistrés eux-mêmes (pas sur la grille 0:0.02:T, dont les
% instants arrondis peuvent sauter un échantillon et doubler artificiellement le jerk)
a = logsout.get('AccelRequest').Values;
s = logsout.get('AccState').Values;
Y.raw_t = a.Time;
Y.raw_a = double(squeeze(a.Data));
Y.raw_state = interp1(s.Time, double(squeeze(s.Data)), a.Time, 'nearest', 'extrap');
end

function [ok, det] = check(s, Y)
act = Y.AccState == 2;
ract = Y.raw_state == 2;
both = ract(1:end - 1) & ract(2:end);          % jerk vérifié seulement si ACTIVE avant et après
jerk = abs(diff(Y.raw_a)) ./ diff(Y.raw_t);
c.no_collision = min(Y.Distance) > 0;
c.accel_limits = all(Y.AccelRequest >= -3.5 - 1e-9 & Y.AccelRequest <= 2.0 + 1e-9);
c.jerk = all(jerk(both) <= 2.5 + 1e-6);
c.zero_if_not_active = all(Y.AccelRequest(~act) == 0);
det = sprintf('min d %.1f m, a [%.2f, %.2f] m/s^2, max jerk %.2f m/s^3', min(Y.Distance), ...
  min(Y.AccelRequest), max(Y.AccelRequest), max([0; jerk(both)]));
last = Y.t >= Y.t(end) - 1;
switch s.id
  case 'S1'
    c.speed = abs(mean(Y.EgoSpeed(last)) - 30) < 0.3 && all(act(last));
    det = sprintf('%s, v_fin %.2f m/s', det, mean(Y.EgoSpeed(last)));
  case 'S2'
    c.speed = abs(mean(Y.EgoSpeed(last)) - 20) < 0.3;
    c.gap = abs(mean(Y.Distance(last)) - 41) < 2;
    det = sprintf('%s, v_fin %.2f m/s, d_fin %.1f m (d_des 41)', det, mean(Y.EgoSpeed(last)), ...
      mean(Y.Distance(last)));
  case 'S3'
    c.stopped = mean(Y.EgoSpeed(last)) < 0.1;
    det = sprintf('%s, v_fin %.2f m/s, d_fin %.1f m', det, mean(Y.EgoSpeed(last)), mean(Y.Distance(last)));
  case 'S4'
    w = Y.t > 15.1 & Y.t < 18;
    c.radar_invalid = all(Y.TargetValid(w) == 0) && all(act(w));
    c.speed_only = max(Y.AccelRequest(w)) > 1.5;     % a_v = 0,4·(30 − 20) saturé à 2,0
    k = Y.t > 25.05;
    c.standby = all(Y.AccState(k) == 1) && all(Y.AccelRequest(k) == 0);
    det = sprintf('%s, radar invalide : TargetValid 0, a max %.2f ; apres frein : etat %s, a = 0 %s', ...
      det, max(Y.AccelRequest(w)), mat2str(unique(Y.AccState(k))'), pf(all(Y.AccelRequest(k) == 0)));
end
f = fieldnames(c);
v = cellfun(@(n) c.(n), f);
ok = all(v);
if ~ok
  det = [det ' | FAIL: ' strjoin(f(~v)', ', ')];
end
end

function plot_scenario(s, Y, ok, file)
fig = figure('Visible', 'off', 'Position', [100 100 900 900]);
tl = tiledlayout(fig, 4, 1, 'TileSpacing', 'compact');
title(tl, sprintf('%s : %s  [%s]', s.id, s.desc, pf(ok)), 'Interpreter', 'none');
lead = Y.LeadSpeed;  lead(Y.TargetValid == 0) = NaN;
nexttile; plot(Y.t, Y.EgoSpeed, Y.t, lead, '--', Y.t, Y.SetSpeed, ':', 'LineWidth', 1.3);
ylabel('vitesse (m/s)'); legend('ego', 'cible (si valide)', 'consigne', 'Location', 'best'); grid on;
d = Y.Distance;  d(d > 250) = NaN;
nexttile; plot(Y.t, d, Y.t, Y.d_des, '--', 'LineWidth', 1.3);
ylabel('distance (m)'); legend('distance', 'd_{des} = 5 + 1,8 v', 'Location', 'best'); grid on;
nexttile; plot(Y.t, Y.AccelRequest, Y.t, Y.EgoAccel, '--', 'LineWidth', 1.3);
yline([-3.5 2.0], ':'); ylabel('accél. (m/s^2)'); legend('AccelRequest', 'réalisée', 'Location', 'best');
grid on;
nexttile; stairs(Y.t, Y.AccState, 'LineWidth', 1.5); hold on;
stairs(Y.t, Y.TargetValid * 0.8, '--'); stairs(Y.t, Y.BrakePedal * 0.6, ':');
yticks([0 1 2]); yticklabels({'OFF', 'STANDBY', 'ACTIVE'}); ylim([-0.2 2.3]);
legend('AccState', 'TargetValid', 'BrakePedal', 'Location', 'best'); xlabel('temps (s)'); grid on;
exportgraphics(fig, file, 'Resolution', 110);
close(fig);
end

function s = pf(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
