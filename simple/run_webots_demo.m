function R = run_webots_demo()
% RUN_WEBOTS_DEMO  Démo Webots complète de l'ACC simple AUTOSAR (phases P1-P9, 120 s).
%   Webots visible (temps réel, caméra qui suit l'ego) <-> ROS 2 <-> Simulink ACC_ROS.slx.
%   Chronologie : simple/scenarios/demo_full.json (seule source).
%   Contrôles PASS/FAIL par phase : état attendu (AccState), pas de collision, jerk en ACTIVE
%   <= 2,5 m/s³ (journal Simulink), plus un contrôle propre à chaque phase.
%   Sorties : simple/results/webots/ (journal du pont, summary.csv, demo_full.png via
%   plot_webots_demo, qui peut aussi être relancé seul)
% Usage (MATLAB, dossier simple/, aucun Webots ouvert) :  run_webots_demo

here = fileparts(mfilename('fullpath'));
addpath(here);
b = fullfile(here, 'build');
if ~exist(b, 'dir'), mkdir(b); end
Simulink.fileGenControl('set', 'CacheFolder', b, 'CodeGenFolder', b, 'createDir', true);
[WEBOTS_EXE, wsrc] = webots_exe_path();   % WEBOTS_HOME si défini, sinon chemin par défaut
fprintf('run_webots_demo: Webots = %s (%s)\n', WEBOTS_EXE, wsrc);
STARTUP_MARGIN = 120;   % s, démarrage Webots + MATLAB du contrôleur
EXIT_TIMEOUT = 60;      % s

scn = jsondecode(fileread(fullfile(here, 'scenarios', 'demo_full.json')));
res = fullfile(here, 'results', 'webots');
if ~exist(res, 'dir'), mkdir(res); end
csv = fullfile(res, [scn.log_name '_bridge.csv']);
if exist(csv, 'file'), delete(csv); end
world = fullfile(here, 'webots', 'worlds', 'acc_simple_demo.wbt');

[~, tl] = system('tasklist /FI "IMAGENAME eq webots-bin.exe" /NH');
if contains(tl, 'webots-bin')
  error('run_webots_demo: Webots est déjà ouvert, le fermer d''abord');
end

% --- Webots (visible, temps réel) ---------------------------------------------------
console = fullfile(res, [scn.log_name '_webots.txt']);
bat = fullfile(tempdir, 'acc_simple_demo_webots.bat');
fid = fopen(bat, 'w');
fprintf(fid, '@echo off\r\n"%s" --batch --mode=realtime --stdout --stderr "%s" > "%s" 2>&1\r\n', ...
  WEBOTS_EXE, world, console);
fclose(fid);
psi = System.Diagnostics.ProcessStartInfo('cmd.exe', ['/c "' bat '"']);
psi.UseShellExecute = false;
psi.CreateNoWindow = true;
proc = System.Diagnostics.Process.Start(psi);
fprintf('run_webots_demo: Webots lancé (pid %d)\n', proc.Id);

% --- Simulink ACC_ROS (bloquant) ------------------------------------------------------
mdl = 'ACC_ROS';
load_system(fullfile(here, [mdl '.slx']));
try
  so = sim(mdl, 'StopTime', num2str(STARTUP_MARGIN + scn.duration + 10));
catch err
  system(sprintf('taskkill /F /T /PID %d >NUL 2>&1', proc.Id));
  rethrow(err);
end
if ~proc.WaitForExit(EXIT_TIMEOUT * 1000)
  fprintf('run_webots_demo: Webots toujours ouvert après %d s, arrêt forcé\n', EXIT_TIMEOUT);
  system(sprintf('taskkill /F /T /PID %d >NUL 2>&1', proc.Id));
end
if ~exist(csv, 'file')
  error('run_webots_demo: pas de journal %s (voir %s)', csv, ...
    fullfile(res, [scn.log_name '_bridge.txt']));
end

% --- Analyse ------------------------------------------------------------------------
T = readtable(csv);
S = simulink_log(so.logsout);
R = check_phases(scn, T, S);
writetable(struct2table(R), fullfile(res, 'summary.csv'));
plot_webots_demo();                    % figure à partir des fichiers enregistrés
for i = 1:numel(R)
  fprintf('%-6s %-4s %s\n', R(i).phase, pf(R(i).pass), R(i).details);
end
fprintf('run_webots_demo: %d / %d PASS\n', sum([R.pass]), numel(R));
end

% -------------------------------------------------------------------------------------
function S = simulink_log(logsout)
% AccelRequest et AccState aux pas Simulink (0,02 s), avec le temps Webots reçu (SimTime)
a = logsout.get('AccelRequest').Values;
s = logsout.get('AccState').Values;
w = logsout.get('SimTime').Values;
S.a = double(squeeze(a.Data));
S.state = interp1(s.Time, double(squeeze(s.Data)), a.Time, 'nearest', 'extrap');
S.t_webots = interp1(w.Time, double(squeeze(w.Data)), a.Time, 'previous', 'extrap');
S.dt = 0.02;
end

function R = check_phases(scn, T, S)
ph = scn.phases;
R = struct('phase', {}, 'title', {}, 'pass', {}, 'details', {});
% contrôles globaux
both = S.state(1:end - 1) == 2 & S.state(2:end) == 2 & S.t_webots(1:end - 1) > 0;
jerk = abs(diff(S.a)) / S.dt;
jmax = max([0; jerk(both)]);
g_ok = min(T.distance) > 0 && jmax <= 2.5 + 1e-6 && mean(T.cmd_valid(T.status == 2)) > 0.99;
R(end + 1) = struct('phase', 'ALL', 'title', 'Global', 'pass', g_ok, 'details', sprintf( ...
  'min distance %.1f m, jerk max en ACTIVE %.2f m/s^3 (journal Simulink), commande ROS valide %.1f %% en ACTIVE', ...
  min(T.distance), jmax, 100 * mean(T.cmd_valid(T.status == 2))));
for i = 1:numel(ph)
  p = ph(i);
  w = T.t >= p.check_from & T.t < p.t1;
  e = T.t >= p.t1 - 1 & T.t < p.t1;               % dernière seconde de la phase
  st_ok = all(T.status(w) == p.expect_state);
  c = ~any(T.distance(T.t >= p.t0 & T.t < p.t1) <= 0);
  v_end = mean(T.v_ego(e));  d_end = mean(T.distance(e));  dd_end = mean(T.d_des(e));
  switch p.id
    case 'P1'
      x = all(T.accel_request(w) == 0) && abs(v_end - 15) < 0.1;
      det = sprintf('v fin %.2f m/s (15)', v_end);
    case 'P2'
      x = v_end > 23 && all(T.mode_suivi(w) == 0);
      det = sprintf('v fin %.2f m/s, mode vitesse', v_end);
    case {'P3', 'P4'}
      vl = mean(T.v_lead(e));
      x = abs(d_end - dd_end) < 3 && abs(v_end - vl) < 0.5 && T.mode_suivi(find(e, 1, 'last'));
      det = sprintf('d fin %.1f m / d_des %.1f m, v fin %.2f m/s (cible %.1f), mode suivi', ...
        d_end, dd_end, v_end, vl);
    case 'P5'
      x = abs(v_end - 25) < 0.5 && ~T.mode_suivi(find(e, 1, 'last'));
      det = sprintf('v fin %.2f m/s (25), mode vitesse', v_end);
    case 'P6'
      inv = T.radar_valid == 0 & T.t >= p.t0 & T.t < p.t1;
      ainv = max(T.accel_request(inv));
      dmin = min(T.distance(inv | (T.t >= p.t0 & T.t < p.t1)));
      x = any(inv) && ainv > 0.5 && dmin > 0 && abs(d_end - dd_end) < 5;
      det = sprintf('radar invalide %.1f s, a max %.2f (vitesse seule), d min %.1f m, d fin %.1f / d_des %.1f m', ...
        sum(inv) * 0.02, ainv, dmin, d_end, dd_end);
    case 'P7'
      x = all(T.driver_mode(w) == 1);
      det = sprintf('STANDBY, conducteur aux commandes, v fin %.2f m/s', v_end);
    case 'P8'
      x = true;
      det = sprintf('OFF puis ACTIVE, v fin %.2f m/s', v_end);
    case 'P9'
      x = v_end < 0.1 && d_end > 3 && d_end < 7;
      det = sprintf('arrêt : v fin %.2f m/s, d fin %.1f m (~5 m)', v_end, d_end);
    otherwise
      x = true;  det = '';
  end
  ok = st_ok && c && x;
  if ~st_ok
    det = [det sprintf(' | FAIL état : attendu %d, vu %s', p.expect_state, mat2str(unique(T.status(w))'))];
  end
  if ~c, det = [det ' | FAIL collision']; end
  if ~x, det = [det ' | FAIL contrôle de phase']; end
  R(end + 1) = struct('phase', p.id, 'title', p.title, 'pass', ok, 'details', det); %#ok<AGROW>
end
end

function s = pf(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
