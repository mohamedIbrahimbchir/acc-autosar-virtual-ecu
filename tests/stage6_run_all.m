function stage6_run_all(sel, opts)
% STAGE6_RUN_ALL  Run the Stage 6 closed-loop scenarios automatically:
%   Webots (realtime, minimized) <-> ROS 2 <-> Simulink acc_ros_closed_loop.
% For each scenario:
%   1. write scenarios/current.json (read by acc_bridge) + a copy in results/
%   2. launch Webots without blocking (console -> results/<log_name>_webots.txt)
%   3. sim() blocking; the bridge waits for the ECU, so start order does not
%      matter; the model stops 1 s after Webots goes silent
%   4. wait for Webots to quit (killed after EXIT_TIMEOUT)
% scenarios/current.json is deleted at the end (acc_bridge back to Stage 5).
%
%   stage6_run_all              all scenarios of stage6_scenarios
%   stage6_run_all({'S1'})      only the listed ids
%   stage6_run_all(S)           a struct array like stage6_scenarios (run in that order)
%   stage6_run_all(..., struct('visible', true))   Webots window not minimized (demo)
% From a shell:  matlab -batch "addpath('tests'); stage6_run_all({'S1'})"

if nargin < 1
  sel = {};
end
if nargin < 2
  opts = struct();
end
visible = isfield(opts, 'visible') && opts.visible;

WEBOTS_EXE     = 'C:\Program Files\Webots\msys64\mingw64\bin\webots.exe';
STARTUP_MARGIN = 120;  % s, upper bound for Webots + controller MATLAB startup
EXIT_TIMEOUT   = 60;   % s, wait for Webots to quit after Simulink stops
MIN_VALID_PCT  = 99;   % % of steps with a fresh /acc/command, else the run is INVALID

root    = fileparts(fileparts(mfilename('fullpath')));
world   = fullfile(root, 'worlds', 'acc_highway.wbt');
scn_dir = fullfile(root, 'scenarios');
res_dir = fullfile(root, 'results');
mdl     = 'acc_ros_closed_loop';
addpath(fullfile(root, 'simulink'));
if ~exist(scn_dir, 'dir'), mkdir(scn_dir); end
if ~exist(res_dir, 'dir'), mkdir(res_dir); end

if isstruct(sel)
  S = sel;
else
  S = stage6_scenarios();
  if ~isempty(sel)
    S = S(ismember({S.id}, sel));
  end
end
if isempty(S)
  error('stage6_run_all: no scenario matches the given ids');
end

cur_json = fullfile(scn_dir, 'current.json');
cleanup = onCleanup(@() delete_if_exists(cur_json));
load_system(mdl);

summary = cell(numel(S), 1);
for i = 1:numel(S)
  s = S(i);
  fprintf('\n===== %s: %s =====\n', s.id, s.name);
  assert_no_webots();

  % --- 1. Scenario file ---------------------------------------------------
  bridge = struct('name', s.name, 'log_name', s.log_name, 'duration', s.duration, ...
                  'gap0', s.gap0, 'v_ego0', s.v_ego0, 'lead_profile', s.lead_profile, ...
                  'v_set_profile', s.v_set_profile, 't_gap_profile', s.t_gap_profile);
  txt = jsonencode(bridge, 'PrettyPrint', true);
  write_text(cur_json, txt);
  write_text(fullfile(res_dir, [s.log_name '.json']), txt);
  csv_file = fullfile(res_dir, [s.log_name '.csv']);
  delete_if_exists(csv_file);

  % --- 2. Webots, non-blocking ---------------------------------------------
  console = fullfile(res_dir, [s.log_name '_webots.txt']);
  proc = launch_webots(WEBOTS_EXE, world, console, visible);
  fprintf('Webots launched (pid %d), console -> %s\n', proc.Id, console);

  % --- 3. Simulink ECU, blocking -------------------------------------------
  assignin('base', 'v_set_profile', s.v_set_profile);
  assignin('base', 't_gap_profile', s.t_gap_profile);
  stop_time = STARTUP_MARGIN + s.duration + 10;
  t_run = tic;
  try
    out = sim(mdl, 'StopTime', num2str(stop_time));
    fprintf('Simulink stopped at t = %.1f s (stop time %g s, wall %.0f s)\n', ...
            out.tout(end), stop_time, toc(t_run));
  catch err
    kill_tree(proc);
    rethrow(err);
  end

  % --- 4. Wait for Webots ---------------------------------------------------
  if proc.WaitForExit(EXIT_TIMEOUT * 1000)
    fprintf('Webots exited (code %d)\n', proc.ExitCode);
  else
    fprintf('Webots still running after %d s, killing it\n', EXIT_TIMEOUT);
    kill_tree(proc);
  end

  % --- Check the log --------------------------------------------------------
  if exist(csv_file, 'file')
    T = readtable(csv_file);
    valid_pct = 100 * mean(T.cmd_valid);
    if valid_pct >= MIN_VALID_PCT
      verdict = 'OK';
    else
      verdict = 'INVALID';
    end
    summary{i} = sprintf('%-7s %-7s %5d rows, t_end = %5.1f s, cmd valid %5.1f %%', ...
                         s.id, verdict, height(T), T.t(end), valid_pct);
  else
    summary{i} = sprintf('%-7s FAIL    no log, see %s', s.id, ...
                         fullfile(res_dir, [s.log_name '_bridge.txt']));
  end
  fprintf('%s\n', summary{i});
end

fprintf('\n===== Stage 6 runs =====\n%s\n', strjoin(summary, newline));
end

% -------------------------------------------------------------------------
function proc = launch_webots(exe, world, console, visible)
% Start Webots through a batch file so its console goes to a text file;
% returns a System.Diagnostics.Process (cmd.exe, parent of Webots).
flags = '--batch --mode=realtime --stdout --stderr';
if ~visible
  flags = [flags ' --minimize'];
end
bat = fullfile(tempdir, 'acc_stage6_webots.bat');
write_text(bat, sprintf('@echo off\r\n"%s" %s "%s" > "%s" 2>&1\r\n', exe, flags, world, console));
psi = System.Diagnostics.ProcessStartInfo('cmd.exe', ['/c "' bat '"']);
psi.UseShellExecute = false;
psi.CreateNoWindow  = true;
proc = System.Diagnostics.Process.Start(psi);
end

function kill_tree(proc)
if ~proc.HasExited
  system(sprintf('taskkill /F /T /PID %d >NUL 2>&1', proc.Id));
end
end

function assert_no_webots()
[~, out] = system('tasklist /FI "IMAGENAME eq webots-bin.exe" /NH');
if contains(out, 'webots-bin')
  error('stage6_run_all: Webots is already running, close it first');
end
end

function write_text(file, txt)
fid = fopen(file, 'w');
fprintf(fid, '%s', txt);
fclose(fid);
end

function delete_if_exists(file)
if exist(file, 'file')
  delete(file);
end
end
