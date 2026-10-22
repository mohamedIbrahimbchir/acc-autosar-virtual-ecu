% STAGE5_START  Run the ROS 2 closed-loop ACC model for a manual Webots run
% (run in your normal MATLAB, with Webots open and paused at t = 0).
%   Rebuilds the Simulink models only if one is missing (or REBUILD = true).
%   sim() blocks MATLAB. "Now press Run in Webots" is printed from the model
%   StartFcn, i.e. after compilation, once the ECU is really running.
%   The model stops 1 s after Webots stops publishing (or at 70 s).
%   Signals are in the Simulation Data Inspector afterwards (Simulink.sdi.view).

REBUILD = false;

root   = fileparts(fileparts(mfilename('fullpath')));
sl_dir = fullfile(root, 'simulink');
mdl    = 'acc_ros_closed_loop';
addpath(sl_dir);

needed = {'acc_controller.slx', 'acc_test_harness.slx', [mdl '.slx']};
missing = ~cellfun(@(f) exist(fullfile(sl_dir, f), 'file') == 2, needed);
if REBUILD || any(missing)
  if bdIsLoaded(mdl)
    close_system(mdl, 0);
  end
  build_acc_models;
end

% Constant set point and time gap (piecewise-constant [t v] profiles)
v_set_profile = [0 25;  1 25];    % m/s
t_gap_profile = [0 1.8; 1 1.8];   % s

load_system(mdl);
old_start_fcn = get_param(mdl, 'StartFcn');
set_param(mdl, 'StartFcn', 'fprintf(''\n   Now press Run in Webots\n\n'');');
restore = onCleanup(@() set_param(mdl, 'StartFcn', old_start_fcn));

fprintf('stage5_start: compiling and running %s (v_set = %g m/s, t_gap = %g s) ...\n', ...
        mdl, v_set_profile(1, 2), t_gap_profile(1, 2));
out = sim(mdl);   % blocking, 1x real time

fprintf('stage5_start: %s stopped at t = %.1f s\n', mdl, out.tout(end));
clear restore
