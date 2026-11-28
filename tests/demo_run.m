% DEMO_RUN  Live demo / screen recording: S7 (cut-in, CRITICAL braking)
% then S1 (constant lead, FOLLOW), with the Webots window visible (not
% minimized) at 1x real time. The camera follows the ego car (Viewpoint
% follow "ego" in worlds/acc_highway.wbt).
%
% Logs go to results/demo_S7.* and results/demo_S1.*, so the validated
% stage6_* results are not overwritten. Webots closes at the end of each
% scenario and reopens for the next one.
%
% Run in your normal MATLAB (no other Webots open):
%   cd <project folder>        % the folder of this repository, wherever it is cloned
%   run tests/demo_run.m
% The project root is derived from this script's location (mfilename), so no absolute
% path is needed.

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'tests'), fullfile(root, 'simulink'));

S = stage6_scenarios();
demo = [S(strcmp({S.id}, 'S7')), S(strcmp({S.id}, 'S1'))];
for i = 1:numel(demo)
  demo(i).log_name = ['demo_' demo(i).id];
end

fprintf('demo_run: %s, then %s\n', demo(1).name, demo(2).name);
fprintf('demo_run: start the screen recorder now; Webots opens in a few seconds\n');
stage6_run_all(demo, struct('visible', true));
fprintf('demo_run: done (logs in results/demo_S7.csv, results/demo_S1.csv)\n');
