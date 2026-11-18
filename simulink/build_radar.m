function build_radar()
% BUILD_RADAR  Build simulink/radar_model.slx (Stage 11b), referenced model, 0.02 s.
% One radar shared by ACC and AEB (project decision 11b; dependent failure, analysed in
% docs/safety_concept.md, Stage 11c). AEB still never uses ACC outputs.
%
%   In : 1 v_ego (true)  2 d1  3 v1  4 y1  5 p1   object 1 (lead): longitudinal gap (m),
%        6 d2  7 v2  8 y2  9 p2                    speed (m/s), lateral offset to the ego
%                                                  (m), present (0/1); object 2 likewise
%        10 blank (test input: 1 = no detections, burst dropout / blindness)
%   Out: 1 v_ego_m  2 d_sel  3 v_sel  4 y_sel  5 valid_sel  6 fresh  7 sel_id
%        8 d_alt  9 v_alt  10 y_alt  11 valid_alt  12 n_conf  13 new_meas (new scan released)
%
%   Ego_Speed_Sensor : wheel-speed signal with noise (radar_params SIG_V_EGO), >= 0
%   Radar_Sensor     : radar_sensor.m (cycle, latency, coverage, noise, PD, resolution)
%   Tracker          : radar_tracker.m (association, N-of-M confirmation, deletion)
%   Target_Selection : radar_select.m (closest in-path target, target loss, alive);
%                      target speed time-aligned: ego speed at the scan time + Doppler
%   Parameters: radar_params.m (sources in docs/radar_model.md).
%   Workspace: radar_seed (noise seed, default 1), radar_az_scale (azimuth-noise scale,
%   default 1 = data sheet).
%
% Usage:  matlab -batch "cd simulink; build_radar"

here = fileparts(mfilename('fullpath'));
addpath(here);
R = radar_params();
dt = num2str(R.DT);
mdl = 'radar_model';
slb_reset_model(mdl, here);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', dt, 'StopTime', '60');
set_param(mdl, 'ModelReferenceMinAlgLoopOccurrences', 'on');
set_param(mdl, 'InitFcn', sprintf([ ...
  '%% Defaults, only if not set in the base workspace\n' ...
  'if ~exist(''radar_seed'', ''var''), radar_seed = 1; end\n' ...
  'if ~exist(''radar_az_scale'', ''var''), radar_az_scale = 1; end\n']));

ins = {'v_ego', 'd1', 'v1', 'y1', 'p1', 'd2', 'v2', 'y2', 'p2', 'blank'};
outs = {'v_ego_m', 'd_sel', 'v_sel', 'y_sel', 'valid_sel', 'fresh', 'sel_id', ...
        'd_alt', 'v_alt', 'y_alt', 'valid_alt', 'n_conf', 'new_meas'};
slb_add_ports(mdl, ins, outs, dt);
for i = 1:numel(outs)
  set_param([mdl '/' outs{i}], 'Position', [1500, 40 + 60 * (i - 1), 1530, 54 + 60 * (i - 1)]);
end

% --- Ego speed --------------------------------------------------------------------
s = slb_new_subsystem(mdl, 'Ego_Speed_Sensor', [250, 20, 450, 80], {'v_ego'}, {'v_ego_m'});
slb_add_mfun([s '/wheel_speed'], [180, 30, 340, 90], strjoin({
  'function v_ego_m = wheel_speed(v_ego, radar_seed)'
  '% Ego speed from the wheel speeds (ESC): true speed + noise SIG_V_EGO, never negative.'
  'persistent s'
  'if isempty(s), s = radar_seed_state(radar_seed, 1); end'
  'R = radar_params();'
  '[n, s] = radar_rng(s, ''n'');'
  'v_ego_m = max(v_ego + R.SIG_V_EGO * n, 0);'
  }, newline), {'radar_seed'});
slb_link(s, 'v_ego/1', 'wheel_speed/1');  slb_link(s, 'wheel_speed/1', 'v_ego_m/1');

% --- Radar sensor ----------------------------------------------------------------
s = slb_new_subsystem(mdl, 'Radar_Sensor', [250, 120, 450, 760], [ins, {'v_ego_m'}], {'det', 'new_scan'});
slb_add_mfun([s '/sensor'], [180, 30, 360, 660], strjoin({
  'function [det, new_scan] = sensor(v_ego, d1, v1, y1, p1, d2, v2, y2, p2, blank, v_ego_m, radar_seed, radar_az_scale)'
  '% Radar measurement model (radar_sensor.m): truth -> detections of one scan, each scan'
  '% stored with the measured ego speed at its timestamp (time-aligned target speed).'
  'persistent st'
  'if isempty(st), st = radar_sensor_init(radar_seed); end'
  'tgt = [d1, y1, v1 - v_ego, p1; d2, y2, v2 - v_ego, p2];'
  '[det, new_scan, st] = radar_sensor(tgt, blank, radar_az_scale, v_ego_m, st);'
  }, newline), {'radar_seed', 'radar_az_scale'});
for i = 1:numel(ins) + 1
  nm = [ins, {'v_ego_m'}];
  slb_link(s, [nm{i} '/1'], sprintf('sensor/%d', i));
end
slb_link(s, 'sensor/1', 'det/1');  slb_link(s, 'sensor/2', 'new_scan/1');

% --- Tracker ---------------------------------------------------------------------
s = slb_new_subsystem(mdl, 'Tracker', [550, 300, 750, 420], {'det', 'new_scan'}, {'trk'});
slb_add_mfun([s '/tracker'], [180, 30, 360, 130], strjoin({
  'function trk = tracker(det, new_scan)'
  '% Object tracking (radar_tracker.m)'
  'persistent st'
  'if isempty(st), st = radar_tracker_init(); end'
  '[trk, st] = radar_tracker(det, new_scan, st);'
  }, newline));
slb_link(s, 'det/1', 'tracker/1');  slb_link(s, 'new_scan/1', 'tracker/2');
slb_link(s, 'tracker/1', 'trk/1');

% --- Target selection ----------------------------------------------------------------
sel_outs = outs(2:12);   % new_meas (13) comes from Radar_Sensor
s = slb_new_subsystem(mdl, 'Target_Selection', [850, 100, 1050, 760], {'trk', 'new_scan'}, sel_outs);
slb_add_mfun([s '/select'], [180, 30, 360, 660], strjoin({
  'function [d_sel, v_sel, y_sel, valid_sel, fresh, sel_id, d_alt, v_alt, y_alt, valid_alt, n_conf] = select(trk, new_scan)'
  '% Closest in-path target, target loss, alive supervision (radar_select.m)'
  'persistent st'
  'if isempty(st), st = zeros(4, 1); end'
  '[sel, alt, n_conf, fresh, st] = radar_select(trk, new_scan, st);'
  'd_sel = sel(1);  v_sel = sel(2);  y_sel = sel(3);  valid_sel = sel(4);  sel_id = sel(5);'
  'd_alt = alt(1);  v_alt = alt(2);  y_alt = alt(3);  valid_alt = alt(4);'
  }, newline));
slb_link(s, 'trk/1', 'select/1');  slb_link(s, 'new_scan/1', 'select/2');
for i = 1:numel(sel_outs)
  slb_link(s, sprintf('select/%d', i), [sel_outs{i} '/1']);
end

% --- Root wiring -------------------------------------------------------------------
slb_link(mdl, 'v_ego/1', 'Ego_Speed_Sensor/1');
for i = 1:numel(ins)
  slb_link(mdl, [ins{i} '/1'], sprintf('Radar_Sensor/%d', i));
end
slb_link(mdl, 'Radar_Sensor/1', 'Tracker/1');  slb_link(mdl, 'Radar_Sensor/2', 'Tracker/2');
slb_link(mdl, 'Tracker/1', 'Target_Selection/1');
slb_link(mdl, 'Radar_Sensor/2', 'Target_Selection/2');
slb_link(mdl, 'Ego_Speed_Sensor/1', sprintf('Radar_Sensor/%d', numel(ins) + 1));
slb_link(mdl, 'Ego_Speed_Sensor/1', 'v_ego_m/1');
slb_link(mdl, 'Radar_Sensor/2', 'new_meas/1');
for i = 1:numel(sel_outs)
  slb_link(mdl, sprintf('Target_Selection/%d', i), [sel_outs{i} '/1']);
end

save_system(mdl, fullfile(here, [mdl '.slx']));
fprintf('build_radar: saved %s.slx\n', mdl);
slb_link_from_map(here, radar_trace_map());
end
