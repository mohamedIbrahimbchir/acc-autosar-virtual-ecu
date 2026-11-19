function acc_bridge_simple
% ACC_BRIDGE_SIMPLE  Webots supervisor (MATLAB) <-> ROS 2 for the simple AUTOSAR ACC demo.
% Copy of controllers/acc_bridge/acc_bridge.m (not modified), adapted for simple/ACC_ROS.slx.
%
% Timeline (single source of truth): simple/scenarios/demo_full.json
%   lead_profile [t v]          lead speed, linear interpolation, last value held
%   driver [t sw v_set brake rv] driver / radar inputs, value held from t
%   phases                      id, t0, t1, title (on-screen), expect_state, check_from, say
%
% Publishes every step (std_msgs/Float64):
%   /vehicle/ego_speed, /vehicle/lead_speed, /vehicle/distance, /vehicle/sim_time
%   /driver/acc_switch, /driver/set_speed, /driver/brake, /radar/valid
% Subscribes: /acc/command (AccelRequest), /acc/status (AccState 0 OFF, 1 STANDBY, 2 ACTIVE),
%             /acc/engine_torque, /acc/brake_decel (LongCmd_SWC outputs, logged only)
%
% Ego motion (same longitudinal model as acc_bridge): a_dot = (a_cmd - a)/0.5 s, v >= 0
%   AccState = ACTIVE : a_cmd = AccelRequest (0 if no command for > 0.5 s)
%   otherwise         : simple driver, keeps the speed (a_cmd = 0) or brakes at -3 m/s^2
%                       while the brake pedal is pressed
% On-screen labels (every step): phase (big), ACC state + mode, values.
%   The mode (vitesse / suivi) is recomputed here for display only, with the AccCtrl_SWC
%   law (suivi = target valid and a_d < a_v).
% Before t = 0 the bridge publishes the initial values and waits for /acc/status >= 0.
% Output: simple/results/webots/demo_full_bridge.csv and demo_full_bridge.txt (console)

TIME_STEP = wb_robot_get_basic_time_step();   % ms
dt = TIME_STEP / 1000;
TAU     = 0.5;      % s
A_MIN   = -6;       % m/s^2
A_MAX   = 2.5;      % m/s^2
CAR_LEN = 4.6;      % m
A_DRIVER_BRAKE = -3;  % m/s^2
CMD_TIMEOUT = 0.5;  % s, wall clock
ECU_WAIT    = 180;  % s, wall clock
STATES = {'OFF', 'STANDBY', 'ACTIVE'};

simple_dir = fullfile(pwd, '..', '..', '..');      % cwd = simple/webots/controllers/acc_bridge_simple
scn = jsondecode(fileread(fullfile(simple_dir, 'scenarios', 'demo_full.json')));
T_END = scn.duration;
lp  = scn.lead_profile;
drv = scn.driver;
ph  = scn.phases;

res_dir = fullfile(simple_dir, 'results', 'webots');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
txt_log = fullfile(res_dir, [scn.log_name '_bridge.txt']);
if exist(txt_log, 'file'), delete(txt_log); end
diary(txt_log);
fprintf('acc_bridge_simple: %s, scenario "%s"\n', char(datetime('now')), scn.name);

% --- Webots handles ------------------------------------------------------
lead_tf = wb_supervisor_node_get_field(wb_supervisor_node_get_from_def('LEAD'), 'translation');
ego_tf  = wb_supervisor_node_get_field(wb_supervisor_node_get_from_def('EGO'),  'translation');
p_lead = wb_supervisor_field_get_sf_vec3f(lead_tf);
p_ego  = wb_supervisor_field_get_sf_vec3f(ego_tf);
ego  = struct('x', p_ego(1), 'v', scn.v_ego0, 'a', 0);
lead = struct('x', p_ego(1) + CAR_LEN + scn.gap0, 'v', lead_speed(lp, 0), 'a', 0);
wb_supervisor_field_set_sf_vec3f(lead_tf, [lead.x, p_lead(2), p_lead(3)]);

% --- ROS 2 ---------------------------------------------------------------
last_cmd = 0;  has_cmd = false;  rx_timer = tic;  last_status = -1;
last_torque = 0;  last_brake = 0;
node = ros2node('/acc_bridge_simple', 0);
names = {'/vehicle/ego_speed', '/vehicle/lead_speed', '/vehicle/distance', '/vehicle/sim_time', ...
         '/driver/acc_switch', '/driver/set_speed', '/driver/brake', '/radar/valid'};
pubs = cell(1, numel(names));  msgs = cell(1, numel(names));
for i = 1:numel(names)
  pubs{i} = ros2publisher(node, names{i}, 'std_msgs/Float64');
  msgs{i} = ros2message(pubs{i});
end
subs = {ros2subscriber(node, '/acc/command', 'std_msgs/Float64', @on_cmd), ...
        ros2subscriber(node, '/acc/status', 'std_msgs/Float64', @on_status), ...
        ros2subscriber(node, '/acc/engine_torque', 'std_msgs/Float64', @on_torque), ...
        ros2subscriber(node, '/acc/brake_decel', 'std_msgs/Float64', @on_brake)};
fprintf('acc_bridge_simple: ROS 2 node up (domain 0)\n');

% --- Handshake -------------------------------------------------------------
u = driver_at(drv, 0);
set_labels(ph(1).title, 'ACC : attente de l''ECU Simulink ...', '');
fprintf('acc_bridge_simple: waiting for the ECU (/acc/status >= 0, max %g s)\n', ECU_WAIT);
wait_timer = tic;
while last_status < 0
  publish_all(0, ego.v, lead.v, lead.x - ego.x - CAR_LEN, u);
  pause(0.02);
  if toc(wait_timer) > ECU_WAIT
    fprintf('acc_bridge_simple: ERROR no ECU after %g s\n', ECU_WAIT);
    shutdown_ros();  diary off;  wb_supervisor_simulation_quit(1);  return;
  end
end
fprintf('acc_bridge_simple: ECU ready after %.1f s\n', toc(wait_timer));

% --- Log -------------------------------------------------------------------
log_file = fullfile(res_dir, [scn.log_name '_bridge.csv']);
fid = fopen(log_file, 'w');
fprintf(fid, ['t,phase,x_lead,x_ego,v_lead,v_ego,a_ego,distance,d_des,acc_switch,set_speed,brake,' ...
              'radar_valid,status,accel_request,cmd_valid,a_applied,driver_mode,mode_suivi,' ...
              'engine_torque,brake_decel\n']);
warned = false;

% --- Main loop ---------------------------------------------------------------
try
  while wb_robot_step(TIME_STEP) ~= -1
    t = wb_robot_get_time();
    drawnow limitrate;                       % runs the ROS callbacks
    u = driver_at(drv, t);
    k = find([ph.t0] <= t + 1e-9, 1, 'last');
    status = round(last_status);

    cmd_valid = has_cmd && toc(rx_timer) <= CMD_TIMEOUT;
    if status == 2
      driver_mode = 0;
      if cmd_valid
        a_cmd = last_cmd;  warned = false;
      else
        a_cmd = 0;
        if ~warned
          fprintf('acc_bridge_simple: WARNING no /acc/command for > %.1f s at t=%.2f\n', CMD_TIMEOUT, t);
          warned = true;
        end
      end
    else
      driver_mode = 1;
      a_cmd = A_DRIVER_BRAKE * (u.brake > 0.5);
    end

    v_new = lead_speed(lp, t);
    lead.a = (v_new - lead.v) / dt;  lead.v = v_new;  lead.x = lead.x + v_new * dt;
    ego = long_step(ego, a_cmd, dt, TAU, A_MIN, A_MAX);
    wb_supervisor_field_set_sf_vec3f(lead_tf, [lead.x, p_lead(2), p_lead(3)]);
    wb_supervisor_field_set_sf_vec3f(ego_tf,  [ego.x,  p_ego(2),  p_ego(3)]);
    pl = wb_supervisor_field_get_sf_vec3f(lead_tf);
    pe = wb_supervisor_field_get_sf_vec3f(ego_tf);
    d = pl(1) - pe(1) - CAR_LEN;
    publish_all(t, ego.v, lead.v, d, u);

    % display only: same law as AccCtrl_SWC
    d_des = 5 + 1.8 * ego.v;
    tgt = u.radar_valid > 0.5 && d >= 0.2 && d <= 250 && lead.v >= 0 && lead.v <= 70;
    a_v = 0.4 * (u.set_speed - ego.v);
    a_d = 0.2 * (d - d_des) + 0.6 * (lead.v - ego.v);
    suivi = tgt && a_d < a_v;
    if status == 2
      if suivi, mode = 'suivi'; else, mode = 'vitesse'; end
      line2 = sprintf('ACC : ACTIVE   |   mode : %s', mode);
    elseif status >= 0
      line2 = sprintf('ACC : %s   |   conducteur%s', STATES{status + 1}, ...
                      ternary(u.brake > 0.5, ' (frein -3 m/s2)', ''));
    else
      line2 = 'ACC : ?';
    end
    if tgt, ds = sprintf('%.1f m', d); else, ds = '-- (pas de cible valide)'; end
    line3 = sprintf(['consigne %.1f m/s   ego %.1f m/s   distance %s   d_des %.1f m   ' ...
                     'AccelRequest %+.2f m/s2'], u.set_speed, ego.v, ds, d_des, last_cmd * (status == 2));
    if u.radar_valid < 0.5, line3 = [line3 '   [RADAR INVALIDE]']; end
    set_labels(ph(k).title, line2, line3);

    fprintf(fid, '%.3f,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%.3f,%d,%d,%d,%.4f,%d,%.4f,%d,%d,%.3f,%.4f\n', ...
      t, k, pl(1), pe(1), lead.v, ego.v, ego.a, d, d_des, u.acc_switch, u.set_speed, u.brake, ...
      u.radar_valid, status, last_cmd, cmd_valid, a_cmd, driver_mode, suivi, last_torque, last_brake);
    if mod(round(t / dt), round(1 / dt)) == 0
      fprintf('t=%5.1f %s state=%d v_ego=%5.2f v_lead=%5.2f d=%6.2f a_req=%5.2f\n', ...
              t, ph(k).id, status, ego.v, lead.v, d, last_cmd);
    end
    if t >= T_END - 1e-9, break; end
  end
catch err
  fprintf('acc_bridge_simple: ERROR %s\n', err.message);
end
fclose(fid);
fprintf('acc_bridge_simple: log written to %s\n', log_file);
shutdown_ros();
diary off;
wb_supervisor_simulation_quit(0);

  % --- nested -----------------------------------------------------------------
  function on_cmd(msg),    last_cmd = double(msg.data);  has_cmd = true;  rx_timer = tic;  end
  function on_status(msg), last_status = double(msg.data);  end
  function on_torque(msg), last_torque = double(msg.data);  end
  function on_brake(msg),  last_brake = double(msg.data);  end

  function publish_all(t_sim, v_ego, v_lead, dist, uu)
    vals = [v_ego, v_lead, dist, t_sim, uu.acc_switch, uu.set_speed, uu.brake, uu.radar_valid];
    for j = 1:numel(pubs)
      msgs{j}.data = vals(j);
      send(pubs{j}, msgs{j});
    end
  end

  function shutdown_ros()
    for j = 1:numel(subs), delete(subs{j}); end
    for j = 1:numel(pubs), delete(pubs{j}); end
    delete(node);
    fprintf('acc_bridge_simple: ROS 2 node shut down\n');
  end
end

% -------------------------------------------------------------------------------
function set_labels(l1, l2, l3)
% 3 lines at the top of the 3D view (ids 0, 1, 2); size = fraction of the window height
put_label(0, l1, 0.01, 0.01, 0.11, [0.05 0.10 0.45]);
put_label(1, l2, 0.01, 0.09, 0.08, [0.55 0.10 0.05]);
put_label(2, l3, 0.01, 0.15, 0.065, [0 0 0]);
end

function put_label(id, txt, x, y, size, rgb)
try
  wb_supervisor_set_label(id, txt, x, y, size, rgb, 0, 'Arial');
catch
  c = round(255 * rgb);   % some API versions take 0xRRGGBB
  wb_supervisor_set_label(id, txt, x, y, size, c(1) * 65536 + c(2) * 256 + c(3), 0, 'Arial');
end
end

function u = driver_at(drv, t)
k = find(drv(:, 1) <= t + 1e-9, 1, 'last');
if isempty(k), k = 1; end
u = struct('acc_switch', drv(k, 2), 'set_speed', drv(k, 3), 'brake', drv(k, 4), ...
           'radar_valid', drv(k, 5));
end

function v = lead_speed(lp, t)
v = interp1(lp(:, 1), lp(:, 2), t, 'linear', lp(end, 2));
end

function s = long_step(s, a_cmd, dt, tau, a_min, a_max)
% same as acc_bridge: first-order lag + Euler, v >= 0
a_cmd = min(max(a_cmd, a_min), a_max);
s.a = s.a + dt * (a_cmd - s.a) / tau;
s.a = min(max(s.a, a_min), a_max);
s.v = s.v + s.a * dt;
if s.v < 0
  s.v = 0;
  s.a = max(s.a, 0);
end
s.x = s.x + s.v * dt;
end

function r = ternary(c, a, b)
if c, r = a; else, r = b; end
end
