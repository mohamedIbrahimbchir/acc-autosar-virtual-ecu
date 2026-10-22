function acc_bridge
% ACC_BRIDGE  Webots supervisor controller (MATLAB) - ROS 2 bridge (Stages 3, 5, 6).
%
% Moves the LEAD and EGO cars kinematically along +x.
%   EGO : a_dot = (a_cmd - a) / tau,  tau = 0.5 s,  a in [-6, 2.5] m/s^2,  v >= 0
% Distance = x_lead - x_ego - 4.6 m (bumper to bumper).
%
% Scenario source:
%   scenarios/current.json present (Stage 6, written by tests/stage6_run_all.m):
%     name, log_name, duration (s), gap0 (m, bumper to bumper), v_ego0 (m/s),
%     lead_profile [[t, v], ...] (lead speed, linear interpolation, last value held)
%     Before t = 0 the bridge publishes the initial measurements and waits until
%     the ECU publishes /acc/status >= 0 (all topics seen), max ECU_WAIT s.
%   no file (Stage 5 behaviour):
%     EGO 20 m/s, LEAD 20 m/s, +1 m/s^2 on [20,25) s, -2 m/s^2 on [40,45) s
%     (through the same first-order lag), T_END = 60 s, log LOG_NAME
%
% USE_ROS = true : ROS 2 node /acc_bridge, domain 0, std_msgs/Float64
%   publishes every step : /vehicle/ego_speed, /vehicle/lead_speed, /vehicle/distance,
%                          /vehicle/sim_time (Webots time, s; 0 during the handshake)
%   subscribes           : /acc/command (ego a_cmd, m/s^2)
%                          /acc/status  (ACC mode, logged; -1 until received)
%   If no /acc/command for more than 0.5 s (wall clock), a_cmd = 0 and a
%   warning is printed once (re-armed when commands come back).
% USE_ROS = false: no ROS, ego a_cmd = 0 (Stage 2, set LOG_NAME = 'stage2_log').
%
% Output: results/<log_name>.csv, the matching .png and <log_name>_bridge.txt (console)
% The simulation quits by itself after the scenario duration.

USE_ROS  = true;
LOG_NAME = 'stage5_log';   % used without scenarios/current.json

TIME_STEP = wb_robot_get_basic_time_step();   % ms (from WorldInfo)
dt = TIME_STEP / 1000;                         % s

T_END   = 60;      % s (without scenario file)
TAU     = 0.5;     % s
A_MIN   = -6;      % m/s^2
A_MAX   = 2.5;     % m/s^2
CAR_LEN = 4.6;     % m, offset between car origins and bumpers
V0      = 20;      % m/s, initial speed of both cars (without scenario file)
CMD_TIMEOUT = 0.5; % s, wall clock
ECU_WAIT    = 180; % s, wall clock, max wait for the ECU (scenario mode)

% --- Scenario ------------------------------------------------------------
proj_dir = fullfile(pwd, '..', '..');            % cwd = controllers/acc_bridge
scn_file = fullfile(proj_dir, 'scenarios', 'current.json');
scn = [];
if exist(scn_file, 'file')
  scn = jsondecode(fileread(scn_file));
  T_END    = scn.duration;
  LOG_NAME = scn.log_name;
end

% --- Own text log (Webots does not forward this MATLAB's console) --------
res_dir = fullfile(proj_dir, 'results');
if ~exist(res_dir, 'dir')
  mkdir(res_dir);
end
txt_log = fullfile(res_dir, [LOG_NAME '_bridge.txt']);
if exist(txt_log, 'file')
  delete(txt_log);
end
diary(txt_log);
fprintf('acc_bridge: %s\n', char(datetime('now')));
if ~isempty(scn)
  fprintf('acc_bridge: scenario "%s" from %s\n', scn.name, scn_file);
end

% --- Webots handles ------------------------------------------------------
lead_tf = wb_supervisor_node_get_field(wb_supervisor_node_get_from_def('LEAD'), 'translation');
ego_tf  = wb_supervisor_node_get_field(wb_supervisor_node_get_from_def('EGO'),  'translation');

p_lead = wb_supervisor_field_get_sf_vec3f(lead_tf);
p_ego  = wb_supervisor_field_get_sf_vec3f(ego_tf);

if isempty(scn)
  lead = struct('x', p_lead(1), 'v', V0, 'a', 0);
  ego  = struct('x', p_ego(1),  'v', V0, 'a', 0);
else
  lp   = scn.lead_profile;   % N x 2, [t v]
  ego  = struct('x', p_ego(1), 'v', scn.v_ego0, 'a', 0);
  lead = struct('x', p_ego(1) + CAR_LEN + scn.gap0, 'v', lead_speed(lp, 0), 'a', 0);
  wb_supervisor_field_set_sf_vec3f(lead_tf, [lead.x, p_lead(2), p_lead(3)]);
end

% --- ROS 2 ---------------------------------------------------------------
% Shared with the nested functions below
last_cmd    = 0;
has_cmd     = false;
rx_timer    = tic;
last_status = -1;

node = []; pub_ego = []; pub_lead = []; pub_dist = []; pub_time = []; sub_cmd = []; sub_status = [];
msg_ego = []; msg_lead = []; msg_dist = []; msg_time = [];
if USE_ROS
  node       = ros2node('/acc_bridge', 0);
  pub_ego    = ros2publisher(node, '/vehicle/ego_speed',  'std_msgs/Float64');
  pub_lead   = ros2publisher(node, '/vehicle/lead_speed', 'std_msgs/Float64');
  pub_dist   = ros2publisher(node, '/vehicle/distance',   'std_msgs/Float64');
  pub_time   = ros2publisher(node, '/vehicle/sim_time',   'std_msgs/Float64');
  sub_cmd    = ros2subscriber(node, '/acc/command', 'std_msgs/Float64', @on_cmd);
  sub_status = ros2subscriber(node, '/acc/status',  'std_msgs/Float64', @on_status);
  msg_ego    = ros2message(pub_ego);
  msg_lead   = ros2message(pub_lead);
  msg_dist   = ros2message(pub_dist);
  msg_time   = ros2message(pub_time);
  fprintf('acc_bridge: ROS 2 node /acc_bridge up (domain 0)\n');
end

% --- Handshake with the ECU (scenario mode) -------------------------------
if USE_ROS && ~isempty(scn)
  fprintf('acc_bridge: waiting for the ECU (/acc/status >= 0, max %g s) ...\n', ECU_WAIT);
  wait_timer = tic;
  while last_status < 0
    publish_meas(0, ego.v, lead.v, lead.x - ego.x - CAR_LEN);
    pause(0.02);   % also runs the ROS callbacks
    if toc(wait_timer) > ECU_WAIT
      fprintf('acc_bridge: ERROR no ECU after %g s, quitting without log\n', ECU_WAIT);
      shutdown_ros();
      diary off;
      wb_supervisor_simulation_quit(1);
      return;
    end
  end
  fprintf('acc_bridge: ECU ready after %.1f s (status %d), starting scenario\n', ...
          toc(wait_timer), round(last_status));
end

% --- Log file ------------------------------------------------------------
log_file = fullfile(res_dir, [LOG_NAME '.csv']);
fid = fopen(log_file, 'w');
fprintf(fid, 't,x_lead,x_ego,v_lead,v_ego,a_lead,a_ego,acmd_lead,a_cmd,cmd_valid,distance,status\n');

fprintf('acc_bridge: started, dt = %.3f s, T_END = %g s, USE_ROS = %d\n', dt, T_END, USE_ROS);
print_every = round(1 / dt);
k = 0;
warned = false;

% --- Main loop -----------------------------------------------------------
try
  while wb_robot_step(TIME_STEP) ~= -1
    t = wb_robot_get_time();
    k = k + 1;

    % Ego command from ROS 2 (callbacks only run when MATLAB flushes its
    % event queue, hence drawnow)
    cmd_valid = false;
    a_cmd = 0;
    if USE_ROS
      drawnow limitrate;
      cmd_valid = has_cmd && toc(rx_timer) <= CMD_TIMEOUT;
      if cmd_valid
        a_cmd = last_cmd;
        warned = false;
      elseif ~warned
        fprintf('acc_bridge: WARNING no /acc/command for > %.1f s at t=%.2f, using a_cmd = 0\n', ...
                CMD_TIMEOUT, t);
        warned = true;
      end
    end

    if isempty(scn)
      acmd_lead = lead_accel_profile(t);
      lead = long_step(lead, acmd_lead, dt, TAU, A_MIN, A_MAX);
    else
      v_new = lead_speed(lp, t);
      acmd_lead = (v_new - lead.v) / dt;
      lead.a = acmd_lead;
      lead.v = v_new;
      lead.x = lead.x + v_new * dt;
    end
    ego = long_step(ego, a_cmd, dt, TAU, A_MIN, A_MAX);

    wb_supervisor_field_set_sf_vec3f(lead_tf, [lead.x, p_lead(2), p_lead(3)]);
    wb_supervisor_field_set_sf_vec3f(ego_tf,  [ego.x,  p_ego(2),  p_ego(3)]);

    % Distance from the positions actually stored in Webots
    pl = wb_supervisor_field_get_sf_vec3f(lead_tf);
    pe = wb_supervisor_field_get_sf_vec3f(ego_tf);
    d = pl(1) - pe(1) - CAR_LEN;

    if USE_ROS
      publish_meas(t, ego.v, lead.v, d);
    end

    fprintf(fid, '%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%d,%.4f,%d\n', ...
            t, pl(1), pe(1), lead.v, ego.v, lead.a, ego.a, acmd_lead, a_cmd, cmd_valid, d, ...
            round(last_status));

    if mod(k, print_every) == 0
      fprintf('t=%5.1f s  v_lead=%6.2f  v_ego=%6.2f m/s  d=%7.2f m  a_cmd=%5.2f  status=%d\n', ...
              t, lead.v, ego.v, d, a_cmd, round(last_status));
    end

    if t >= T_END - 1e-9
      break;
    end
  end
catch err
  fprintf('acc_bridge: ERROR %s\n', err.message);
end

fclose(fid);
fprintf('acc_bridge: log written to %s\n', log_file);

shutdown_ros();

try
  plot_acc_log(log_file);
catch err
  fprintf('acc_bridge: plot failed: %s\n', err.message);
end

diary off;
wb_supervisor_simulation_quit(0);

  % --- Nested: share the ROS objects and state with acc_bridge ------------
  function on_cmd(msg)
    last_cmd = double(msg.data);
    has_cmd  = true;
    rx_timer = tic;
  end

  function on_status(msg)
    last_status = double(msg.data);
  end

  function publish_meas(t_sim, v_ego, v_lead, dist)
    msg_time.data = t_sim;   send(pub_time, msg_time);
    msg_ego.data  = v_ego;   send(pub_ego,  msg_ego);
    msg_lead.data = v_lead;  send(pub_lead, msg_lead);
    msg_dist.data = dist;    send(pub_dist, msg_dist);
  end

  function shutdown_ros()
    if ~USE_ROS || isempty(node)
      return;
    end
    delete(sub_cmd);  delete(sub_status);
    delete(pub_ego);  delete(pub_lead);  delete(pub_dist);  delete(pub_time);
    delete(node);
    sub_cmd = []; sub_status = []; pub_ego = []; pub_lead = []; pub_dist = []; pub_time = []; node = [];
    fprintf('acc_bridge: ROS 2 node /acc_bridge shut down\n');
  end
end

% -------------------------------------------------------------------------
function acmd_lead = lead_accel_profile(t)
% Open-loop acceleration command of the lead vehicle (Stage 2/5 profile).
if t >= 20 && t < 25
  acmd_lead = 1;
elseif t >= 40 && t < 45
  acmd_lead = -2;
else
  acmd_lead = 0;
end
end

function v = lead_speed(lp, t)
% Lead speed from a [t v] profile: linear interpolation, last value held.
v = interp1(lp(:, 1), lp(:, 2), t, 'linear', lp(end, 2));
end

function s = long_step(s, a_cmd, dt, tau, a_min, a_max)
% First-order actuator lag + Euler integration, speed kept >= 0.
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
