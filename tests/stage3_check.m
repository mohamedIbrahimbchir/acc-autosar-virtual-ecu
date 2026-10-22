% STAGE3_CHECK  Manual ROS 2 test of acc_bridge (run in your normal MATLAB
% while the Webots simulation is running).
%   1. lists ROS 2 topics
%   2. receives one message from each /vehicle/* topic and prints it
%   3. publishes /acc/command = -1.0 at 20 Hz for 5 s, then 0.0 for 2 s
%   4. prints ego speed before and after, so the slow-down is visible

node = ros2node('/stage3_check', 0);
pause(2);   % let DDS discovery find /acc_bridge

disp('--- ros2 topic list ---');
ros2 topic list

% --- One message from each measurement topic -----------------------------
topics = {'/vehicle/ego_speed', '/vehicle/lead_speed', '/vehicle/distance'};
subs = cell(size(topics));
for i = 1:numel(topics)
  subs{i} = ros2subscriber(node, topics{i}, 'std_msgs/Float64');
end
for i = 1:numel(topics)
  try
    m = receive(subs{i}, 5);
    fprintf('%-22s = %8.3f\n', topics{i}, m.data);
  catch err
    fprintf('%-22s : no message within 5 s (%s)\n', topics{i}, err.message);
  end
end

% --- Command test --------------------------------------------------------
pub = ros2publisher(node, '/acc/command', 'std_msgs/Float64');
cmd = ros2message(pub);
sub_ego = subs{1};

v_before = receive(sub_ego, 5).data;
fprintf('\nego speed before command: %.2f m/s\n', v_before);

fprintf('publishing /acc/command = -1.0 at 20 Hz for 5 s ...\n');
cmd.data = -1.0;
t0 = tic;
while toc(t0) < 5
  send(pub, cmd);
  pause(0.05);
end
v_after = receive(sub_ego, 5).data;
fprintf('ego speed after 5 s of -1.0: %.2f m/s (change %.2f m/s)\n', v_after, v_after - v_before);

fprintf('publishing /acc/command = 0.0 at 20 Hz for 2 s ...\n');
cmd.data = 0.0;
t0 = tic;
while toc(t0) < 2
  send(pub, cmd);
  pause(0.05);
end
fprintf('ego speed now: %.2f m/s (should stay constant)\n', receive(sub_ego, 5).data);
fprintf('stopped publishing; acc_bridge will warn after 0.5 s and hold a_cmd = 0\n');

clear pub cmd sub_ego subs node
