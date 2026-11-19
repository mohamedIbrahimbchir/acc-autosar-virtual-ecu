function build_ros_model()
% BUILD_ROS_MODEL  Crée simple/ACC_ROS.slx : les 3 SWC (Model Reference, inchangés) en boucle
% fermée ROS 2 avec Webots (contrôleur acc_bridge_simple).
%   Entrées ROS 2 (std_msgs/Float64, 0,02 s, dernière valeur tenue) :
%     /vehicle/ego_speed, /vehicle/lead_speed, /vehicle/distance, /vehicle/sim_time,
%     /driver/acc_switch, /driver/set_speed, /driver/brake, /radar/valid
%   Sorties ROS 2 : /acc/command (AccelRequest), /acc/status (AccState),
%     /acc/engine_torque, /acc/brake_decel (sorties de LongCmd_SWC)
%   Cadencement temps réel (pacing 1x) ; arrêt 5 s après la fin des messages Webots.
% Usage (dans simple/) : build_ros_model

here = fileparts(mfilename('fullpath'));
addpath(here);
b = fullfile(here, 'build');
if ~exist(b, 'dir'), mkdir(b); end
Simulink.fileGenControl('set', 'CacheFolder', b, 'CodeGenFolder', b, 'createDir', true);
load_system('ros2lib');

mdl = 'ACC_ROS';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', '0.02', ...
  'StopTime', '300', 'EnablePacing', 'on', 'PacingRate', '1', 'SignalLogging', 'on', ...
  'SignalLoggingName', 'logsout', 'ReturnWorkspaceOutputs', 'on');

veh = new_subsystem(mdl, 'ROS_Vehicle', [40 40 200 200], {}, {'RadarDistance', 'RadarRelSpeed', 'WheelSpeed'});
drv = new_subsystem(mdl, 'ROS_Driver', [40 300 200 460], {}, {'RadarValid', 'SetSpeed', 'AccSwitch', 'BrakePedal'});
mref(mdl, 'RadarProc_SWC', [320 40 460 200]);
mref(mdl, 'AccCtrl_SWC',   [580 40 740 460]);
mref(mdl, 'LongCmd_SWC',   [860 300 1000 420]);
out = new_subsystem(mdl, 'ROS_Outputs', [1120 40 1260 420], ...
  {'AccelRequest', 'AccState', 'EngineTorqueReq', 'BrakeDecelReq'}, {});

L(mdl, 'ROS_Vehicle/1', 'RadarProc_SWC/1', 'RadarDistance', true);
L(mdl, 'ROS_Vehicle/2', 'RadarProc_SWC/2', 'RadarRelSpeed', true);
L(mdl, 'ROS_Driver/1', 'RadarProc_SWC/3', 'RadarValid', true);
L(mdl, 'ROS_Vehicle/3', 'RadarProc_SWC/4', 'WheelSpeed', true);
L(mdl, 'RadarProc_SWC/4', 'AccCtrl_SWC/1', 'EgoSpeed', true);
L(mdl, 'RadarProc_SWC/2', 'AccCtrl_SWC/2', 'LeadSpeed', true);
L(mdl, 'RadarProc_SWC/1', 'AccCtrl_SWC/3', 'Distance', true);
L(mdl, 'RadarProc_SWC/3', 'AccCtrl_SWC/4', 'TargetValid', true);
L(mdl, 'ROS_Driver/2', 'AccCtrl_SWC/5', 'SetSpeed', true);
L(mdl, 'ROS_Driver/3', 'AccCtrl_SWC/6', 'AccSwitch', true);
L(mdl, 'ROS_Driver/4', 'AccCtrl_SWC/7', 'BrakePedal', true);
L(mdl, 'AccCtrl_SWC/1', 'LongCmd_SWC/1', 'AccelRequest', true);
L(mdl, 'RadarProc_SWC/4', 'LongCmd_SWC/2');
L(mdl, 'AccCtrl_SWC/1', 'ROS_Outputs/1');
L(mdl, 'AccCtrl_SWC/2', 'ROS_Outputs/2', 'AccState', true);
L(mdl, 'LongCmd_SWC/1', 'ROS_Outputs/3', 'EngineTorqueReq', true);
L(mdl, 'LongCmd_SWC/2', 'ROS_Outputs/4', 'BrakeDecelReq', true);

% --- ROS_Vehicle ---------------------------------------------------------------------
ros_sub(veh, 'Sub_ego_speed', '/vehicle/ego_speed', [60 30 200 90], struct('isnew', true));
ros_sub(veh, 'Sub_lead_speed', '/vehicle/lead_speed', [60 130 200 190], struct());
ros_sub(veh, 'Sub_distance', '/vehicle/distance', [60 230 200 290], struct());
ros_sub(veh, 'Sub_sim_time', '/vehicle/sim_time', [60 330 200 390], struct('log', 'SimTime'));
add_block('built-in/Sum', [veh '/RelSpeedCalc'], 'Inputs', '+-', 'Position', [320 120 350 180]);
rc = new_subsystem(veh, 'RunControl', [320 400 460 460], {'EgoSpeedIsNew'}, {});
L(veh, 'Sub_lead_speed/1', 'RelSpeedCalc/1', 'LeadSpeed');
L(veh, 'Sub_ego_speed/1', 'RelSpeedCalc/2', 'EgoSpeed');
L(veh, 'RelSpeedCalc/1', 'RadarRelSpeed/1', 'RadarRelSpeed');
L(veh, 'Sub_distance/1', 'RadarDistance/1', 'Distance');
L(veh, 'Sub_ego_speed/1', 'WheelSpeed/1');
L(veh, 'Sub_ego_speed/2', 'RunControl/1', 'EgoSpeedIsNew');
add_block('simulink/User-Defined Functions/MATLAB Function', [rc '/EndDetect'], 'Position', [150 30 260 80]);
ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [rc '/EndDetect']);
ch.Script = strjoin({
  'function stop = EndDetect(is_new)'
  '% Arrêt quand /vehicle/ego_speed est muet depuis plus de 5 s (250 pas de 0,02 s) :'
  '% Webots a terminé le scénario.'
  'persistent seen silent'
  'if isempty(seen), seen = false; silent = 0; end'
  'if is_new, seen = true; silent = 0; else, silent = silent + 1; end'
  'stop = seen && silent > 250;'
  }, newline);
add_block('built-in/Stop', [rc '/StopSimulation'], 'Position', [320 40 350 70]);
L(rc, 'EgoSpeedIsNew/1', 'EndDetect/1', 'EgoSpeedIsNew');
L(rc, 'EndDetect/1', 'StopSimulation/1', 'Stop');
area(rc, 'Fin de la simulation', [130 0 370 100], [0.93 0.93 0.93]);
note(rc, 'RunControl : arrête Simulink 5 s après le dernier message de Webots.', [30 -40]);
area(veh, 'Abonnements véhicule', [40 0 220 410], [0.85 0.92 1.00]);
area(veh, 'Vitesse relative (radar)', [300 90 370 200], [1.00 0.93 0.80]);
area(veh, 'Fin de run', [300 380 480 480], [0.93 0.93 0.93]);
note(veh, ['ROS_Vehicle : mesures publiées par Webots (acc_bridge_simple).' newline ...
           'RadarRelSpeed = LeadSpeed − EgoSpeed ; SimTime = temps Webots (enregistré).'], [30 -60]);

% --- ROS_Driver ----------------------------------------------------------------------
ros_sub(drv, 'Sub_radar_valid', '/radar/valid', [60 30 200 90], struct('bool', true));
ros_sub(drv, 'Sub_set_speed', '/driver/set_speed', [60 130 200 190], struct());
ros_sub(drv, 'Sub_acc_switch', '/driver/acc_switch', [60 230 200 290], struct('bool', true));
ros_sub(drv, 'Sub_brake', '/driver/brake', [60 330 200 390], struct('bool', true));
L(drv, 'Sub_radar_valid/1', 'RadarValid/1', 'RadarValid');
L(drv, 'Sub_set_speed/1', 'SetSpeed/1', 'SetSpeed');
L(drv, 'Sub_acc_switch/1', 'AccSwitch/1', 'AccSwitch');
L(drv, 'Sub_brake/1', 'BrakePedal/1', 'BrakePedal');
area(drv, 'Conducteur et radar', [40 0 220 410], [1.00 0.93 0.80]);
note(drv, ['ROS_Driver : interrupteur, consigne, frein et validité radar (scénario JSON).' newline ...
           'Les signaux 0/1 deviennent des booléens (> 0,5).'], [30 -60]);

% --- ROS_Outputs ---------------------------------------------------------------------
ros_pub(out, 'Pub_command', '/acc/command', [300 30 440 90]);
ros_pub(out, 'Pub_status', '/acc/status', [300 130 440 190]);
ros_pub(out, 'Pub_engine_torque', '/acc/engine_torque', [300 230 440 290]);
ros_pub(out, 'Pub_brake_decel', '/acc/brake_decel', [300 330 440 390]);
L(out, 'AccelRequest/1', 'Pub_command/1', 'AccelRequest');
L(out, 'AccState/1', 'Pub_status/1', 'AccState');
L(out, 'EngineTorqueReq/1', 'Pub_engine_torque/1', 'EngineTorqueReq');
L(out, 'BrakeDecelReq/1', 'Pub_brake_decel/1', 'BrakeDecelReq');
area(out, 'Publications vers Webots', [280 0 460 410], [0.87 0.97 0.87]);
note(out, ['ROS_Outputs : AccelRequest -> /acc/command, AccState -> /acc/status ;' newline ...
           'couple et décélération frein (LongCmd_SWC) publiés pour le journal.'], [30 -60]);

area(mdl, 'Entrées ROS 2', [20 10 220 480], [1.00 0.93 0.80]);
area(mdl, 'Chaîne AUTOSAR : 3 SWC inchangés (Model Reference)', [300 10 1020 480], [0.85 0.92 1.00]);
area(mdl, 'Sorties ROS 2', [1100 10 1280 440], [0.87 0.97 0.87]);
note(mdl, ['ACC_ROS : boucle fermée Webots <-> ROS 2 <-> Simulink (temps réel).' newline ...
           'Les 3 SWC sont les mêmes modèles que dans ACC_MIL et la génération de code.' newline ...
           'Lancer la démo avec run_webots_demo.'], [30 -80]);
save_system(mdl, fullfile(here, [mdl '.slx']));
close_system(mdl, 0);
fprintf('build_ros_model: saved %s.slx\n', mdl);
end

% =====================================================================================
function ros_sub(parent, name, topic, pos, opt)
% Sous-système : Subscribe -> Bus Selector (data) [-> booléen > 0,5] -> Value [, IsNew]
sys = [parent '/' name];
add_block('built-in/SubSystem', sys, 'Position', pos);
add_block('ros2lib/Subscribe', [sys '/Subscribe'], 'Position', [40 40 190 100]);
set_ros_block([sys '/Subscribe'], topic, true);
add_block('simulink/Signal Routing/Bus Selector', [sys '/Data'], 'OutputSignals', 'data', ...
  'Position', [250 70 255 100]);
L(sys, 'Subscribe/2', 'Data/1', 'Msg');
last = 'Data/1';
if isfield(opt, 'bool') && opt.bool
  add_block(lib_block('Compare To Constant'), [sys '/ToBool'], 'relop', '>', 'const', '0.5', ...
    'Position', [310 70 380 100]);
  L(sys, 'Data/1', 'ToBool/1');          % sortie de Bus Selector : pas de nom de ligne possible
  last = 'ToBool/1';
end
lname = '';
if ~strcmp(last, 'Data/1'), lname = 'Value'; end
if isfield(opt, 'log')
  add_block('built-in/Terminator', [sys '/Logged'], 'Position', [440 75 460 95]);
  h = add_line(sys, last, 'Logged/1', 'autorouting', 'smart');
  set_param(get_param(h, 'SrcPortHandle'), 'DataLogging', 'on', ...
    'DataLoggingNameMode', 'Custom', 'DataLoggingName', opt.log);
else
  add_block('built-in/Outport', [sys '/Value'], 'Position', [440 78 470 92]);
  L(sys, last, 'Value/1', lname);
end
if isfield(opt, 'isnew') && opt.isnew
  add_block('built-in/Outport', [sys '/IsNew'], 'Position', [440 28 470 42]);
  L(sys, 'Subscribe/1', 'IsNew/1', 'IsNew');
else
  add_block('built-in/Terminator', [sys '/IsNew_unused'], 'Position', [250 30 270 50]);
  L(sys, 'Subscribe/1', 'IsNew_unused/1');
end
note(sys, sprintf('Abonnement %s (std_msgs/Float64), dernière valeur tenue.', topic), [30 -30]);
end

function ros_pub(parent, name, topic, pos)
% Sous-système : Value -> double -> Bus Assignment (data) -> Publish
sys = [parent '/' name];
add_block('built-in/SubSystem', sys, 'Position', pos);
add_block('built-in/Inport', [sys '/Value'], 'Position', [30 103 60 117]);
add_block('built-in/DataTypeConversion', [sys '/ToDouble'], 'OutDataTypeStr', 'double', ...
  'Position', [110 95 170 125]);
add_block('ros2lib/Blank Message', [sys '/BlankMsg'], 'Position', [90 20 190 60]);
set_ros_block([sys '/BlankMsg'], '', false);
add_block('simulink/Signal Routing/Bus Assignment', [sys '/SetData'], 'AssignedSignals', 'data', ...
  'Position', [240 30 250 130]);
add_block('ros2lib/Publish', [sys '/Publish'], 'Position', [300 55 440 105]);
set_ros_block([sys '/Publish'], topic, false);
L(sys, 'Value/1', 'ToDouble/1', 'Value');
L(sys, 'BlankMsg/1', 'SetData/1', 'Msg');
L(sys, 'ToDouble/1', 'SetData/2', 'ValueDouble');
L(sys, 'SetData/1', 'Publish/1', 'MsgOut');
note(sys, sprintf('Publication %s (std_msgs/Float64).', topic), [30 -30]);
end

function set_ros_block(blk, topic, is_sub)
% Copie de la fonction de simulink/build_acc_models.m (paramètres de masque recherchés).
dp = get_param(blk, 'DialogParameters');
if ~isempty(topic)
  opts = dp.topicSource.Enum;
  set_param(blk, 'topicSource', opts{find(contains(lower(opts), 'own'), 1)});
  set_param(blk, 'topic', topic);
end
tp = intersect({'messageType', 'entityType'}, fieldnames(dp));
for i = 1:numel(tp)
  set_param(blk, tp{i}, 'std_msgs/Float64');
end
if is_sub || isempty(topic)
  f = intersect({'sampleTime', 'SampleTime'}, fieldnames(dp));
  set_param(blk, f{1}, '0.02');
end
end

function sys = new_subsystem(parent, name, pos, ins, outs)
sys = [parent '/' name];
add_block('built-in/SubSystem', sys, 'Position', pos);
for i = 1:numel(ins)
  y = 40 + 60 * (i - 1);
  add_block('built-in/Inport', [sys '/' ins{i}], 'Position', [30 y 60 y + 14]);
end
for i = 1:numel(outs)
  y = 40 + 100 * (i - 1);
  add_block('built-in/Outport', [sys '/' outs{i}], 'Position', [600 y 630 y + 14]);
end
end

function mref(sys, name, pos)
add_block('built-in/ModelReference', [sys '/' name], 'ModelName', name, 'SimulationMode', 'Normal', ...
  'Position', pos);
end

function L(sys, src, dst, name, logged)
h = add_line(sys, src, dst, 'autorouting', 'smart');
if nargin > 3 && ~isempty(name), set_param(h, 'Name', name); end
if nargin > 4 && logged
  set_param(get_param(h, 'SrcPortHandle'), 'DataLogging', 'on');
end
end

function p = lib_block(name)
load_system('simulink');
f = find_system('simulink', 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Name', name);
p = f{1};
end

function area(sys, txt, pos, rgb)
txt = strrep(txt, '/', '-');
try
  add_block('built-in/Area', [sys '/' txt], 'Position', pos, 'BackgroundColor', sprintf('[%g, %g, %g]', rgb));
catch e
  fprintf('build_ros_model: area "%s" not created (%s)\n', txt, e.message);
end
end

function note(sys, txt, xy)
a = Simulink.Annotation(sys, txt);
a.Position = [xy(1) xy(2) xy(1) + 640 xy(2) + 40];
a.FontSize = 12;
a.HorizontalAlignment = 'left';
end
