function build_models()
% BUILD_MODELS  Crée les 3 SWC AUTOSAR Classic et le banc de test ACC_MIL.
%   RadarProc_SWC.slx, AccCtrl_SWC.slx, LongCmd_SWC.slx : un SWC chacun,
%   ports sender-receiver, runnables Init + Step (périodique 20 ms).
%   ACC_MIL.slx : banc MIL, les 3 SWC en Model Reference + véhicule + voiture cible.
% Usage (dans simple/) :  build_models

here = fileparts(mfilename('fullpath'));
addpath(here);
gen_folder(here);
build_radarproc(here);
build_accctrl(here);
build_longcmd(here);
build_harness(here);
fprintf('build_models: done\n');
end

% =====================================================================================
function build_radarproc(here)
mdl = 'RadarProc_SWC';
new_swc(mdl);
in_port(mdl, 'RadarDistance', 1, 'double',  'm');
in_port(mdl, 'RadarRelSpeed', 2, 'double',  'm/s');
in_port(mdl, 'RadarValid',    3, 'boolean', '');
in_port(mdl, 'WheelSpeed',    4, 'double',  'm/s');
out_port(mdl, 'Distance',    1, 'double',  'm',   800);
out_port(mdl, 'LeadSpeed',   2, 'double',  'm/s', 800);
out_port(mdl, 'TargetValid', 3, 'boolean', '',    800);
out_port(mdl, 'EgoSpeed',    4, 'double',  'm/s', 800);

add_block('built-in/Sum', [mdl '/LeadSpeedCalc'], 'Inputs', '++', 'Position', [230 160 260 220]);
rc = new_subsystem(mdl, 'RangeCheck', [420 50 540 150], {'Distance', 'EgoSpeed', 'LeadSpeed'}, {'ChecksOK'});
add_block('built-in/Logic', [mdl '/TargetValidity'], 'Operator', 'AND', 'Position', [620 240 660 300]);

L(mdl, 'WheelSpeed/1', 'LeadSpeedCalc/1', 'EgoSpeed');
L(mdl, 'RadarRelSpeed/1', 'LeadSpeedCalc/2', 'RadarRelSpeed');
L(mdl, 'RadarDistance/1', 'RangeCheck/1', 'Distance');
L(mdl, 'WheelSpeed/1', 'RangeCheck/2');
L(mdl, 'LeadSpeedCalc/1', 'RangeCheck/3', 'LeadSpeed');
L(mdl, 'RadarValid/1', 'TargetValidity/1', 'RadarValid');
L(mdl, 'RangeCheck/1', 'TargetValidity/2', 'ChecksOK');
L(mdl, 'RadarDistance/1', 'Distance/1');
L(mdl, 'LeadSpeedCalc/1', 'LeadSpeed/1');
L(mdl, 'TargetValidity/1', 'TargetValid/1', 'TargetValid');
L(mdl, 'WheelSpeed/1', 'EgoSpeed/1');

% RangeCheck : 3 tests d'intervalle + ET logique
interval(rc, 'DistanceRange_0p2_250m', 0.2, 250, [200 30 300 70]);
interval(rc, 'EgoSpeedRange_0_70mps',  0,   70,  [200 90 300 130]);
interval(rc, 'LeadSpeedRange_0_70mps', 0,   70,  [200 150 300 190]);
add_block('built-in/Logic', [rc '/AllChecksOK'], 'Operator', 'AND', 'Inputs', '3', 'Position', [400 80 440 140]);
L(rc, 'Distance/1', 'DistanceRange_0p2_250m/1', 'Distance');
L(rc, 'EgoSpeed/1', 'EgoSpeedRange_0_70mps/1', 'EgoSpeed');
L(rc, 'LeadSpeed/1', 'LeadSpeedRange_0_70mps/1', 'LeadSpeed');
L(rc, 'DistanceRange_0p2_250m/1', 'AllChecksOK/1', 'DistanceOK');
L(rc, 'EgoSpeedRange_0_70mps/1', 'AllChecksOK/2', 'EgoSpeedOK');
L(rc, 'LeadSpeedRange_0_70mps/1', 'AllChecksOK/3', 'LeadSpeedOK');
L(rc, 'AllChecksOK/1', 'ChecksOK/1', 'ChecksOK');
area(rc, 'Tests de plage (bornes fermées)', [170 0 330 210], [0.85 0.92 1.00]);
note(rc, ['RangeCheck : la mesure est plausible si la distance est dans [0,2 ; 250] m' newline ...
          'et les deux vitesses dans [0 ; 70] m/s. ChecksOK = ET des trois tests.'], [30 230]);

area(mdl, 'Vitesse de la cible', [200 130 290 240], [1.00 0.93 0.80]);
area(mdl, 'Plausibilité', [390 20 570 170], [0.85 0.92 1.00]);
area(mdl, 'Validité cible', [590 210 690 320], [0.87 0.97 0.87]);
note(mdl, ['RadarProc_SWC : prétraitement radar.' newline ...
           'LeadSpeed = EgoSpeed + RelSpeed ; TargetValid = RadarValid ET contrôles de plage OK.' newline ...
           'Distance et EgoSpeed sont transmises telles quelles.'], [30 -60]);
configure_autosar(mdl, 'RadarProc');
save_system(mdl, fullfile(here, [mdl '.slx']));
end

% =====================================================================================
function build_accctrl(here)
mdl = 'AccCtrl_SWC';
new_swc(mdl);
in_port(mdl, 'EgoSpeed',    1, 'double',  'm/s');
in_port(mdl, 'LeadSpeed',   2, 'double',  'm/s');
in_port(mdl, 'Distance',    3, 'double',  'm');
in_port(mdl, 'TargetValid', 4, 'boolean', '');
in_port(mdl, 'SetSpeed',    5, 'double',  'm/s');
in_port(mdl, 'AccSwitch',   6, 'boolean', '');
in_port(mdl, 'BrakePedal',  7, 'boolean', '');
out_port(mdl, 'AccelRequest', 1, 'double', 'm/s^2', 900);
out_port(mdl, 'AccState',     2, 'uint8',  '',      900);

cl = new_subsystem(mdl, 'ControlLaw', [300 40 440 360], ...
  {'EgoSpeed', 'LeadSpeed', 'Distance', 'TargetValid', 'SetSpeed'}, {'AccelRaw'});
rs = new_subsystem(mdl, 'RequestShaping', [620 60 760 160], {'AccelRaw', 'AccState'}, {'AccelRequest'});
mode_logic(mdl, [300 420 440 520]);

L(mdl, 'EgoSpeed/1', 'ControlLaw/1', 'EgoSpeed');
L(mdl, 'LeadSpeed/1', 'ControlLaw/2', 'LeadSpeed');
L(mdl, 'Distance/1', 'ControlLaw/3', 'Distance');
L(mdl, 'TargetValid/1', 'ControlLaw/4', 'TargetValid');
L(mdl, 'SetSpeed/1', 'ControlLaw/5', 'SetSpeed');
L(mdl, 'AccSwitch/1', 'ModeLogic/1', 'AccSwitch');
L(mdl, 'BrakePedal/1', 'ModeLogic/2', 'BrakePedal');
L(mdl, 'EgoSpeed/1', 'ModeLogic/3');
L(mdl, 'ControlLaw/1', 'RequestShaping/1', 'AccelRaw');
L(mdl, 'ModeLogic/1', 'RequestShaping/2', 'AccState');
L(mdl, 'RequestShaping/1', 'AccelRequest/1', 'AccelRequest');
L(mdl, 'ModeLogic/1', 'AccState/1');

% --- ControlLaw ----------------------------------------------------------------------
sc = new_subsystem(cl, 'SpeedControl', [220 30 340 110], {'SetSpeed', 'EgoSpeed'}, {'a_v'});
dc = new_subsystem(cl, 'DistanceControl', [220 170 340 290], {'EgoSpeed', 'LeadSpeed', 'Distance'}, {'a_d'});
add_block('built-in/MinMax', [cl '/MinSpeedDistance'], 'Function', 'min', 'Inputs', '2', 'Position', [430 120 470 180]);
add_block('built-in/Switch', [cl '/TargetSelect'], 'Criteria', 'u2 ~= 0', 'Position', [540 60 590 200]);
L(cl, 'SetSpeed/1', 'SpeedControl/1', 'SetSpeed');
L(cl, 'EgoSpeed/1', 'SpeedControl/2', 'EgoSpeed');
L(cl, 'EgoSpeed/1', 'DistanceControl/1');
L(cl, 'LeadSpeed/1', 'DistanceControl/2', 'LeadSpeed');
L(cl, 'Distance/1', 'DistanceControl/3', 'Distance');
L(cl, 'SpeedControl/1', 'MinSpeedDistance/1', 'a_v');
L(cl, 'DistanceControl/1', 'MinSpeedDistance/2', 'a_d');
L(cl, 'MinSpeedDistance/1', 'TargetSelect/1', 'a_min');
L(cl, 'TargetValid/1', 'TargetSelect/2', 'TargetValid');
L(cl, 'SpeedControl/1', 'TargetSelect/3');
L(cl, 'TargetSelect/1', 'AccelRaw/1', 'AccelRaw');
area(cl, 'Régulation de vitesse', [200 0 360 130], [0.85 0.92 1.00]);
area(cl, 'Régulation de distance', [200 145 360 310], [1.00 0.93 0.80]);
area(cl, 'Arbitrage', [415 30 610 220], [0.87 0.97 0.87]);
note(cl, ['ControlLaw : a_v = 0,4·(v_set − v_ego) ; a_d = 0,2·(d − d_des) + 0,6·(v_lead − v_ego).' newline ...
          'Cible valide : a = min(a_v, a_d) ; sinon a = a_v (régulation de vitesse seule).'], [30 -60]);

% SpeedControl : a_v = 0.4 (v_set - v_ego)
add_block('built-in/Sum', [sc '/SpeedError'], 'Inputs', '+-', 'Position', [200 40 230 100]);
add_block('built-in/Gain', [sc '/Kv'], 'Gain', '0.4', 'Position', [300 50 350 90]);
L(sc, 'SetSpeed/1', 'SpeedError/1', 'SetSpeed');
L(sc, 'EgoSpeed/1', 'SpeedError/2', 'EgoSpeed');
L(sc, 'SpeedError/1', 'Kv/1', 'SpeedError');
L(sc, 'Kv/1', 'a_v/1', 'a_v');
area(sc, 'Correcteur P vitesse', [180 10 370 120], [0.85 0.92 1.00]);
note(sc, 'SpeedControl : a_v = Kv·(v_set − v_ego), Kv = 0,4 1/s.', [30 -40]);

% DistanceControl : d_des = 5 + 1.8 v ; a_d = 0.2 (d - d_des) + 0.6 (v_lead - v_ego)
add_block('built-in/Fcn', [dc '/DesiredDistance'], 'Expr', '5 + 1.8*u(1)', 'Position', [160 25 260 65]);
add_block('built-in/Sum', [dc '/GapError'], 'Inputs', '-+', 'Position', [320 30 350 150]);
add_block('built-in/Gain', [dc '/Kd'], 'Gain', '0.2', 'Position', [400 70 450 110]);
add_block('built-in/Sum', [dc '/RelSpeed'], 'Inputs', '+-', 'Position', [320 180 350 240]);
add_block('built-in/Gain', [dc '/Kr'], 'Gain', '0.6', 'Position', [400 190 450 230]);
add_block('built-in/Sum', [dc '/Sum_a_d'], 'Inputs', '++', 'Position', [520 110 550 190]);
L(dc, 'EgoSpeed/1', 'DesiredDistance/1', 'EgoSpeed');
L(dc, 'DesiredDistance/1', 'GapError/1', 'd_des');
L(dc, 'Distance/1', 'GapError/2', 'Distance');
L(dc, 'GapError/1', 'Kd/1', 'GapError');
L(dc, 'LeadSpeed/1', 'RelSpeed/1', 'LeadSpeed');
L(dc, 'EgoSpeed/1', 'RelSpeed/2');
L(dc, 'RelSpeed/1', 'Kr/1', 'RelSpeed');
L(dc, 'Kd/1', 'Sum_a_d/1', 'a_gap');
L(dc, 'Kr/1', 'Sum_a_d/2', 'a_rel');
L(dc, 'Sum_a_d/1', 'a_d/1', 'a_d');
area(dc, 'Distance désirée', [140 0 280 85], [1.00 0.93 0.80]);
area(dc, 'Correcteur PD distance', [300 15 570 255], [0.85 0.92 1.00]);
note(dc, ['DistanceControl : d_des = 5 m + 1,8 s · v_ego (temps intervéhiculaire 1,8 s).' newline ...
          'a_d = Kd·(d − d_des) + Kr·(v_lead − v_ego), Kd = 0,2 1/s², Kr = 0,6 1/s.'], [30 -60]);

% --- RequestShaping ------------------------------------------------------------------
add_block('built-in/Saturate', [rs '/AccelLimits'], 'UpperLimit', '2.0', 'LowerLimit', '-3.5', ...
  'Position', [160 30 210 70]);
add_compare(rs, 'IsActive', '==', '2', [160 150 230 190]);
add_block('built-in/Constant', [rs '/Zero'], 'Value', '0', 'Position', [160 230 200 260]);
add_block('built-in/Switch', [rs '/GateIn'], 'Criteria', 'u2 ~= 0', 'Position', [300 30 340 130]);
add_block('built-in/RateLimiter', [rs '/JerkLimiter'], 'RisingSlewLimit', '2.5', ...
  'FallingSlewLimit', '-2.5', 'InitialCondition', '0', 'SampleTimeMode', 'inherited', ...
  'Position', [400 60 450 100]);
add_block('built-in/Switch', [rs '/GateOut'], 'Criteria', 'u2 ~= 0', 'Position', [520 60 560 160]);
L(rs, 'AccelRaw/1', 'AccelLimits/1', 'AccelRaw');
L(rs, 'AccelLimits/1', 'GateIn/1', 'AccelSat');
L(rs, 'AccState/1', 'IsActive/1', 'AccState');
L(rs, 'IsActive/1', 'GateIn/2', 'IsActive');
L(rs, 'Zero/1', 'GateIn/3');
L(rs, 'GateIn/1', 'JerkLimiter/1', 'AccelGated');
L(rs, 'JerkLimiter/1', 'GateOut/1', 'AccelLimited');
L(rs, 'IsActive/1', 'GateOut/2');
L(rs, 'Zero/1', 'GateOut/3');
L(rs, 'GateOut/1', 'AccelRequest/1', 'AccelRequest');
area(rs, 'Saturation', [140 0 230 85], [0.85 0.92 1.00]);
area(rs, 'Limiteur de jerk', [380 30 470 125], [1.00 0.93 0.80]);
area(rs, 'Sortie nulle hors ACTIVE', [140 130 580 280], [0.87 0.97 0.87]);
note(rs, ['RequestShaping : saturation [−3,5 ; +2,0] m/s², limiteur de jerk 2,5 m/s³.' newline ...
          'AccelRequest = 0 dès que l''état n''est pas ACTIVE (AccState ≠ 2).'], [30 -60]);

area(mdl, 'Loi de commande', [280 10 460 380], [0.85 0.92 1.00]);
area(mdl, 'Mise en forme de la consigne', [600 30 780 180], [1.00 0.93 0.80]);
area(mdl, 'Logique de mode (Stateflow)', [280 395 460 540], [0.87 0.97 0.87]);
note(mdl, ['AccCtrl_SWC : régulateur ACC.' newline ...
           'ModeLogic : OFF / STANDBY / ACTIVE. ControlLaw : régulation vitesse et distance.' newline ...
           'RequestShaping : limites ISO (accélération, jerk) et consigne nulle hors ACTIVE.'], [30 -70]);
configure_autosar(mdl, 'AccCtrl');
save_system(mdl, fullfile(here, [mdl '.slx']));
end

function mode_logic(mdl, pos)
% Stateflow : OFF / STANDBY / ACTIVE
blk = [mdl '/ModeLogic'];
add_block('sflib/Chart', blk, 'Position', pos);
rt = sfroot;
m = rt.find('-isa', 'Simulink.BlockDiagram', 'Name', mdl);
ch = m.find('-isa', 'Stateflow.Chart', 'Path', blk);
ch.ActionLanguage = 'MATLAB';
sf_data(ch, 'AccSwitch',  'Input',  'boolean');
sf_data(ch, 'BrakePedal', 'Input',  'boolean');
sf_data(ch, 'EgoSpeed',   'Input',  'double');
sf_data(ch, 'AccState',   'Output', 'uint8');
d = sf_data(ch, 'armed', 'Local', 'boolean');
d.Props.InitialValue = 'false';

sOff = sf_state(ch, ['OFF' newline 'en: AccState = uint8(0);'], [40 80 170 80]);
sStb = sf_state(ch, ['STANDBY' newline 'en: AccState = uint8(1);'], [360 80 170 80]);
sAct = sf_state(ch, ['ACTIVE' newline 'en: AccState = uint8(2);'], [680 80 170 80]);
t = Stateflow.Transition(ch);  t.Destination = sOff;  t.DestinationOClock = 12;
t.SourceEndpoint = [125 40];  t.MidPoint = [125 60];
% Ordre d'évaluation = ordre de création (l'arrêt de l'interrupteur est prioritaire)
sf_trans(ch, sStb, sOff, '[~AccSwitch]', 8, 4);
sf_trans(ch, sAct, sOff, '[~AccSwitch]', 6, 6);
sf_trans(ch, sOff, sStb, '[AccSwitch]{armed = true;}', 2, 10);
sf_trans(ch, sAct, sStb, '[BrakePedal]{armed = false;}', 8, 4);
sf_trans(ch, sStb, sAct, '[armed && EgoSpeed > 8.3 && ~BrakePedal]', 2, 10);
note_sf(ch, ['ModeLogic : ACTIVE si interrupteur ON, EgoSpeed > 8,3 m/s (30 km/h) et pas de frein.' newline ...
             'Frein -> STANDBY ; la réactivation demande de recommuter l''interrupteur (armed).'], [40 260]);
end

% =====================================================================================
function build_longcmd(here)
mdl = 'LongCmd_SWC';
new_swc(mdl);
in_port(mdl, 'AccelRequest', 1, 'double', 'm/s^2');
in_port(mdl, 'EgoSpeed',     2, 'double', 'm/s');
out_port(mdl, 'EngineTorqueReq', 1, 'double', 'N*m',   700);
out_port(mdl, 'BrakeDecelReq',   2, 'double', 'm/s^2', 700);
set_param([mdl '/EngineTorqueReq'], 'Position', [700 60 730 74]);
set_param([mdl '/BrakeDecelReq'], 'Position', [700 180 730 194]);

add_block('built-in/Saturate', [mdl '/PositivePart'], 'UpperLimit', 'inf', 'LowerLimit', '0', ...
  'Position', [250 45 300 85]);
add_block('built-in/Gain', [mdl '/Torque_m_a_r'], 'Gain', '1650*0.31', 'Position', [420 45 500 85]);
add_block('built-in/Saturate', [mdl '/NegativePart'], 'UpperLimit', '0', 'LowerLimit', '-inf', ...
  'Position', [250 165 300 205]);
add_block('built-in/Gain', [mdl '/Decel_minus_a'], 'Gain', '-1', 'Position', [420 165 500 205]);
add_block('built-in/Terminator', [mdl '/EgoSpeed_NotUsed'], 'Position', [250 290 270 310]);
L(mdl, 'AccelRequest/1', 'PositivePart/1', 'AccelRequest');
L(mdl, 'AccelRequest/1', 'NegativePart/1');
L(mdl, 'PositivePart/1', 'Torque_m_a_r/1', 'AccelPos');
L(mdl, 'NegativePart/1', 'Decel_minus_a/1', 'AccelNeg');
L(mdl, 'Torque_m_a_r/1', 'EngineTorqueReq/1', 'EngineTorqueReq');
L(mdl, 'Decel_minus_a/1', 'BrakeDecelReq/1', 'BrakeDecelReq');
L(mdl, 'EgoSpeed/1', 'EgoSpeed_NotUsed/1', 'EgoSpeed');
area(mdl, 'Traction : a ≥ 0', [220 10 530 115], [0.87 0.97 0.87]);
area(mdl, 'Freinage : a < 0', [220 130 530 235], [1.00 0.88 0.88]);
area(mdl, 'Réservé', [220 260 300 330], [0.93 0.93 0.93]);
note(mdl, ['LongCmd_SWC : répartition moteur / frein.' newline ...
           'a ≥ 0 : couple = m·a·r (m = 1650 kg, r = 0,31 m), frein = 0.' newline ...
           'a < 0 : couple = 0, BrakeDecelReq = −a. EgoSpeed est réservé (non utilisé).'], [30 -70]);
configure_autosar(mdl, 'LongCmd');
save_system(mdl, fullfile(here, [mdl '.slx']));
end

% =====================================================================================
function build_harness(here)
mdl = 'ACC_MIL';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', '0.02', 'StopTime', 'T_end', ...
  'SignalLogging', 'on', 'SignalLoggingName', 'logsout', 'ReturnWorkspaceOutputs', 'on');
% valeurs par défaut (écrasées par run_tests via Simulink.SimulationInput)
set_param(mdl, 'PreLoadFcn', ['if ~exist(''scn'',''var''), scn = [0 0 1 30 1 0]; v0 = 20; vl0 = 20; ' ...
  'd0 = 41; T_end = 30; end']);

sc = new_subsystem(mdl, 'Scenario', [40 380 160 520], {}, ...
  {'LeadAccel', 'RadarValidCmd', 'SetSpeed', 'AccSwitch', 'BrakePedal'});
env = new_subsystem(mdl, 'Environment', [40 60 200 260], ...
  {'EngineTorqueReq', 'BrakeDecelReq', 'LeadAccel', 'RadarValidCmd'}, ...
  {'RadarDistance', 'RadarRelSpeed', 'RadarValid', 'WheelSpeed', 'EgoAccel'});
mref(mdl, 'RadarProc_SWC', [320 60 460 220]);
mref(mdl, 'AccCtrl_SWC',   [580 60 740 340]);
mref(mdl, 'LongCmd_SWC',   [860 60 1000 160]);
add_block('built-in/Scope', [mdl '/Dashboard'], 'NumInputPorts', '5', 'Position', [1120 260 1170 420]);

Lg = @(s, d, n) L(mdl, s, d, n, true);
Lg('Environment/1', 'RadarProc_SWC/1', 'RadarDistance');
Lg('Environment/2', 'RadarProc_SWC/2', 'RadarRelSpeed');
Lg('Environment/3', 'RadarProc_SWC/3', 'RadarValid');
Lg('Environment/4', 'RadarProc_SWC/4', 'WheelSpeed');
Lg('RadarProc_SWC/1', 'AccCtrl_SWC/3', 'Distance');
Lg('RadarProc_SWC/2', 'AccCtrl_SWC/2', 'LeadSpeed');
Lg('RadarProc_SWC/3', 'AccCtrl_SWC/4', 'TargetValid');
Lg('RadarProc_SWC/4', 'AccCtrl_SWC/1', 'EgoSpeed');
L(mdl, 'RadarProc_SWC/4', 'LongCmd_SWC/2');
Lg('Scenario/3', 'AccCtrl_SWC/5', 'SetSpeed');
Lg('Scenario/4', 'AccCtrl_SWC/6', 'AccSwitch');
Lg('Scenario/5', 'AccCtrl_SWC/7', 'BrakePedal');
Lg('AccCtrl_SWC/1', 'LongCmd_SWC/1', 'AccelRequest');
Lg('LongCmd_SWC/1', 'Environment/1', 'EngineTorqueReq');
Lg('LongCmd_SWC/2', 'Environment/2', 'BrakeDecelReq');
Lg('Scenario/1', 'Environment/3', 'LeadAccel');
Lg('Scenario/2', 'Environment/4', 'RadarValidCmd');
L(mdl, 'RadarProc_SWC/4', 'Dashboard/1');
L(mdl, 'RadarProc_SWC/1', 'Dashboard/2');
L(mdl, 'AccCtrl_SWC/1', 'Dashboard/3');
Lg('Environment/5', 'Dashboard/4', 'EgoAccel');
Lg('AccCtrl_SWC/2', 'Dashboard/5', 'AccState');

% --- Scenario : une table [t a_lead radar_valid v_set acc_switch brake] --------------
add_block('built-in/FromWorkspace', [sc '/ScenarioTable'], 'VariableName', 'scn', 'Interpolate', 'off', ...
  'SampleTime', '0.02', 'OutputAfterFinalValue', 'Holding final value', 'Position', [40 120 140 160]);
add_block('built-in/Demux', [sc '/Split'], 'Outputs', '5', 'Position', [200 40 210 240]);
add_block('built-in/DataTypeConversion', [sc '/ToBool_Switch'], 'OutDataTypeStr', 'boolean', ...
  'Position', [280 170 340 200]);
add_block('built-in/DataTypeConversion', [sc '/ToBool_Brake'], 'OutDataTypeStr', 'boolean', ...
  'Position', [280 220 340 250]);
L(sc, 'ScenarioTable/1', 'Split/1', 'ScenarioRow');
L(sc, 'Split/1', 'LeadAccel/1', 'LeadAccel');
L(sc, 'Split/2', 'RadarValidCmd/1', 'RadarValidCmd');
L(sc, 'Split/3', 'SetSpeed/1', 'SetSpeed');
L(sc, 'Split/4', 'ToBool_Switch/1');
L(sc, 'Split/5', 'ToBool_Brake/1');
L(sc, 'ToBool_Switch/1', 'AccSwitch/1', 'AccSwitch');
L(sc, 'ToBool_Brake/1', 'BrakePedal/1', 'BrakePedal');
area(sc, 'Table du scénario', [20 20 230 260], [0.93 0.93 0.93]);
note(sc, ['Scenario : variable scn = [t, a_lead (m/s²), radar valide (0/1),' newline ...
          'v_set (m/s), interrupteur ACC (0/1), frein (0/1)], valeurs tenues entre les instants.'], [30 -50]);

% --- Environment ---------------------------------------------------------------------
ego = new_subsystem(env, 'EgoVehicle', [240 40 380 160], {'EngineTorqueReq', 'BrakeDecelReq'}, ...
  {'EgoSpeedTrue', 'EgoPosition', 'EgoAccel'});
lead = new_subsystem(env, 'LeadCar', [240 240 380 320], {'LeadAccel'}, {'LeadSpeedTrue', 'LeadPosition'});
rad = new_subsystem(env, 'IdealRadar', [500 120 640 300], ...
  {'LeadPosition', 'EgoPosition', 'LeadSpeedTrue', 'EgoSpeedTrue', 'RadarValidCmd'}, ...
  {'RadarDistance', 'RadarRelSpeed', 'RadarValid'});
L(env, 'EngineTorqueReq/1', 'EgoVehicle/1', 'EngineTorqueReq');
L(env, 'BrakeDecelReq/1', 'EgoVehicle/2', 'BrakeDecelReq');
L(env, 'LeadAccel/1', 'LeadCar/1', 'LeadAccel');
L(env, 'LeadCar/2', 'IdealRadar/1', 'LeadPosition');
L(env, 'EgoVehicle/2', 'IdealRadar/2', 'EgoPosition');
L(env, 'LeadCar/1', 'IdealRadar/3', 'LeadSpeedTrue');
L(env, 'EgoVehicle/1', 'IdealRadar/4', 'EgoSpeedTrue');
L(env, 'RadarValidCmd/1', 'IdealRadar/5', 'RadarValidCmd');
L(env, 'IdealRadar/1', 'RadarDistance/1', 'RadarDistance');
L(env, 'IdealRadar/2', 'RadarRelSpeed/1', 'RadarRelSpeed');
L(env, 'IdealRadar/3', 'RadarValid/1', 'RadarValid');
L(env, 'EgoVehicle/1', 'WheelSpeed/1');
L(env, 'EgoVehicle/3', 'EgoAccel/1', 'EgoAccel');
area(env, 'Véhicule ego', [220 10 400 180], [0.85 0.92 1.00]);
area(env, 'Voiture cible', [220 210 400 340], [1.00 0.93 0.80]);
area(env, 'Radar idéal', [480 90 660 320], [0.87 0.97 0.87]);
note(env, ['Environment : véhicule ego (retard 0,3 s + intégrateurs), voiture cible,' newline ...
           'radar idéal (distance pare-chocs à pare-chocs, vitesse relative).'], [30 -50]);

% EgoVehicle : a_cmd = T/(m r) - frein ; retard 0.3 s ; v >= 0
add_block('built-in/Gain', [ego '/TorqueToAccel'], 'Gain', '1/(1650*0.31)', 'Position', [140 25 220 65]);
add_block('built-in/Sum', [ego '/NetAccelCmd'], 'Inputs', '+-', 'Position', [270 40 300 120]);
add_block('built-in/TransferFcn', [ego '/Lag_0p3s'], 'Numerator', '1', 'Denominator', '[0.3 1]', ...
  'Position', [340 60 420 100]);
add_block('built-in/Integrator', [ego '/Speed'], 'InitialCondition', 'v0', 'LimitOutput', 'on', ...
  'LowerSaturationLimit', '0', 'Position', [470 60 500 100]);
add_block('built-in/Integrator', [ego '/Position'], 'InitialCondition', '0', 'Position', [550 60 580 100]);
L(ego, 'EngineTorqueReq/1', 'TorqueToAccel/1', 'EngineTorqueReq');
L(ego, 'TorqueToAccel/1', 'NetAccelCmd/1', 'AccelTraction');
L(ego, 'BrakeDecelReq/1', 'NetAccelCmd/2', 'BrakeDecelReq');
L(ego, 'NetAccelCmd/1', 'Lag_0p3s/1', 'AccelCmd');
L(ego, 'Lag_0p3s/1', 'Speed/1', 'EgoAccel');
L(ego, 'Speed/1', 'Position/1', 'EgoSpeedTrue');
L(ego, 'Speed/1', 'EgoSpeedTrue/1');
L(ego, 'Position/1', 'EgoPosition/1', 'EgoPosition');
L(ego, 'Lag_0p3s/1', 'EgoAccel/1');
area(ego, 'Dynamique longitudinale', [120 0 600 135], [0.85 0.92 1.00]);
note(ego, ['EgoVehicle : a = couple/(m·r) − décélération frein, retard du 1er ordre 0,3 s,' newline ...
           'puis vitesse (≥ 0) et position par intégration.'], [30 -50]);

% LeadCar
add_block('built-in/Integrator', [lead '/Speed'], 'InitialCondition', 'vl0', 'LimitOutput', 'on', ...
  'LowerSaturationLimit', '0', 'Position', [200 30 230 70]);
add_block('built-in/Integrator', [lead '/Position'], 'InitialCondition', 'd0', 'Position', [300 30 330 70]);
L(lead, 'LeadAccel/1', 'Speed/1', 'LeadAccel');
L(lead, 'Speed/1', 'Position/1', 'LeadSpeedTrue');
L(lead, 'Speed/1', 'LeadSpeedTrue/1');
L(lead, 'Position/1', 'LeadPosition/1', 'LeadPosition');
area(lead, 'Cinématique cible', [180 0 350 90], [1.00 0.93 0.80]);
note(lead, 'LeadCar : vitesse (≥ 0) et position de la cible ; position initiale = d0.', [30 -40]);

% IdealRadar
add_block('built-in/Sum', [rad '/RangeCalc'], 'Inputs', '+-', 'Position', [200 30 230 90]);
add_block('built-in/Sum', [rad '/RelSpeedCalc'], 'Inputs', '+-', 'Position', [200 140 230 200]);
add_block('built-in/DataTypeConversion', [rad '/ToBool_Valid'], 'OutDataTypeStr', 'boolean', ...
  'Position', [180 260 240 290]);
L(rad, 'LeadPosition/1', 'RangeCalc/1', 'LeadPosition');
L(rad, 'EgoPosition/1', 'RangeCalc/2', 'EgoPosition');
L(rad, 'LeadSpeedTrue/1', 'RelSpeedCalc/1', 'LeadSpeedTrue');
L(rad, 'EgoSpeedTrue/1', 'RelSpeedCalc/2', 'EgoSpeedTrue');
L(rad, 'RadarValidCmd/1', 'ToBool_Valid/1', 'RadarValidCmd');
L(rad, 'RangeCalc/1', 'RadarDistance/1', 'RadarDistance');
L(rad, 'RelSpeedCalc/1', 'RadarRelSpeed/1', 'RadarRelSpeed');
L(rad, 'ToBool_Valid/1', 'RadarValid/1', 'RadarValid');
area(rad, 'Mesures', [160 0 260 310], [0.87 0.97 0.87]);
note(rad, 'IdealRadar : distance = x_cible − x_ego, vitesse relative = v_cible − v_ego.', [30 -40]);

area(mdl, 'Environnement (véhicule, cible, radar)', [20 20 220 280], [0.93 0.93 0.93]);
area(mdl, 'Chaîne AUTOSAR : 3 SWC (Model Reference)', [300 20 1020 360], [0.85 0.92 1.00]);
area(mdl, 'Scénario', [20 350 180 540], [1.00 0.93 0.80]);
area(mdl, 'Affichage', [1100 240 1190 440], [0.87 0.97 0.87]);
note(mdl, ['ACC_MIL : banc de test MIL.' newline ...
           'Radar -> RadarProc_SWC -> AccCtrl_SWC -> LongCmd_SWC -> véhicule (boucle fermée).' newline ...
           'Lancer les scénarios S1-S4 avec run_tests.'], [30 -80]);
save_system(mdl, fullfile(here, [mdl '.slx']));
close_system(mdl, 0);
end

% =====================================================================================
% Helpers
function new_swc(mdl)
% SWC : solveur à pas fixe discret, 0,02 s (runnable Step 20 ms)
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', '0.02', ...
  'EnableMultiTasking', 'off', 'StopTime', '10');
end

function configure_autosar(mdl, short)
% AUTOSAR Classic : autosar.tlc, mapping par défaut, runnables Init + Step (20 ms)
set_param(mdl, 'SystemTargetFile', 'autosar.tlc');
set_param(mdl, 'GenCodeOnly', 'on', 'GenerateReport', 'on', 'LaunchReport', 'off', ...
  'IncludeHyperlinkInReport', 'on', 'GenerateTraceInfo', 'on', ...
  'GenerateTraceReport', 'on', 'GenerateTraceReportSl', 'on', ...
  'GenerateTraceReportSf', 'on', 'GenerateTraceReportEml', 'on');
autosar.api.create(mdl, 'default');
ar = autosar.api.getAUTOSARProperties(mdl);
sm = autosar.api.getSimulinkMapping(mdl);
swc = ar.get('XmlOptions', 'ComponentQualifiedName');
ib = ar.get(swc, 'Behavior', 'PathType', 'FullyQualified');
stepOld = sm.getFunction('Periodic');
initOld = sm.getFunction('Initialize');
ar.set([ib '/' stepOld], 'Name', 'Step', 'symbol', [short '_Step']);
ar.set([ib '/' initOld], 'Name', 'Init', 'symbol', [short '_Init']);
sm.mapFunction('Periodic', 'Step');
sm.mapFunction('Initialize', 'Init');
fprintf('build_models: %s -> SWC %s, runnables Init / Step (symbols %s_Init / %s_Step)\n', ...
  mdl, swc, short, short);
end

function in_port(sys, name, n, dt, unit)
y = 60 + 80 * (n - 1);
h = add_block('built-in/Inport', [sys '/' name], 'Port', num2str(n), 'Position', [30 y 60 y + 14], ...
  'OutDataTypeStr', dt, 'PortDimensions', '1', 'SampleTime', '0.02');
if ~isempty(unit), set_param(h, 'Unit', unit); end
end

function out_port(sys, name, n, dt, unit, x)
y = 60 + 80 * (n - 1);
h = add_block('built-in/Outport', [sys '/' name], 'Port', num2str(n), 'Position', [x y x + 30 y + 14], ...
  'OutDataTypeStr', dt);
if ~isempty(unit), set_param(h, 'Unit', unit); end
end

function sys = new_subsystem(parent, name, pos, ins, outs)
sys = [parent '/' name];
add_block('built-in/SubSystem', sys, 'Position', pos);
for i = 1:numel(ins)
  y = 40 + 60 * (i - 1);
  add_block('built-in/Inport', [sys '/' ins{i}], 'Position', [30 y 60 y + 14]);
end
for i = 1:numel(outs)
  y = 40 + 60 * (i - 1);
  add_block('built-in/Outport', [sys '/' outs{i}], 'Position', [700 y 730 y + 14]);
end
end

function mref(sys, name, pos)
add_block('built-in/ModelReference', [sys '/' name], 'ModelName', name, 'SimulationMode', 'Normal', ...
  'Position', pos);
end

function L(sys, src, dst, name, logged)
h = add_line(sys, src, dst, 'autorouting', 'smart');
if nargin > 3 && ~isempty(name)
  set_param(h, 'Name', name);
end
if nargin > 4 && logged
  ph = get_param(h, 'SrcPortHandle');
  set_param(ph, 'DataLogging', 'on');
end
end

function interval(sys, name, lo, hi, pos)
add_block(lib_block('Interval Test'), [sys '/' name], 'lowlimit', num2str(lo), 'uplimit', num2str(hi), ...
  'IntervalClosedLeft', 'on', 'IntervalClosedRight', 'on', 'Position', pos);
end

function add_compare(sys, name, op, c, pos)
add_block(lib_block('Compare To Constant'), [sys '/' name], 'relop', op, 'const', c, 'Position', pos);
end

function p = lib_block(name)
load_system('simulink');
f = find_system('simulink', 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Name', name);
p = f{1};
end

function area(sys, txt, pos, rgb)
% Zone colorée (bloc Area). Repli : annotation texte simple si l'Area ne peut pas être créée.
txt = strrep(txt, '/', '-');
try
  add_block('built-in/Area', [sys '/' txt], 'Position', pos, ...
    'BackgroundColor', sprintf('[%g, %g, %g]', rgb));
catch e
  fprintf('build_models: area "%s" not created (%s), plain annotation used\n', txt, e.message);
  note(sys, txt, pos(1:2));
end
end

function note(sys, txt, xy)
a = Simulink.Annotation(sys, txt);
a.Position = [xy(1) xy(2) xy(1) + 640 xy(2) + 40];
a.FontSize = 12;
a.HorizontalAlignment = 'left';
end

function d = sf_data(ch, name, scope, dt)
d = Stateflow.Data(ch);
d.Name = name;
d.Scope = scope;
d.DataType = dt;
end

function s = sf_state(ch, label, pos)
s = Stateflow.State(ch);
s.LabelString = label;
s.Position = pos;
end

function sf_trans(ch, src, dst, label, so, do)
t = Stateflow.Transition(ch);
t.Source = src;
t.Destination = dst;
t.SourceOClock = so;
t.DestinationOClock = do;
t.LabelString = label;
end

function note_sf(ch, txt, xy)
n = Stateflow.Annotation(ch);
n.Text = txt;
n.Position = [xy(1) xy(2) 700 40];
end

function gen_folder(here)
b = fullfile(here, 'build');
if ~exist(b, 'dir'), mkdir(b); end
Simulink.fileGenControl('set', 'CacheFolder', b, 'CodeGenFolder', b, 'createDir', true);
end
