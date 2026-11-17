function slb_add_plant_variant(mdl, name, pos)
% SLB_ADD_PLANT_VARIANT  Plant of the MIL harnesses as a Variant Subsystem.
%   In : 1 a_acc  2 a_aeb  3 brake_pedal  4 accel_pedal  5 a_brake  6 a_accel
%        7 acc_force  8 slope
%   Out: 1 v  2 x  3 a (achieved)  4 a_cmd (arbitrated request)  5 a_acc_used
%   Choices (base-workspace variable PLANT_MODEL):
%     KINEMATIC (PLANT_MODEL == 1): esc_arbitration + v1 first-order lag plant
%                                   (tau 0.5 s, a in [-9, 3]); Stage 9/10 reference
%     DYNAMIC   (PLANT_MODEL == 2): vehicle_model.slx (Stage 11 onwards), with a one-cycle
%                                   (20 ms) CAN delay on a_acc and a_aeb (ECU -> ESC)
ins = {'a_acc', 'a_aeb', 'brake_pedal', 'accel_pedal', 'a_brake', 'a_accel', 'acc_force', 'slope'};
outs = {'v', 'x', 'a', 'a_cmd', 'a_acc_used'};
vss = [mdl '/' name];
add_block('simulink/Ports & Subsystems/Variant Subsystem', vss, 'Position', pos);
% start from an empty variant subsystem
% (MatchFilter allVariants: also find the inactive default choices of the library block)
lns = find_system(vss, 'MatchFilter', @Simulink.match.allVariants, 'SearchDepth', 1, ...
                  'FindAll', 'on', 'Type', 'line');
if ~isempty(lns)
  delete_line(lns);
end
blks = find_system(vss, 'MatchFilter', @Simulink.match.allVariants, 'SearchDepth', 1, 'Type', 'Block');
for i = 2:numel(blks)                 % blks{1} is the variant subsystem itself
  delete_block(blks{i});
end
slb_add_ports(vss, ins, outs);

% --- KINEMATIC choice ----------------------------------------------------------------
k = [vss '/KINEMATIC'];
add_block('simulink/Ports & Subsystems/Subsystem', k, 'Position', [300, 50, 500, 250]);
delete_line(k, 'In1/1', 'Out1/1');  delete_block([k '/In1']);  delete_block([k '/Out1']);
slb_add_ports(k, ins, outs);
set_param(k, 'VariantControl', 'PLANT_MODEL == 1');
slb_add_mfun([k '/arbitration'], [150, 40, 330, 440], strjoin({
  'function [a_cmd, a_acc_used] = arbitration(a_acc, a_aeb, brake_pedal, accel_pedal, a_brake, a_accel, acc_force)'
  '[a_cmd, a_acc_used] = esc_arbitration(a_acc, a_aeb, brake_pedal, accel_pedal, a_brake, a_accel, acc_force);'
  }, newline));
for i = 1:7
  slb_link(k, [ins{i} '/1'], sprintf('arbitration/%d', i));
end
add_block('simulink/Sinks/Terminator', [k '/slope_unused'], 'Position', [150, 480, 170, 500]);
slb_link(k, 'slope/1', 'slope_unused/1');
add_block('simulink/Discontinuities/Saturation', [k '/sat'], 'UpperLimit', '3', 'LowerLimit', '-9', ...
          'Position', [400, 60, 440, 100]);
add_block('simulink/Math Operations/Sum', [k '/lag_sum'], 'Inputs', '+-', 'IconShape', 'rectangular', ...
          'Position', [480, 55, 510, 105]);
add_block('simulink/Math Operations/Gain', [k '/inv_tau'], 'Gain', '1/0.5', 'Position', [540, 60, 580, 100]);
slb_add_dti(k, 'Int_a', [620, 60, 660, 100], '0', '3', '-9');
slb_add_dti(k, 'Int_v', [700, 60, 740, 100], 'v_ego0', 'inf', '0');
slb_add_dti(k, 'Int_x', [780, 60, 820, 100], '0', '', '');
slb_link(k, 'arbitration/1', 'sat/1');
slb_link(k, 'sat/1', 'lag_sum/1');   slb_link(k, 'Int_a/1', 'lag_sum/2');
slb_link(k, 'lag_sum/1', 'inv_tau/1'); slb_link(k, 'inv_tau/1', 'Int_a/1');
slb_link(k, 'Int_a/1', 'Int_v/1');   slb_link(k, 'Int_v/1', 'Int_x/1');
slb_link(k, 'Int_v/1', 'v/1');       slb_link(k, 'Int_x/1', 'x/1');
slb_link(k, 'Int_a/1', 'a/1');
slb_link(k, 'arbitration/1', 'a_cmd/1');
slb_link(k, 'arbitration/2', 'a_acc_used/1');

% --- DYNAMIC choice -------------------------------------------------------------------
d = [vss '/DYNAMIC'];
add_block('simulink/Ports & Subsystems/Subsystem', d, 'Position', [300, 300, 500, 500]);
delete_line(d, 'In1/1', 'Out1/1');  delete_block([d '/In1']);  delete_block([d '/Out1']);
slb_add_ports(d, ins, outs);
set_param(d, 'VariantControl', 'PLANT_MODEL == 2');
add_block('simulink/Ports & Subsystems/Model', [d '/Vehicle'], 'ModelName', 'vehicle_model', ...
          'SimulationMode', 'Normal', 'Position', [300, 40, 500, 480]);
% CAN transmission ACC ECU / AEB ECU -> ESC ECU: one bus cycle (20 ms) on the controller
% commands a_acc and a_aeb (assumption under ACC-V-002, docs/vehicle_model.md). It also
% breaks the artificial algebraic loop of the referenced model (Normal mode treats all
% outputs of a referenced model as direct feedthrough). DYNAMIC only; KINEMATIC unchanged.
for i = 1:numel(ins)
  if i <= 2
    dly = sprintf('can_delay_%s', ins{i});
    add_block('simulink/Discrete/Unit Delay', [d '/' dly], 'InitialCondition', '0', ...
              'SampleTime', '0.02', 'Position', [150, 25 + 60 * (i - 1), 180, 55 + 60 * (i - 1)]);
    slb_link(d, [ins{i} '/1'], [dly '/1']);
    slb_link(d, [dly '/1'], sprintf('Vehicle/%d', i));
  else
    slb_link(d, [ins{i} '/1'], sprintf('Vehicle/%d', i));
  end
end
for i = 1:numel(outs)
  slb_link(d, sprintf('Vehicle/%d', i), [outs{i} '/1']);
end
end
