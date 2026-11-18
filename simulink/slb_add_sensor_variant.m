function slb_add_sensor_variant(mdl, name, pos)
% SLB_ADD_SENSOR_VARIANT  Forward sensor of the MIL harnesses as a Variant Subsystem.
%   In : 1 v_ego 2 d1 3 v1 4 y1 5 p1 6 d2 7 v2 8 y2 9 p2 10 blank   (see build_radar.m)
%   Out: 1 v_ego_m 2 d_sel 3 v_sel 4 y_sel 5 valid_sel 6 fresh 7 sel_id
%        8 d_alt 9 v_alt 10 y_alt 11 valid_alt 12 n_conf 13 new_meas
%   Choices (base-workspace variable SENSOR_MODEL):
%     IDEAL (SENSOR_MODEL == 1): ground truth of object 1 (Stage 9/10 behaviour, valid
%                                while d1 < 250 m); object 2 and blank ignored
%     RADAR (SENSOR_MODEL == 2): radar_model.slx (Stage 11b onwards)
ins = {'v_ego', 'd1', 'v1', 'y1', 'p1', 'd2', 'v2', 'y2', 'p2', 'blank'};
outs = {'v_ego_m', 'd_sel', 'v_sel', 'y_sel', 'valid_sel', 'fresh', 'sel_id', ...
        'd_alt', 'v_alt', 'y_alt', 'valid_alt', 'n_conf', 'new_meas'};
vss = [mdl '/' name];
add_block('simulink/Ports & Subsystems/Variant Subsystem', vss, 'Position', pos);
lns = find_system(vss, 'MatchFilter', @Simulink.match.allVariants, 'SearchDepth', 1, ...
                  'FindAll', 'on', 'Type', 'line');
if ~isempty(lns)
  delete_line(lns);
end
blks = find_system(vss, 'MatchFilter', @Simulink.match.allVariants, 'SearchDepth', 1, 'Type', 'Block');
for i = 2:numel(blks)
  delete_block(blks{i});
end
slb_add_ports(vss, ins, outs);

% --- IDEAL ---------------------------------------------------------------------------
k = [vss '/IDEAL'];
add_block('simulink/Ports & Subsystems/Subsystem', k, 'Position', [300, 50, 500, 650]);
delete_line(k, 'In1/1', 'Out1/1');  delete_block([k '/In1']);  delete_block([k '/Out1']);
slb_add_ports(k, ins, outs);
set_param(k, 'VariantControl', 'SENSOR_MODEL == 1');
slb_add_mfun([k '/ideal'], [300, 30, 500, 700], strjoin({
  'function [v_ego_m, d_sel, v_sel, y_sel, valid_sel, fresh, sel_id, d_alt, v_alt, y_alt, valid_alt, n_conf, new_meas] = ideal(v_ego, d1, v1, y1, p1)'
  '% Ideal sensor (Stages 9/10): ground truth of object 1, valid while closer than 250 m.'
  'v_ego_m = v_ego;  d_sel = d1;  v_sel = v1;  y_sel = y1;'
  'valid_sel = double(p1 > 0.5 && d1 < 250);'
  'fresh = 1;  sel_id = valid_sel;  n_conf = valid_sel;'
  'd_alt = 0;  v_alt = 0;  y_alt = 0;  valid_alt = 0;'
  'new_meas = 1;                  % a new (ideal) measurement every 20 ms'
  }, newline));
for i = 1:5
  slb_link(k, [ins{i} '/1'], sprintf('ideal/%d', i));
end
for i = 6:10
  add_block('simulink/Sinks/Terminator', [k '/unused_' ins{i}], 'Position', [150, 30 + 60 * i, 170, 50 + 60 * i]);
  slb_link(k, [ins{i} '/1'], ['unused_' ins{i} '/1']);
end
for i = 1:numel(outs)
  slb_link(k, sprintf('ideal/%d', i), [outs{i} '/1']);
end

% --- RADAR -----------------------------------------------------------------------------
r = [vss '/RADAR'];
add_block('simulink/Ports & Subsystems/Subsystem', r, 'Position', [300, 700, 500, 1300]);
delete_line(r, 'In1/1', 'Out1/1');  delete_block([r '/In1']);  delete_block([r '/Out1']);
slb_add_ports(r, ins, outs);
set_param(r, 'VariantControl', 'SENSOR_MODEL == 2');
add_block('simulink/Ports & Subsystems/Model', [r '/Radar'], 'ModelName', 'radar_model', ...
          'SimulationMode', 'Normal', 'Position', [300, 30, 500, 700]);
for i = 1:numel(ins)
  slb_link(r, [ins{i} '/1'], sprintf('Radar/%d', i));
end
for i = 1:numel(outs)
  slb_link(r, sprintf('Radar/%d', i), [outs{i} '/1']);
end
end
