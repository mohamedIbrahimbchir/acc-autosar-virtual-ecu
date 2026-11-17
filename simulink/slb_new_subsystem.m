function s = slb_new_subsystem(parent, name, pos, in_names, out_names)
% SLB_NEW_SUBSYSTEM  Empty subsystem with named ports (inports left, outports right).
s = [parent '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', s, 'Position', pos);
delete_line(s, 'In1/1', 'Out1/1');
delete_block([s '/In1']);
delete_block([s '/Out1']);
slb_add_ports(s, in_names, out_names);
end
