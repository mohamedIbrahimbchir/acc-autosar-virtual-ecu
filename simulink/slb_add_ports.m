function slb_add_ports(sys, in_names, out_names, sample_time)
% SLB_ADD_PORTS  Add named inports (left) and outports (right) to a system.
%   sample_time (optional): sample time of the inports (e.g. '0.02' for a root level)
for i = 1:numel(in_names)
  y = 40 + 60 * (i - 1);
  p = {'Position', [20, y, 50, y + 14]};
  if nargin > 3
    p = [p, {'SampleTime', sample_time}]; %#ok<AGROW>
  end
  add_block('simulink/Sources/In1', [sys '/' in_names{i}], p{:});
end
for i = 1:numel(out_names)
  y = 40 + 60 * (i - 1);
  add_block('simulink/Sinks/Out1', [sys '/' out_names{i}], 'Position', [900, y, 930, y + 14]);
end
end
