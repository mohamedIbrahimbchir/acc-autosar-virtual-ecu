function slb_add_mfun(path, pos, code, param_names)
% SLB_ADD_MFUN  MATLAB Function block with the given code.
%   param_names (optional): inputs of the function that become workspace parameters.
add_block('simulink/User-Defined Functions/MATLAB Function', path, 'Position', pos);
chart = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', path);
chart.Script = code;
if nargin > 3
  for i = 1:numel(param_names)
    d = find(chart, '-isa', 'Stateflow.Data', 'Name', param_names{i});
    d.Scope = 'Parameter';
  end
end
end
