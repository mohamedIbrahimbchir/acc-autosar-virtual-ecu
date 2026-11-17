function slb_add_dti(sys, name, pos, ic, upper, lower, ts)
% SLB_ADD_DTI  Forward-Euler discrete-time integrator, optional output limits.
if nargin < 7
  ts = '0.02';
end
p = {'IntegratorMethod', 'Integration: Forward Euler', 'gainval', '1.0', ...
     'InitialCondition', ic, 'SampleTime', ts, 'Position', pos};
if ~isempty(upper)
  p = [p, {'LimitOutput', 'on', 'UpperSaturationLimit', upper, 'LowerSaturationLimit', lower}];
end
add_block('simulink/Discrete/Discrete-Time Integrator', [sys '/' name], p{:});
end
