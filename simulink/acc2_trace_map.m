function M = acc2_trace_map()
% ACC2_TRACE_MAP  Expected requirement links of acc_controller_v2.slx (single source).
% Used by build_acc_v2.m (to create the links) and tests/check_traceability.m
% (to check that every link still points to the requirement with this custom Id).
%   M.blocks : {block path relative to the model, {requirement Ids}}
%   M.states : {Stateflow state name, {Ids}}
%   M.trans  : {unique text of the transition label, {Ids}}

M.model = 'acc_controller_v2';
M.chart = 'ACC_StateMachine';

M.blocks = {
  'HMI_Inputs',               {'ACC-F-032'}
  'HMI_Inputs/gap_selector',  {'ACC-F-011', 'ACC-F-012', 'ACC-F-032'}
  'SM01_InputPlausibility',   {'SM-01'}
  'LSRA_VLow',                {'ACC-F-005'}
  'ControlLaw_Core',          {'ACC-F-002', 'ACC-F-010', 'ACC-F-013', 'ACC-F-014'}
  'Mode_Hysteresis',          {'ACC-F-003'}
  'Driver_Overrides',         {'ACC-F-005', 'ACC-F-031'}
  'ISO_Limits',               {'ACC-F-020', 'ACC-F-021', 'ACC-F-022'}
  'Takeover_Request',         {'ACC-F-023'}
  'SM03_Degradation',         {'SM-03', 'SG-01', 'SG-05'}
  'SM02_OutputLimiter',       {'SM-02', 'SG-01', 'SG-02'}
  'SM04_StateMonitor',        {'SM-04', 'SG-03'}
  'HMI_Outputs',              {'ACC-F-025', 'ACC-F-033', 'SG-04'}
  };

M.states = {
  'OFF',       {'ACC-F-001'}
  'STANDBY',   {'ACC-F-001'}
  'ACTIVE',    {'ACC-F-001', 'ACC-F-032'}
  'SPEED',     {'ACC-F-002', 'ACC-F-003'}
  'FOLLOWING', {'ACC-F-002', 'ACC-F-003'}
  };

M.trans = {
  'trans_id = 1;',  {'ACC-F-001'}
  'trans_id = 2;',  {'ACC-F-001', 'ACC-F-007'}
  'trans_id = 3;',  {'ACC-F-005', 'ACC-F-032'}
  'trans_id = 4;',  {'ACC-F-005', 'ACC-F-032'}
  'trans_id = 5;',  {'ACC-F-030', 'SG-03'}
  'trans_id = 6;',  {'ACC-F-001'}
  'trans_id = 7;',  {'ACC-F-001'}
  'trans_id = 8;',  {'ACC-F-007', 'SG-04'}
  'trans_id = 9;',  {'ACC-F-003'}
  'trans_id = 10;', {'ACC-F-003'}
  };
end
