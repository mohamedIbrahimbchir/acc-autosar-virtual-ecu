function M = aeb_trace_map()
% AEB_TRACE_MAP  Expected requirement links of aeb_controller.slx (single source).
% Used by build_aeb.m (creates the links) and tests/check_traceability.m.

M.model = 'aeb_controller';
M.chart = 'AEB_StateMachine';

M.blocks = {
  'Input_Check',        {'AEB-009'}
  'Threat_Assessment',  {'AEB-002', 'AEB-005', 'AEB-007', 'AEB-011'}
  'Speed_Range',        {'AEB-004'}
  'Driver_Interrupt',   {'AEB-006'}
  'Deactivation',       {'AEB-001'}
  'Brake_Demand',       {'AEB-003'}
  'Warning_Outputs',    {'AEB-002', 'AEB-009', 'AEB-001'}
  };

M.states = {
  'OPERATIONAL',  {'AEB-001'}
  'FCW',          {'AEB-002'}
  'PARTIAL',      {'AEB-003'}
  'FULL',         {'AEB-003'}
  'INTERRUPTED',  {'AEB-006'}
  'FAULT',        {'AEB-009'}
  'DEACTIVATED',  {'AEB-001'}
  };

M.trans = {
  'trans_id = 1;',  {'AEB-002'}
  'trans_id = 2;',  {'AEB-002', 'AEB-003'}
  'trans_id = 4;',  {'AEB-002', 'AEB-003'}
  'trans_id = 8;',  {'AEB-006'}
  'trans_id = 9;',  {'AEB-006'}
  'trans_id = 11;', {'AEB-009'}
  'trans_id = 13;', {'AEB-001'}
  };
end
