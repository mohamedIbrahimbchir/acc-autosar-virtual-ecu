function M = vehicle_trace_map()
% VEHICLE_TRACE_MAP  Expected requirement links of vehicle_model.slx (single source).
% Used by build_vehicle.m (creates the links) and tests/check_traceability.m.
% (Replaces aeb_harness_trace_map: the brake arbitration moved from the Stage 10
% harness into the ESC block of the vehicle model in Stage 11a.)

M.model = 'vehicle_model';
M.chart = '';
M.blocks = {
  'ESC_Brake_Arbitration',  {'ACC-V-002', 'ACC-V-004', 'AEB-008'}
  'Powertrain',             {'ACC-V-001'}
  'Brake_System',           {'ACC-V-001'}
  'Longitudinal_Dynamics',  {'ACC-V-001', 'ACC-V-003'}
  };
M.states = cell(0, 2);
M.trans = cell(0, 2);
end
