function M = radar_trace_map()
% RADAR_TRACE_MAP  Expected requirement links of radar_model.slx (single source).
% Used by build_radar.m (creates the links) and tests/check_traceability.m.
M.model = 'radar_model';
M.chart = '';
M.blocks = {
  'Ego_Speed_Sensor',  {'ACC-S-003'}
  'Radar_Sensor',      {'ACC-S-001', 'ACC-S-002', 'ACC-S-003'}
  'Tracker',           {'ACC-S-003', 'ACC-F-004'}
  'Target_Selection',  {'ACC-F-004', 'ACC-S-004', 'SG-06'}
  };
M.states = cell(0, 2);
M.trans = cell(0, 2);
end
