function M = aeb_harness_trace_map()
% AEB_HARNESS_TRACE_MAP  Expected requirement links of acc_aeb_harness.slx: the
% vehicle-side brake arbitration (other item, modelled in the harness).

M.model = 'acc_aeb_harness';
M.chart = '';
M.blocks = {
  'Brake_Arbitration',  {'AEB-008', 'ACC-V-004'}
  };
M.states = cell(0, 2);
M.trans = cell(0, 2);
end
