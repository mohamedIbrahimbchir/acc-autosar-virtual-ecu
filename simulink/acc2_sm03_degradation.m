function [a_out, tor_fault, st] = acc2_sm03_degradation(a_in, active, fault, v, st)
% ACC2_SM03_DEGRADATION  SM-03 degradation ramp.
%   st = [a_prev; tor_count]  (2x1, zeros at start)
%   ACTIVE      : request passed through.
%   not ACTIVE  : a positive request is removed at once (SG-01, SG-03); a negative
%                 request is ramped to 0 at the jerk limit (no step, ACC-F-022).
%   fault       : takeover request for SM03_TOR_TIME after the fault (SG-04, SG-05).
%#codegen
P = acc2_params();
[~, ~, jerk_max] = acc2_limits(v);

if active
  a_out = a_in;
elseif st(1) > 0
  a_out = 0;
else
  a_out = min(0, st(1) + jerk_max * P.DT);
end

if fault
  cnt = P.SM03_TOR_TIME / P.DT;
else
  cnt = max(st(2) - 1, 0);
end
tor_fault = cnt > 0;
st = [a_out; cnt];
end
