function [a_out, limited] = acc2_sm02_limiter(a_in, a_prev, v)
% ACC2_SM02_LIMITER  SM-02 output limiter, independent of the control law.
%   Clamps the request to [a_min(v), a_max] and limits the rate of change of
%   the deceleration (whenever the previous or the new value is negative) to
%   jerk_max(v). "limited" is true when the limiter had to change the value,
%   i.e. an upstream limit failed (should never happen in nominal operation).
%#codegen
P = acc2_params();
[a_min, a_max, jerk_max] = acc2_limits(v);

a_out = min(max(a_in, a_min), a_max);
if a_out < 0 || a_prev < 0
  step = jerk_max * P.DT;
  a_out = min(max(a_out, a_prev - step), a_prev + step);
end
limited = abs(a_out - a_in) > 1e-6;
end
