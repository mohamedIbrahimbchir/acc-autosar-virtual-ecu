function [a_min, a_max, jerk_max] = acc2_limits(v)
% ACC2_LIMITS  Speed-dependent ACC authority (ACC-F-020, -021, -022).
%   a_min    most negative allowed acceleration (m/s^2): -5 below 5 m/s, -3.5 above 20 m/s
%   a_max    max acceleration (m/s^2): 2.0
%   jerk_max max rate of change of the deceleration (m/s^3): 5 below 5 m/s, 2.5 above 20 m/s
% Linear interpolation between 5 and 20 m/s. Used by SM-02 (independent of the
% lookup-table blocks of the control path) and by the takeover request.
%#codegen
P = acc2_params();
w = min(max((v - P.V_LIM_LO) / (P.V_LIM_HI - P.V_LIM_LO), 0), 1);
a_min    = -((1 - w) * P.DEC_LO  + w * P.DEC_HI);
a_max    = P.ACC_MAX;
jerk_max = (1 - w) * P.JERK_LO + w * P.JERK_HI;
end
