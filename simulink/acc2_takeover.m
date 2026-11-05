function [tor, a_need, st] = acc2_takeover(active, in_range, v_ego, v_lead, d, below_vlow, st)
% ACC2_TAKEOVER  Takeover request (ACC-F-023, LSRA ACC-F-005, SOTIF TC-02).
%   Needed deceleration = max of two estimates:
%   (1) lead at constant speed: match the lead speed before the clearance drops
%       to c_min:                       a1 = v_rel^2 / (2 (d - c_min))
%   (2) lead braking (filtered lead deceleration a_l < -0.5 m/s^2): stop behind
%       the stopping lead:              a2 = v_ego^2 / (2 (d - c_min + v_lead^2 / (2 |a_l|)))
%   TOR when ACTIVE and (a_need > TOR_FACTOR * authority, or below v_low);
%   held TOR_HOLD seconds after the cause disappears.
%   st = [hold_count; v_lead_prev; a_lead_filt; initialised]  (4x1, zeros at start)
%#codegen
P = acc2_params();
[a_min, ~, ~] = acc2_limits(v_ego);

% Lead deceleration estimate: derivative of v_lead, first-order filter (0.2 s)
if st(4) > 0.5
  alpha = P.DT / (0.2 + P.DT);
  a_l = st(3) + alpha * ((v_lead - st(2)) / P.DT - st(3));
else
  a_l = 0;
end

gap = max(d - P.D_MIN, 0.5);
a_need = 0;
if in_range
  v_rel = v_ego - v_lead;
  if v_rel > 0
    a_need = v_rel^2 / (2 * gap);
  end
  if a_l < -0.5
    a_need = max(a_need, v_ego^2 / (2 * (gap + v_lead^2 / (2 * abs(a_l)))));
  end
end
cause = active && ((in_range && a_need > P.TOR_FACTOR * abs(a_min)) || below_vlow);

if cause
  hold = P.TOR_HOLD / P.DT;
else
  hold = max(st(1) - 1, 0);
end
tor = cause || hold > 0;
st = [hold; v_lead; a_l; 1];
end
