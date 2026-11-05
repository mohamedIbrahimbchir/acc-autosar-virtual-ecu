function [fcw_cond, pb_cond, fb_cond, risk_gone, ttc, a_need, st] = aeb_threat(v_ego, v_tgt, d, valid, in_path, st)
% AEB_THREAT  Threat assessment of the AEB / FCW function.
%   Required deceleration to stop D_MARGIN behind the target, with the remaining brake
%   lag tau (constant-speed target), or behind a braking target that comes to a stop:
%     a_const = v_rel^2 / (2 (d - D_MARGIN - v_rel*tau))
%     a_stop  = v_ego^2 / (2 (d - D_MARGIN - v_ego*tau + v_tgt^2 / (2 |a_tgt|)))
%   a_need = max(a_const, a_stop). Expressed as a time to collision, the partial-braking
%   trigger is TTC <= v_rel / (2 A_PB) + tau + D_MARGIN / v_rel (speed dependent).
%   Brake lag: tau = TAU_BRAKE * (1 - a_ego_dec / |DEMAND_PB|), limited to [0, TAU_BRAKE]:
%   the build-up lag applies only to the part of the deceleration not yet applied (when
%   ACC already brakes, AEB must not over-estimate the needed deceleration).
%   fcw_cond  : FCW (hysteresis): the partial-braking trigger is predicted within
%               T_FCW_LEAD (constant closing speed), or time gap < THW_FCW while closing (AEB-011)
%   pb_cond   : a_need >= A_PB  (partial braking -5 m/s^2)
%   fb_cond   : a_need >= A_FB  (full braking -9 m/s^2)
%   AEB uses only its own sensor inputs (no ACC signal): an ACC fault must not
%   suppress AEB (independence, HARA A-04).
%   risk_gone : no relevant target, not closing in, or (no FCW and a_need < A_RELEASE)
%   st = [v_tgt_prev; a_tgt_filt; fcw_latched; initialised; v_ego_prev; a_ego_filt]
%        (6x1, zeros at start)
%   Only targets that are valid AND in the ego path are considered (AEB-007).
%#codegen
P = aeb_params();

if st(4) > 0.5
  a_t = st(2) + P.DT / (P.LEAD_FILT_T + P.DT) * ((v_tgt - st(1)) / P.DT - st(2));
  a_e = st(6) + P.DT / (P.EGO_FILT_T + P.DT) * ((v_ego - st(5)) / P.DT - st(6));
else
  a_t = 0;
  a_e = 0;
end
tau = P.TAU_BRAKE * min(max(1 - max(-a_e, 0) / abs(P.DEMAND_PB), 0), 1);

relevant = valid > 0.5 && in_path > 0.5;
v_rel = v_ego - v_tgt;
gap = d - P.D_MARGIN;
a_need = 0;
a_need_fcw = 0;
if relevant
  if v_rel > 0
    a_need     = v_rel^2 / (2 * max(gap - v_rel * tau, 0.1));
    a_need_fcw = v_rel^2 / (2 * max(gap - v_rel * (tau + P.T_FCW_LEAD), 0.1));
  end
  if a_t < -P.LEAD_DEC_MIN
    d_stop = v_tgt^2 / (2 * abs(a_t));
    a_need = max(a_need, v_ego^2 / (2 * max(gap - v_ego * tau + d_stop, 0.1)));
    a_need_fcw = max(a_need_fcw, v_ego^2 / ...
                     (2 * max(gap - v_ego * tau - max(v_rel, 0) * P.T_FCW_LEAD + d_stop, 0.1)));
  end
end

if v_rel > 0
  ttc = d / v_rel;
else
  ttc = 999;
end
if v_ego > 0.1
  thw = d / v_ego;
else
  thw = 999;
end

close_follow = relevant && thw < P.THW_FCW && v_rel > P.V_REL_FCW;
fcw_on  = relevant && (a_need_fcw >= P.A_PB || close_follow);
fcw_off = ~relevant || (a_need_fcw < P.A_FCW_OFF * P.A_PB && ~close_follow);
fcw_cond = fcw_on || (st(3) > 0.5 && ~fcw_off);

pb_cond = relevant && a_need >= P.A_PB;
fb_cond = relevant && a_need >= P.A_FB;
risk_gone = ~relevant || v_rel <= P.V_REL_RELEASE || (~fcw_cond && a_need < P.A_RELEASE);

st = [v_tgt; a_t; double(fcw_cond); 1; v_ego; a_e];
end
