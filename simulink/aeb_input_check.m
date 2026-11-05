function [fault, sample_ok, st] = aeb_input_check(v_ego, v_tgt, d, valid, fresh, sensor_fault, st)
% AEB_INPUT_CHECK  Failure detection for the failure warning (AEB-009, R152 §5.1.4.1).
%   sample_ok : the current sample is plausible (sensor flag, freshness, range, ego-speed
%               rate). Used at once to block the start of FCW / braking on a bad sample.
%   fault     : CHECK_DEBOUNCE consecutive bad samples (failure warning, state FAULT),
%               cleared at the first good sample.
%   st = [bad_count; v_ego_prev; initialised]  (3x1, zeros at start)
%#codegen
P = aeb_params();
ok = sensor_fault < 0.5 && fresh > 0.5 && v_ego >= 0 && v_ego <= P.V_MAX_PLAUS;
if valid > 0.5
  ok = ok && d >= 0 && d <= P.D_MAX_PLAUS && v_tgt >= 0 && v_tgt <= P.V_MAX_PLAUS;
end
if st(3) > 0.5
  ok = ok && abs(v_ego - st(2)) <= P.DV_MAX_PLAUS * P.DT;
end
sample_ok = ok;
if ok
  cnt = 0;
  v_ref = v_ego;
else
  cnt = min(st(1) + 1, P.CHECK_DEBOUNCE);
  v_ref = st(2);                 % keep the last plausible speed as rate reference
  if st(3) < 0.5
    v_ref = v_ego;
  end
end
fault = cnt >= P.CHECK_DEBOUNCE;
st = [cnt; v_ref; 1];
end
