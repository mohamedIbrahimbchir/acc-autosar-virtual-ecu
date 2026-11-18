function [fault, sample_ok, st] = aeb_input_check(v_ego, v_tgt, d, valid, fresh, sensor_fault, new_meas, st)
% AEB_INPUT_CHECK  Failure detection for the failure warning (AEB-009, R152 §5.1.4.1).
%   Every 20 ms step: sensor self-diagnosis flag, freshness, ego-speed range and rate over
%     the elapsed time since the last plausible sample, |v - v_ref| <= DV_MAX_PLAUS *
%     (t - t_ref) (Stage 11b); debounced over CHECK_DEBOUNCE steps.
%   Only on a NEW radar measurement (new_meas = 1; Stage 11b, radar cycle 72 ms): distance
%     range and target-speed range (>= V_TGT_MIN: measurement tolerance for a stationary
%     target); debounced over CHECK_DEBOUNCE consecutive bad scans; the status of the last
%     scan is held between scans. (No distance-rate check: open issue OI-02.)
%   sample_ok : the current step and the last scan are plausible. Used at once to block
%               the start of FCW / braking on bad data.
%   fault     : either counter at CHECK_DEBOUNCE (failure warning, state FAULT); cleared
%               when both are back to 0.
%   st = [bad_steps; v_ego_ref; initialised; bad_scans; tgt_ok; t_since_vref]  (6x1, zeros at start)
%#codegen
P = aeb_params();
init = st(3) > 0.5;

ok_step = sensor_fault < 0.5 && fresh > 0.5 && v_ego >= 0 && v_ego <= P.V_MAX_PLAUS;
st(6) = st(6) + P.DT;                % time since the reference sample
if init
  ok_step = ok_step && abs(v_ego - st(2)) <= P.DV_MAX_PLAUS * st(6);
end
if ok_step || ~init
  st(2) = v_ego;                     % keep the last plausible speed as rate reference
  st(6) = 0;
end
if ok_step
  st(1) = 0;
else
  st(1) = min(st(1) + 1, P.CHECK_DEBOUNCE);
end

if new_meas > 0.5 || ~init
  ok_tgt = true;
  if valid > 0.5
    ok_tgt = d >= 0 && d <= P.D_MAX_PLAUS && v_tgt >= P.V_TGT_MIN && v_tgt <= P.V_MAX_PLAUS;
  end
  if ok_tgt
    st(4) = 0;
  else
    st(4) = min(st(4) + 1, P.CHECK_DEBOUNCE);
  end
  st(5) = double(ok_tgt);
end

sample_ok = ok_step && st(5) > 0.5;
fault = st(1) >= P.CHECK_DEBOUNCE || st(4) >= P.CHECK_DEBOUNCE;
st(3) = 1;
end
