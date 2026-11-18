function [inputs_ok, fault, st] = acc2_sm01_plausibility(v_ego, v_lead, d, target_valid, fresh, new_meas, st)
% ACC2_SM01_PLAUSIBILITY  SM-01 input plausibility: range, rate and freshness.
%   Every 20 ms step (ego-speed signal, sensor alive):
%     freshness, ego-speed range, ego-speed rate over the elapsed time since the last
%     plausible sample, |v - v_ref| <= SM01_DV_MAX * (t - t_ref) (Stage 11b: a single noisy
%     step during hard braking no longer latches a fault); debounced over SM01_DEBOUNCE steps.
%   Only on a NEW radar measurement (new_meas = 1; Stage 11b, the radar cycle is 72 ms):
%     distance range, target-speed range (>= SM01_VT_MIN: measurement tolerance for a
%     stationary target), distance rate over the real time since the last plausible
%     scan; debounced over SM01_DEBOUNCE consecutive bad scans. Between scans the
%     target status of the last scan is held. With an ideal sensor (new_meas = 1 every
%     step) this is the Stage 9 behaviour.
%   A fault is declared when either counter reaches SM01_DEBOUNCE and cleared when both
%   are back to 0.
%   st = [v_ref; d_prev; tv_prev; bad_steps; initialised; bad_scans; t_since_ref; tgt_ok;
%         t_since_vref]  (9x1, zeros at start)
%#codegen
P = acc2_params();
init = st(5) > 0.5;

% --- per step: freshness, ego speed -----------------------------------------------
ok_step = fresh > 0.5 && v_ego >= 0 && v_ego <= P.SM01_V_MAX;
st(9) = st(9) + P.DT;                              % time since the reference sample
if init
  ok_step = ok_step && abs(v_ego - st(1)) <= P.SM01_DV_MAX * st(9);
end
if ok_step || ~init
  st(1) = v_ego;                                   % reference for the rate check
  st(9) = 0;
end
if ok_step
  st(4) = 0;
else
  st(4) = min(st(4) + 1, P.SM01_DEBOUNCE);
end

% --- per new measurement: target data ---------------------------------------------------
st(7) = st(7) + P.DT;
if new_meas > 0.5 || ~init
  ok_tgt = true;
  if target_valid > 0.5
    ok_tgt = d >= 0 && d <= P.SM01_D_MAX && v_lead >= P.SM01_VT_MIN && v_lead <= P.SM01_V_MAX;
    if init && st(3) > 0.5                         % same target in the reference scan
      ok_tgt = ok_tgt && abs(d - st(2)) <= P.SM01_DD_MAX * st(7);
    end
  end
  if ok_tgt
    st(6) = 0;
    st(2) = d;  st(3) = double(target_valid > 0.5);  st(7) = 0;   % new reference scan
  else
    st(6) = min(st(6) + 1, P.SM01_DEBOUNCE);
  end
  st(8) = double(ok_tgt);
end

fault = st(4) >= P.SM01_DEBOUNCE || st(6) >= P.SM01_DEBOUNCE;
inputs_ok = ~fault;
st(5) = 1;
end
