function [inputs_ok, fault, st] = acc2_sm01_plausibility(v_ego, v_lead, d, target_valid, fresh, st)
% ACC2_SM01_PLAUSIBILITY  SM-01 input plausibility: range, rate and freshness.
%   st = [v_prev; d_prev; tv_prev; bad_count; initialised]  (5x1, zeros at start)
%   A fault is declared after SM01_DEBOUNCE consecutive invalid samples and
%   cleared at the first valid sample.
%#codegen
P = acc2_params();

ok = fresh > 0.5;                                        % freshness
ok = ok && v_ego >= 0 && v_ego <= P.SM01_V_MAX;          % range
if target_valid > 0.5
  ok = ok && d >= 0 && d <= P.SM01_D_MAX && v_lead >= 0 && v_lead <= P.SM01_V_MAX;
end
if st(5) > 0.5                                           % rate (after first sample)
  ok = ok && abs(v_ego - st(1)) <= P.SM01_DV_MAX * P.DT;
  if target_valid > 0.5 && st(3) > 0.5                   % same target in both samples
    ok = ok && abs(d - st(2)) <= P.SM01_DD_MAX * P.DT;
  end
end

if ok
  bad = 0;
else
  bad = min(st(4) + 1, P.SM01_DEBOUNCE);
end
fault = bad >= P.SM01_DEBOUNCE;
inputs_ok = ~fault;

% Store only plausible values as reference for the rate check
if ok || st(5) < 0.5
  st = [v_ego; d; double(target_valid > 0.5); bad; 1];
else
  st(4) = bad;
end
end
