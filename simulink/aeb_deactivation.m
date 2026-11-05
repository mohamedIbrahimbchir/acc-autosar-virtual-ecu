function [deact_req, st] = aeb_deactivation(off_btn, v_ego, st)
% AEB_DEACTIVATION  Manual deactivation request (AEB-001, R152 §5.4.1.2, §5.4.1.4).
%   Two deliberate actions: two presses of the off button within DEACT_WINDOW, and
%   only below 10 km/h (a press above 10 km/h is ignored and resets the sequence).
%   The AEB is reinstated at every new start (state reset at simulation start).
%   st = [btn_prev; presses; timer]  (3x1, zeros at start)
%#codegen
P = aeb_params();
edge = off_btn > 0.5 && st(1) < 0.5;
presses = st(2);
timer = st(3);
if presses > 0
  timer = timer + P.DT;
  if timer > P.DEACT_WINDOW
    presses = 0;
    timer = 0;
  end
end
deact_req = false;
if edge
  if v_ego <= P.DEACT_V_MAX
    presses = presses + 1;
    if presses >= 2
      deact_req = true;
      presses = 0;
      timer = 0;
    end
  else
    presses = 0;                 % not possible above 10 km/h
    timer = 0;
  end
end
st = [double(off_btn > 0.5); presses; timer];
end
