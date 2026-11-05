function [fault, st] = acc2_sm04_monitor(state, a_req, st)
% ACC2_SM04_MONITOR  SM-04 state-machine monitor.
%   state: 0 OFF, 1 STANDBY, 2 ACTIVE.SPEED, 3 ACTIVE.FOLLOWING
%   st = [prev_state; initialised]  (2x1, zeros at start)
%   Fault if (a) a transition not in the allowed list occurs, or (b) the request
%   is positive while ACC is not ACTIVE (SG-01, SG-03).
%   Allowed: OFF<->STANDBY, STANDBY->SPEED, ACTIVE->STANDBY, ACTIVE->OFF,
%            SPEED<->FOLLOWING (activation always enters SPEED first).
%#codegen
allowed = false(4, 4);                 % allowed(from+1, to+1)
allowed(1, 2) = true;                  % OFF -> STANDBY
allowed(2, 1) = true;                  % STANDBY -> OFF
allowed(2, 3) = true;                  % STANDBY -> SPEED
allowed(3, 2) = true;  allowed(4, 2) = true;   % ACTIVE -> STANDBY
allowed(3, 1) = true;  allowed(4, 1) = true;   % ACTIVE -> OFF
allowed(3, 4) = true;  allowed(4, 3) = true;   % SPEED <-> FOLLOWING

s = round(state);
fault = s < 0 || s > 3;
if ~fault && st(2) > 0.5 && s ~= st(1)
  fault = ~allowed(st(1) + 1, s + 1);
end
if ~fault && s <= 1 && a_req > 1e-6
  fault = true;
end
if s >= 0 && s <= 3
  st = [s; 1];
end
end
