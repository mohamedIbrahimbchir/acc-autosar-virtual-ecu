function [sel, alt, n_conf, fresh, st] = radar_select(trk, new_scan, st)
% RADAR_SELECT  Target selection and target-loss handling (Stage 11b, ACC-F-004, SG-06,
% ACC-S-004). Shared by ACC and AEB (one radar; dependent failure -> docs/safety_concept.md).
%   trk     N_TRK x 9 tracks (radar_tracker.m)
%   sel     [d v_tgt y valid id] closest confirmed track with |y| < IN_PATH; v_tgt is the
%           time-aligned absolute speed of the track (ego speed at the scan time + Doppler,
%           Stage 11b fix: no lag during hard braking). On target
%           loss valid = 0 and d, v_tgt, y keep their last values (no step for ACC-S-004).
%   alt     [d v_tgt y valid] closest other confirmed track (diagnostics; "swapped
%           target" fault injection)
%   fresh   1 while the last scan is younger than ALIVE_T (CAN alive supervision)
%   st      [d v y age] held values and time since the last scan
%#codegen
R = radar_params();
best = 0;  other = 0;  dbest = inf;  doth = inf;  n_conf = 0;
for j = 1:size(trk, 1)
  if trk(j, 1) > 0.5 && trk(j, 3) > 0.5
    n_conf = n_conf + 1;
    if abs(trk(j, 6)) < R.IN_PATH && trk(j, 4) < dbest
      if best > 0 && dbest < doth
        other = best;  doth = dbest;
      end
      best = j;  dbest = trk(j, 4);
    elseif trk(j, 4) < doth
      other = j;  doth = trk(j, 4);
    end
  end
end
if best > 0
  st(1:3) = [trk(best, 4); trk(best, 9); trk(best, 6)];
  sel = [st(1:3); 1; trk(best, 2)];
else
  sel = [st(1:3); 0; 0];
end
if other > 0
  alt = [trk(other, 4); trk(other, 9); trk(other, 6); 1];
else
  alt = zeros(4, 1);
end
if new_scan > 0.5
  st(4) = 0;
else
  st(4) = st(4) + R.DT;
end
fresh = double(st(4) <= R.ALIVE_T + 1e-9);
end
