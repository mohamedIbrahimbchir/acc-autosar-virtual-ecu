function [trk, st] = radar_tracker(det, new_scan, st)
% RADAR_TRACKER  Object tracking of the radar ECU (Stage 11b, ACC-S-003, ACC-F-004).
%   det      9x1 detections [x1 y1 rr1 ok1 x2 y2 rr2 ok2 v_ego_scan] (radar_sensor.m)
%   new_scan 1 when det holds a new scan
%   trk      N_TRK x 9 tracks [active id confirmed x rr y hist miss v_abs] (x, y in m,
%            rr in m/s; v_abs = ego speed at the scan time + Doppler rr of the last
%            associated detection: time-aligned absolute target speed, no filter lag)
%   st.T     same matrix, st.next_id
% Per scan: predict x with rr over one CYCLE; associate each detection with the nearest
% free track inside the gate (GATE_R, GATE_Y); alpha filters on x, rr, y; hit history
% over the last CONF_N scans (rr: measured Doppler used directly, no filter, Stage 11b fix); confirmed after CONF_M hits in CONF_N; deleted after
% DEL_CONF (confirmed) or DEL_TENT (tentative) consecutive misses; unassigned
% detections open new tentative tracks.
% Warm start (st.first = 1): detections of the first scan open confirmed tracks, i.e. the
% radar has been tracking before t = 0 (no artificial 0.3 s confirmation at scenario start).
%#codegen
R = radar_params();
T = st.T;
if new_scan > 0.5
  N = R.N_TRK;
  for j = 1:N
    if T(j, 1) > 0.5
      T(j, 4) = T(j, 4) + T(j, 5) * R.CYCLE;
    end
  end
  used = false(N, 1);
  for i = 1:2
    m = det(4 * (i - 1) + (1:4));
    if m(4) > 0.5
      best = 0;  cbest = inf;
      for j = 1:N
        if T(j, 1) > 0.5 && ~used(j)
          dx = abs(m(1) - T(j, 4));  dy = abs(m(2) - T(j, 6));
          if dx < R.GATE_R && dy < R.GATE_Y
            c = (dx / R.GATE_R)^2 + (dy / R.GATE_Y)^2;
            if c < cbest
              cbest = c;  best = j;
            end
          end
        end
      end
      if best > 0
        j = best;
        T(j, 4) = T(j, 4) + R.A_R * (m(1) - T(j, 4));
        T(j, 5) = m(3);                              % Doppler, measured directly
        T(j, 9) = det(9) + m(3);                     % ego speed at the scan time + Doppler
        T(j, 6) = T(j, 6) + R.A_Y * (m(2) - T(j, 6));
        T(j, 7) = mod(2 * T(j, 7), 2^R.CONF_N) + 1;
        T(j, 8) = 0;
        used(j) = true;
      else
        jf = find(T(:, 1) < 0.5, 1);
        if ~isempty(jf)
          if st.first > 0.5
            T(jf(1), :) = [1, st.next_id, 1, m(1), m(3), m(2), 2^R.CONF_N - 1, 0, det(9) + m(3)];
          else
            T(jf(1), :) = [1, st.next_id, 0, m(1), m(3), m(2), 1, 0, det(9) + m(3)];
          end
          st.next_id = st.next_id + 1;
          used(jf(1)) = true;
        end
      end
    end
  end
  for j = 1:N
    if T(j, 1) > 0.5
      if ~used(j)
        T(j, 7) = mod(2 * T(j, 7), 2^R.CONF_N);
        T(j, 8) = T(j, 8) + 1;
      end
      hits = sum(bitget(uint32(T(j, 7)), 1:R.CONF_N));
      if hits >= R.CONF_M
        T(j, 3) = 1;
      end
      if (T(j, 3) > 0.5 && T(j, 8) >= R.DEL_CONF) || (T(j, 3) < 0.5 && T(j, 8) >= R.DEL_TENT)
        T(j, :) = zeros(1, 9);
      end
    end
  end
  st.first = 0;
end
st.T = T;
trk = T;
end
