function [det, new_scan, st] = radar_sensor(tgt, blank, az_scale, v_ego_m, st)
% RADAR_SENSOR  Radar measurement model (Stage 11b, ACC-S-001 / ACC-S-002 / ACC-S-003).
%   tgt      2x4 ground truth per object [x (longitudinal gap, m), y (lateral offset, m),
%            v_rel (m/s, positive = moving away), present (0/1)]
%   blank    1 = no detections (test input: burst dropout / sensor blindness)
%   az_scale azimuth-noise scale (1 = data sheet; 3 = stress case 0.3 deg far range)
%   v_ego_m  measured ego speed (wheel speeds, CAN) at this step; stored with the scan as
%            its timestamped ego speed (time alignment of the target speed, Stage 11b fix)
%   det      9x1 detections of the scan released this step [x1 y1 rr1 ok1 x2 y2 rr2 ok2
%            v_ego_scan] (rr = Doppler relative speed at the scan time)
%   new_scan 1 when a new scan is released (cycle CYCLE, after LATENCY)
%   st       state, see radar_sensor_init
% Model: scan every CYCLE (on the 20 ms grid, first step at or after the nominal scan
% time); coverage far / near / wide; Gaussian noise on range, azimuth and range rate
% (near-scan accuracy inside the near coverage, far-scan accuracy beyond); detection
% probability PD; two objects that are not separated in range, azimuth AND velocity are
% merged into one detection (resolution); output delayed by LATENCY.
%#codegen
R = radar_params();
t = st.k * R.DT;
det = zeros(9, 1);
new_scan = 0;

if t >= st.t_next - 1e-9
  D = zeros(2, 4);
  rho = zeros(2, 1);  az = zeros(2, 1);  cov = false(2, 1);  far = false(2, 1);
  for i = 1:2
    [n1, st.s_noise] = radar_rng(st.s_noise, 'n');      % always drawn: streams stay aligned
    [n2, st.s_noise] = radar_rng(st.s_noise, 'n');
    [n3, st.s_noise] = radar_rng(st.s_noise, 'n');
    [u, st.s_det] = radar_rng(st.s_det, 'u');
    if tgt(i, 4) > 0.5
      rho(i) = sqrt(tgt(i, 1)^2 + tgt(i, 2)^2);
      az(i) = atan2(tgt(i, 2), tgt(i, 1)) * 180 / pi;
      [cov(i), far(i)] = coverage(rho(i), az(i), R);
    end
    if cov(i) && blank < 0.5 && u <= R.PD
      if far(i)
        sr = R.SIG_R_FAR;  sa = R.SIG_AZ_FAR;
      else
        sr = R.SIG_R_NEAR;
        sa = interp1(R.SIG_AZ_NEAR(:, 1), R.SIG_AZ_NEAR(:, 2), min(abs(az(i)), 60));
      end
      rho_m = rho(i) + sr * n1;
      az_m = (az(i) + az_scale * sa * n2) * pi / 180;
      D(i, :) = [rho_m * cos(az_m), rho_m * sin(az_m), tgt(i, 3) + R.SIG_V * n3, 1];
    end
  end
  % Resolution: both objects seen by the sensor but not separable -> one merged detection
  if cov(1) && cov(2)
    if far(1) && far(2)
      res = [R.RES_R_FAR, R.RES_AZ_FAR, R.RES_V_FAR];
    else
      res = [R.RES_R_NEAR, R.RES_AZ_NEAR, R.RES_V_NEAR];
    end
    if abs(rho(1) - rho(2)) < res(1) && abs(az(1) - az(2)) < res(2) && ...
       abs(tgt(1, 3) - tgt(2, 3)) < res(3)
      n_ok = D(1, 4) + D(2, 4);
      if n_ok > 0
        D(1, :) = [(D(1, 1:3) * D(1, 4) + D(2, 1:3) * D(2, 4)) / n_ok, 1];
      end
      D(2, :) = zeros(1, 4);
    end
  end
  % Queue the scan for release after the latency
  if st.nq < 3
    st.nq = st.nq + 1;
  else
    st.Q(1:2, :) = st.Q(2:3, :);               % should not happen (LATENCY < 2 cycles)
  end
  st.Q(st.nq, :) = [t + R.LATENCY, reshape(D', 1, 8), v_ego_m];
  st.t_next = st.t_next + R.CYCLE;
end

if st.nq > 0 && st.Q(1, 1) <= t + 1e-9
  det = st.Q(1, 2:10)';
  new_scan = 1;
  st.Q(1:2, :) = st.Q(2:3, :);
  st.Q(3, :) = zeros(1, 10);
  st.nq = st.nq - 1;
end
st.k = st.k + 1;
end

function [c, far] = coverage(rho, az, R)
a = abs(az);
far = rho >= R.R_MIN && rho <= R.R_MAX_FAR && a <= R.AZ_FAR;
near = rho >= R.R_MIN && ((a <= R.AZ_NEAR && rho <= R.R_MAX_NEAR) || (a <= R.AZ_WIDE && rho <= R.R_MAX_WIDE));
c = far || near;
far = far && ~near;              % near-scan accuracy wherever the near scan covers
end
