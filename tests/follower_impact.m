function F = follower_impact(t, v_ego, a_esc, t_f, gap_s, t_react, a_fol)
% FOLLOWER_IMPACT  Rear-end check for SG-02 (H-02): a following vehicle behind the ego,
% computed from the logged ego speed (post-processing, no Simulink model).
%   Follower (FTTI assumptions, docs/safety_concept.md §3.2, project-owner decision 11c):
%   - at the fault time t_f it drives at the ego speed, gap_s seconds behind (bumper to
%     bumper);
%   - it keeps its speed until t_bl + t_react, where t_bl is the first sample at or after
%     t_f with an ESC brake command a_esc <= -0.5 m/s^2 (ego brake lights on);
%   - then it brakes at a_fol (negative, m/s^2, no build-up time) to a standstill.
%   Impact = first sample where the follower front reaches the ego rear.
% Inputs: column vectors t, v_ego (m/s), a_esc (ESC command, m/s^2) on the same grid;
%   t_f, gap_s, t_react in s; a_fol < 0.
% Output F: t_bl, t_impact (NaN if none), dv_kmh (relative impact speed, 0 if none),
%   min_gap_m, ego_stopped (ego at rest at the end of the log).
k0 = find(t >= t_f - 1e-9, 1);
tt = t(k0:end);  ve = v_ego(k0:end);
xe = [0; cumsum(0.5 * (ve(1:end-1) + ve(2:end)) .* diff(tt))];
kb = find(a_esc(k0:end) <= -0.5, 1);
if isempty(kb)
  F = struct('t_bl', NaN, 't_impact', NaN, 'dv_kmh', 0, 'min_gap_m', gap_s * ve(1), 'ego_stopped', ve(end) < 0.1);
  return;
end
t_bl = tt(kb);
v0 = ve(1);
t_brk = t_bl + t_react;
% follower speed and position on the same grid
vf = v0 + a_fol * max(tt - t_brk, 0);
vf = max(vf, 0);
xf = [0; cumsum(0.5 * (vf(1:end-1) + vf(2:end)) .* diff(tt))] - gap_s * v0;
gap = xe - xf;
ki = find(gap <= 0, 1);
F.t_bl = t_bl;
F.ego_stopped = ve(end) < 0.1;
if isempty(ki) && vf(end) > 0 && ve(end) < 0.1
  % log ends with the ego at rest and the follower still moving: finish analytically
  t_go = max(t_brk - tt(end), 0);                  % follower not yet braking
  s_stop = vf(end) * t_go + vf(end)^2 / (2 * abs(a_fol));
  if s_stop >= gap(end)
    s1 = vf(end) * t_go;                           % gap closed before / while braking
    if s1 >= gap(end)
      F.t_impact = tt(end) + gap(end) / vf(end);  v_hit = vf(end);
    else
      v_hit = sqrt(max(vf(end)^2 - 2 * abs(a_fol) * (gap(end) - s1), 0));
      F.t_impact = tt(end) + t_go + (vf(end) - v_hit) / abs(a_fol);
    end
    F.dv_kmh = 3.6 * v_hit;  F.min_gap_m = 0;
    return;
  end
  F.t_impact = NaN;  F.dv_kmh = 0;  F.min_gap_m = gap(end) - s_stop;
elseif isempty(ki)
  F.t_impact = NaN;  F.dv_kmh = 0;  F.min_gap_m = min(gap);
else
  F.t_impact = tt(ki);  F.dv_kmh = 3.6 * (vf(ki) - ve(ki));  F.min_gap_m = 0;
end
end
