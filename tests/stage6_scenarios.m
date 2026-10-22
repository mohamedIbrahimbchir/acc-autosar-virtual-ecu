function S = stage6_scenarios()
% STAGE6_SCENARIOS  Definition of the Stage 6 test scenarios (shared by
% stage6_run_all and stage6_report).
%   id, name, log_name, group, duration (s), gap0 (m, bumper to bumper),
%   v_ego0 (m/s),
%   lead_profile  [t v] lead speed, linear interpolation, last value held
%   v_set_profile [t v] piecewise constant (value held from each breakpoint)
%   t_gap_profile [t v] piecewise constant
% Profiles need at least 2 rows with strictly increasing t.

const = @(v) [0 v; 1 v];

S = scn('S1', 'Constant lead 20 m/s, v_set 25', 'stage6_S1', 'S1', 60, ...
        60, 25, const(20), const(25), const(1.8));

S(end+1) = scn('S2', 'Lead brakes 25 -> 5 m/s at -5 m/s^2', 'stage6_S2', 'S2', 50, ...
        50, 25, [0 25; 20 25; 24 5; 50 5], const(25), const(1.8));

S(end+1) = scn('S3', 'Lead accelerates 20 -> 30 m/s, v_set 25', 'stage6_S3', 'S3', 70, ...
        41, 20, [0 20; 20 20; 30 30; 70 30], const(25), const(1.8));

S(end+1) = scn('S4', 'Approaching slower car: lead 15 m/s, 200 m ahead, ego 25', 'stage6_S4', 'S4', 60, ...
        200, 25, const(15), const(25), const(1.8));

S(end+1) = scn('S5', 'Set-speed change 25 -> 18 -> 28, no lead in range', 'stage6_S5', 'S5', 60, ...
        1000, 25, const(30), [0 25; 20 18; 40 28], const(1.8));

tg = [1.0 1.8 2.5];
for i = 1:numel(tg)
  S(end+1) = scn(sprintf('S6_%02d', round(10*tg(i))), ...
                 sprintf('S1 with t_gap = %.1f s', tg(i)), ...
                 sprintf('stage6_S6_tgap%02d', round(10*tg(i))), 'S6', 60, ...
                 60, 25, const(20), const(25), const(tg(i))); %#ok<AGROW>
end

% Cut-in: d0 = 15 m < 0.5*d_des(25 m/s) = 25 m, so CRITICAL at t = 0
S(end+1) = scn('S7', 'Cut-in: lead 20 m/s appears 15 m ahead of ego at 25 m/s', 'stage6_S7', 'S7', 40, ...
        15, 25, const(20), const(25), const(1.8));

for i = 1:numel(S)
  check_profile(S(i).id, 'lead_profile',  S(i).lead_profile);
  check_profile(S(i).id, 'v_set_profile', S(i).v_set_profile);
  check_profile(S(i).id, 't_gap_profile', S(i).t_gap_profile);
end
end

function s = scn(id, name, log_name, group, duration, gap0, v_ego0, lead, v_set, t_gap)
s = struct('id', id, 'name', name, 'log_name', log_name, 'group', group, ...
           'duration', duration, 'gap0', gap0, 'v_ego0', v_ego0, ...
           'lead_profile', lead, 'v_set_profile', v_set, 't_gap_profile', t_gap);
end

function check_profile(id, field, P)
if size(P, 1) < 2 || size(P, 2) ~= 2 || any(diff(P(:, 1)) <= 0)
  error('stage6_scenarios: %s.%s must be N x 2 (N >= 2) with strictly increasing t', id, field);
end
end
