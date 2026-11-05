function S = stage9_scenarios(P)
% STAGE9_SCENARIOS  Stage 9 MIL scenarios (shared by stage9_run and stage10_run).
%   Regression S1-S7 (v1 scenarios of tests/stage6_scenarios.m, driver passive) and
%   override / transition / fault tests T1-T7.
%   Fields: id, desc, T, v_ego0, d0, lead_profile, drv (driver-input matrix, see
%   drv_inputs), drv_react, brake_decel, accel_drv, expect_collision.
if nargin < 1
  P = acc2_params();
end
S = [regression_scenarios(P), override_tests()];
end

% =========================================================================
function S = regression_scenarios(P)
% v_set rounded to the 5 km/h grid of the v2 HMI; t_gap mapped to the nearest
% selectable value.
S6 = stage6_scenarios();
S = empty_scenarios();
for i = 1:numel(S6)
  s6 = S6(i);
  T = s6.duration;
  G = drv_inputs('grid', T);
  G = drv_inputs('level', G, 1, 0, T, 1);           % main switch on
  G = drv_inputs('press', G, 2, 0.1);               % SET
  v_set = acc2_vset_from_speed(s6.v_ego0);
  for k = 1:size(s6.v_set_profile, 1)
    if k > 1 && s6.v_set_profile(k, 2) == s6.v_set_profile(k - 1, 2)
      continue;
    end
    target = 5 * round(s6.v_set_profile(k, 2) * 3.6 / 5) / 3.6;
    t0 = max(1.0, s6.v_set_profile(k, 1));
    [G, v_set] = drv_to_vset(G, v_set, target, t0);
  end
  tg_req = s6.t_gap_profile(1, 2);
  [~, idx] = min(abs(P.GAPS - tg_req));
  G = drv_inputs('press_n', G, 7, 0.2, mod(idx - P.GAP_DEFAULT, numel(P.GAPS)));
  desc = s6.name;
  if abs(P.GAPS(idx) - tg_req) > 1e-9
    desc = sprintf('%s (t_gap %.1f s -> %.1f s, v2 set)', s6.name, tg_req, P.GAPS(idx));
  end
  S(end+1) = scenario(s6.id, desc, T, s6.v_ego0, s6.gap0, s6.lead_profile, G, 0, -3, 1.5, false); %#ok<AGROW>
end
end

function S = override_tests()
S = empty_scenarios();
far = [0 30; 1 30];
L = @(G, c, a, b, v) drv_inputs('level', G, c, a, b, v);
B = @(G, c, t) drv_inputs('press', G, c, t);

% T1: OFF -> STANDBY -> ACTIVE (SET), speed +/-, CANCEL, RESUME, gap, main off, OFF<->STANDBY
G = drv_inputs('grid', 22);
G = L(G, 1, 0.5, 16, 1);  G = L(G, 1, 18, 19, 1);
G = B(G, 2, 1.0);
G = B(G, 5, 3.0);  G = B(G, 5, 3.4);  G = B(G, 6, 5.0);
G = B(G, 4, 8.0);  G = B(G, 3, 11.0);
G = B(G, 7, 13.0); G = B(G, 7, 13.4);
S(end+1) = scenario('T1', 'Activation, SET/+/-/CANCEL/RESUME, gap, main switch', 22, 25, 1000, far, G, 0, -3, 1.5, false);

% T2: SET inhibited below v_low, driver accelerates, SET accepted above v_low
G = drv_inputs('grid', 22);
G = L(G, 1, 0.2, 22, 1);
G = B(G, 2, 1.0);
G = L(G, 9, 2, 12, 1);
G = B(G, 2, 13.0);
S(end+1) = scenario('T2', 'LSRA: SET below v_low inhibited, accepted above', 22, 6, 1000, far, G, 0, -3, 1.5, false);

% T3: brake override while ACC brakes (ramp-out) and while ACC accelerates (immediate removal)
G = drv_inputs('grid', 25);
G = L(G, 1, 0, 25, 1);
G = B(G, 2, 0.1);
G = L(G, 8, 3.0, 3.5, 1);   G = B(G, 3, 6.0);
G = L(G, 8, 13.0, 13.5, 1); G = B(G, 3, 17.0);
S(end+1) = scenario('T3', 'Brake override (braking and accelerating ACC), RESUME', 25, 25, 60, ...
                    [0 20; 10 20; 13 26; 25 26], G, 0, -3, 1.5, false);

% T4: accelerator override while following a decelerating lead
G = drv_inputs('grid', 30);
G = L(G, 1, 0, 30, 1);
G = B(G, 2, 0.1);
G = drv_to_vset(G, acc2_vset_from_speed(20), 90 / 3.6, 1.0);
G = L(G, 9, 4, 8, 1);
S(end+1) = scenario('T4', 'Accelerator override: no ACC braking while pressed', 30, 20, 41, ...
                    [0 20; 5 20; 10 15; 30 15], G, 0, -3, 1.0, false);

% T5: SM-01 faults (out-of-range ego speed, stale data) while ACTIVE -> OFF, TOR, ramp
G = drv_inputs('grid', 26);
G = L(G, 1, 0, 26, 1);
G = B(G, 2, 0.1);
G = L(G, 10, 10, 11, 1);
G = B(G, 2, 15.0);
G = L(G, 10, 20, 21, 2);
S(end+1) = scenario('T5', 'SM-01 faults while ACTIVE (range, freshness)', 26, 25, 60, [0 20; 1 20], G, 0, -3, 1.5, false);

% T6 / T7: lead emergency braking -8 m/s^2 to standstill, beyond ACC authority
G = drv_inputs('grid', 25);
G = L(G, 1, 0, 25, 1);
G = B(G, 2, 0.1);
lead = [0 25; 5 25; 5 + 25 / 8, 0; 25 0];
S(end+1) = scenario('T6', 'Lead brakes -8 m/s^2 to stop, driver reacts to TOR after 1.0 s', 25, 25, 50, lead, G, 1, -3, 1.5, false);
S(end+1) = scenario('T7', 'Lead brakes -8 m/s^2 to stop, driver passive (no AEB yet)', 25, 25, 50, lead, G, 0, -3, 1.5, true);
end

function s = scenario(id, desc, T, v_ego0, d0, lead, drv, react, brake_decel, accel_drv, expect_collision)
s = struct('id', id, 'desc', desc, 'T', T, 'v_ego0', v_ego0, 'd0', d0, 'lead_profile', lead, ...
           'drv', drv, 'drv_react', react, 'brake_decel', brake_decel, 'accel_drv', accel_drv, ...
           'expect_collision', expect_collision);
end

function S = empty_scenarios()
S = struct('id', {}, 'desc', {}, 'T', {}, 'v_ego0', {}, 'd0', {}, 'lead_profile', {}, ...
           'drv', {}, 'drv_react', {}, 'brake_decel', {}, 'accel_drv', {}, 'expect_collision', {});
end
