function [G, v_set] = drv_to_vset(G, v_set, target, t0)
% DRV_TO_VSET  Add speed +/- presses (every 0.2 s from t0) until the ACC v2 set
% speed reaches target (m/s), using the same rule as the controller (acc2_vset_step).
k = 0;
while abs(v_set - target) > 1e-6 && k < 40
  dirn = sign(target - v_set);
  G = drv_inputs('press', G, 5 + (dirn < 0), t0 + 0.2 * k);
  v_set = acc2_vset_step(v_set, dirn);
  k = k + 1;
end
end
