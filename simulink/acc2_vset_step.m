function v_set = acc2_vset_step(v_set, direction)
% ACC2_VSET_STEP  Set-speed +/- (ACC-F-032): jump to the next multiple of
% V_SET_STEP km/h up (direction > 0) or down (direction < 0), within
% [V_SET_MIN, V_SET_MAX].
%#codegen
P = acc2_params();
kmh = v_set * 3.6;
if direction > 0
  kmh = P.V_SET_STEP * floor(kmh / P.V_SET_STEP + 1e-6) + P.V_SET_STEP;
else
  kmh = P.V_SET_STEP * ceil(kmh / P.V_SET_STEP - 1e-6) - P.V_SET_STEP;
end
v_set = min(max(kmh / 3.6, P.V_SET_MIN), P.V_SET_MAX);
end
