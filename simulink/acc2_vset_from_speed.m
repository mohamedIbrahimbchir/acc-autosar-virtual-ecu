function v_set = acc2_vset_from_speed(v_ego)
% ACC2_VSET_FROM_SPEED  SET button (ACC-F-032): set speed = current speed,
% rounded to 1 km/h, within [V_SET_MIN, V_SET_MAX].
%#codegen
P = acc2_params();
v_set = min(max(round(v_ego * 3.6) / 3.6, P.V_SET_MIN), P.V_SET_MAX);
end
