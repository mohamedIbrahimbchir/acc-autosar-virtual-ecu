function st = radar_sensor_init(seed)
% RADAR_SENSOR_INIT  Initial state of radar_sensor.m for a given seed.
%#codegen
st.k = 0;                        % step counter
st.t_next = 0;                   % s, next scan time
st.Q = zeros(3, 10);             % release queue [t_release, det(1x8), v_ego at scan time]
st.nq = 0;
st.s_noise = radar_seed_state(seed, 2);
st.s_det = radar_seed_state(seed, 3);
end
