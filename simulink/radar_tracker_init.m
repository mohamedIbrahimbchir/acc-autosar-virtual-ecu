function st = radar_tracker_init()
% RADAR_TRACKER_INIT  Initial state of radar_tracker.m (no tracks, warm start pending).
%#codegen
R = radar_params();
st.T = zeros(R.N_TRK, 9);
st.next_id = 1;
st.first = 1;
end
