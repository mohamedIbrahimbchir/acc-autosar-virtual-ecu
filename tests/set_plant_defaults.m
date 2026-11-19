function set_plant_defaults()
% SET_PLANT_DEFAULTS  Base-workspace defaults for the harness plant (Stage 11a):
%   PLANT_MODEL   1 KINEMATIC (v1 lag plant), 2 DYNAMIC (vehicle_model.slx); default 2
%   slope_profile [t rad] road slope, default flat
%   veh_est_aero, veh_est_roll  ESC road-load estimate factors, default 1 (exact)
%   SENSOR_MODEL  1 IDEAL (ground truth), 2 RADAR (radar_model.slx, Stage 11b); default 1
%   radar_seed, radar_az_scale, radar_blank_profile  radar noise seed / azimuth-noise
%                 scale / test blanking [t 0/1]; obj2_*  second object (absent by default)
% Values already set by the caller are kept.
defaults = {'PLANT_MODEL', 2; 'slope_profile', [0 0; 1 0]; 'veh_est_aero', 1; 'veh_est_roll', 1; ...
            'SENSOR_MODEL', 1; 'radar_seed', 1; 'radar_az_scale', 1; 'radar_blank_profile', [0 0; 1 0]; ...
            'obj2_profile', [0 0; 1 0]; 'obj2_lat', [0 3.5; 1 3.5]; 'obj2_d0', 1000; 'obj2_on', 0; ...
            'hf_profile', [0 0 0 0 0 0; 1 0 0 0 0 0]};
for i = 1:size(defaults, 1)
  if ~evalin('base', sprintf('exist(''%s'', ''var'')', defaults{i, 1}))
    assignin('base', defaults{i, 1}, defaults{i, 2});
  end
end
end
