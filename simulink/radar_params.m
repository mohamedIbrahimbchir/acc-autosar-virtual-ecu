function R = radar_params()
% RADAR_PARAMS  Parameters of the radar model (radar_model.slx, Stage 11b).
% Source "DS": Continental ARS 408-21 data sheet, Print ID 091018_FS_ARS_408_21_EN_HS
% (local copy docs/standards/Continental_ARS408-21_datasheet.pdf, see its README).
% Datasheet accuracies ("+/-", point targets, no tracking) are used as 1 sigma
% (conservative assumption: the data sheet does not state the confidence level).
% Everything not in the data sheet is marked ASSUMPTION (docs/radar_model.md).
%#codegen

R.DT          = 0.02;              % s, model step = controller period
% --- Timing ---------------------------------------------------------------------
R.CYCLE       = 0.072;             % s, DS "Cycle time app. 72 ms near and far measurement"
R.LATENCY     = 0.072;             % s, ASSUMPTION: one cycle (processing) from scan to CAN output
% --- Coverage (DS "Distance range", "Azimuth angle augmentation (FoV)") ---------------
R.R_MIN       = 0.20;              % m, DS: near zone below 0.20 m (no detection)
R.R_MAX_FAR   = 250;               % m, DS far range 0.20...250 m
R.AZ_FAR      = 9.0;               % deg, DS far range -9...+9 deg
R.R_MAX_NEAR  = 70;                % m, DS near range 0.20...70 m (100 m quoted too: 70 m used, conservative)
R.AZ_NEAR     = 45.0;              % deg, DS near range up to 70 m within 0...+/-45 deg
R.R_MAX_WIDE  = 20;                % m, DS near range 0.20...20 m at +/-60 deg
R.AZ_WIDE     = 60.0;              % deg, DS near range -60...+60 deg
% --- Accuracy (1 sigma, see above) -----------------------------------------------------
R.SIG_R_FAR   = 0.40;              % m, DS distance accuracy far range
R.SIG_R_NEAR  = 0.10;              % m, DS distance accuracy near range
R.SIG_AZ_FAR  = 0.1;               % deg, DS azimuth accuracy far range
R.SIG_AZ_NEAR = [0 0.3; 45 1.0; 60 5.0];   % [deg az, deg sigma], DS near range (linear in between)
R.SIG_V       = 0.1 / 3.6;         % m/s, DS velocity accuracy +/-0.1 km/h
% --- Resolution (two targets merge if not separated in range, azimuth AND velocity) ---
R.RES_R_FAR   = 1.79;              % m, DS distance resolution far range
R.RES_R_NEAR  = 0.39;              % m, DS near range
R.RES_AZ_FAR  = 1.6;               % deg, DS azimuth resolution far range
R.RES_AZ_NEAR = 3.2;               % deg, DS near range at 0 deg (used for the whole near range)
R.RES_V_FAR   = 0.37 / 3.6;        % m/s, DS velocity resolution far field
R.RES_V_NEAR  = 0.43 / 3.6;        % m/s, DS near range
% --- Detection --------------------------------------------------------------------------
R.PD          = 0.95;              % ASSUMPTION: detection probability per scan (vehicle target)
% --- Tracker (radar ECU object list) ------------------------------------------------------
R.N_TRK       = 4;                 % track slots
R.CONF_M      = 3;                 % ASSUMPTION: confirmed after 3 hits ...
R.CONF_N      = 5;                 %             ... in the last 5 scans
R.DEL_CONF    = 5;                 % ASSUMPTION: confirmed track deleted after 5 consecutive misses
R.DEL_TENT    = 2;                 % ASSUMPTION: tentative track deleted after 2 consecutive misses
R.GATE_R      = 3.0;               % m, association gate (longitudinal)
R.GATE_Y      = 1.5;               % m, association gate (lateral)
R.A_R         = 0.5;               % filter gain, distance (alpha)
R.A_V         = 1.0;               % relative speed: measured Doppler used directly (no filter lag, Stage 11b fix)
R.A_Y         = 0.3;               % filter gain, lateral position
% --- Target selection (ACC-F-004) ------------------------------------------------------------
R.IN_PATH     = 1.5;               % m, in-path if |lateral offset| < 1.5 m (straight road, 3.5 m lane)
R.ALIVE_T     = 2 * 0.072 + 0.02;  % s, output "fresh" while the last scan is younger than this
% --- Ego speed (wheel speeds via ESC, not a radar value) -----------------------------------
R.SIG_V_EGO   = 0.05;              % m/s, ASSUMPTION: ego-speed noise (1 sigma), per 20 ms sample
end
