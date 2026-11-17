function V = vehicle_params()
% VEHICLE_PARAMS  Parameters of the longitudinal vehicle model (vehicle_model.slx).
% Every value has a source or is marked as an assumption (ACC-V-003); the same table is
% in docs/vehicle_model.md.
%#codegen

V.DT        = 0.02;        % s, model step (same as the controllers)

% --- Vehicle -------------------------------------------------------------------
V.M         = 1650;        % kg      assumption: mid-size passenger car + driver
V.CDA       = 0.64;        % m^2     assumption: Cd 0.29 x frontal area 2.2 m^2 (typical sedan)
V.RHO       = 1.225;       % kg/m^3  ISO 2533 standard atmosphere, sea level, 15 degC
V.CRR       = 0.010;       % -       assumption: passenger-car tyres on dry asphalt (typ. 0.008-0.012)
V.G         = 9.80665;     % m/s^2   standard gravity (CGPM 1901)

% --- Powertrain ------------------------------------------------------------------
V.P_MAX     = 110e3;       % W       assumption: 110 kW engine / motor power at the wheels
V.F_MAX     = 5000;        % N       assumption: traction force limit (about 3 m/s^2)
V.V_PWR_MIN = 1.0;         % m/s     power limit P_MAX / max(v, V_PWR_MIN) (avoids division by 0)
V.TAU_PT    = 0.30;        % s       assumption: powertrain torque response (first-order lag)

% --- Brake system ----------------------------------------------------------------
V.T_DEAD_BR = 0.10;        % s       assumption: hydraulic dead time (5 samples)
V.TAU_BR    = 0.15;        % s       assumption: brake pressure build-up (first-order lag)
V.A_BR_MAX  = 9.0;         % m/s^2   assumption: max deceleration, dry road, ABS (mu ~ 0.95)

% --- ESC road-load estimate (feed-forward in the force request) -----------------
% The ESC adds the estimated road load to m*a_request so that the achieved deceleration
% follows the request. Estimate factors = 1 -> exact estimate (nominal); stage11a_run
% also runs a degraded estimate to show the tolerance of the C-01 criterion (ACC-V-004).
V.EST_AERO  = 1.0;         % -       factor on the estimated aerodynamic drag
V.EST_ROLL  = 1.0;         % -       factor on the estimated rolling resistance
end
