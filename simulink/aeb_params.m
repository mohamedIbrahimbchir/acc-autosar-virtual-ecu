function P = aeb_params()
% AEB_PARAMS  Parameters of the AEB / FCW function (aeb_controller.slx).
% Clause numbers: UN R152 (02 series, OJ L 2024/2497), see docs/requirements_v2.md §6.
%#codegen

P.DT            = 0.02;          % s, controller period

% --- Operation (AEB-001, AEB-004) -------------------------------------------
P.V_ON          = 8 / 3.6;       % m/s, AEB activates at >= 8 km/h (rising)   } design choice AEB-004:
P.V_OFF         = 6 / 3.6;       % m/s, AEB deactivates at <= 6 km/h (falling) } R152 §5.2.1.3 requires
                                 %    operation from 10 km/h; 2 km/h margin against speed noise +
                                 %    2 km/h hysteresis (no flicker around the threshold)

% --- Threat assessment (AEB-002, AEB-003, AEB-005) --------------------------
P.TAU_BRAKE     = 0.5;           % s, brake build-up lag used in the prediction (plant lag),
                                 %    scaled down when the ego already decelerates (see aeb_threat)
P.EGO_FILT_T    = 0.2;           % s, filter time constant of the ego deceleration estimate
P.D_MARGIN      = 1.5;           % m, distance kept to the target after braking
P.A_PB          = 4.0;           % m/s^2, required decel. that triggers partial braking
P.A_FB          = 5.0;           % m/s^2, required decel. that triggers full braking (partial no longer enough)
P.T_FCW_LEAD    = 1.0;           % s, FCW predicts the partial-braking trigger this far ahead (>= 0.8 s + margin)
P.T_FCW_MIN     = 0.8;           % s, minimum FCW time before emergency braking (R152 §5.2.1.1)
P.A_FCW_OFF     = 0.7;           % FCW released below A_FCW_OFF * A_PB (hysteresis)
P.A_RELEASE     = 0.5;           % m/s^2, braking released when the required decel. drops below this
P.V_REL_RELEASE = 0.2;           % m/s, braking released when no longer closing in
P.LEAD_DEC_MIN  = 0.5;           % m/s^2, target treated as braking above this deceleration
P.LEAD_FILT_T   = 0.2;           % s, filter time constant of the target deceleration estimate

% --- Close-following FCW (AEB-011) -------------------------------------------
P.THW_FCW       = 0.6;           % s, FCW when the time gap drops below this while closing in
P.V_REL_FCW     = 0.5;           % m/s, minimum closing speed for the time-gap criterion

% --- Brake demand (AEB-003): two stages --------------------------------------
P.DEMAND_PB     = -5.0;          % m/s^2, partial braking (R152 §5.2.1.2 minimum)
P.DEMAND_FB     = -9.0;          % m/s^2, full braking (brake capability)

% --- Driver interruption (AEB-006, R152 §5.3.2) -----------------------------
P.KICKDOWN      = 0.9;           % accelerator pedal position for kick-down

% --- Failure warning (AEB-009) -------------------------------------------------
P.CHECK_DEBOUNCE = 3;            % invalid steps (ego / sensor) or invalid NEW radar scans (target) before a failure
P.V_MAX_PLAUS   = 70;            % m/s
P.D_MAX_PLAUS   = 300;           % m
P.V_TGT_MIN     = -0.5;          % m/s, min plausible target speed (stationary target + noise, ~8 sigma)
P.DV_MAX_PLAUS  = 15;            % m/s^2, max plausible change of the ego speed

% --- Deactivation (AEB-001, R152 §5.4.1.2, §5.4.1.4) --------------------------
P.DEACT_V_MAX   = 10 / 3.6;      % m/s, no manual deactivation above 10 km/h
P.DEACT_WINDOW  = 3.0;           % s, two presses of the off button within this time
end
