function P = acc2_params()
% ACC2_PARAMS  Parameters of the ACC v2 controller (single source of truth).
% Used by the MATLAB Function blocks of acc_controller_v2.slx, by
% build_acc_controller_v2.m (block parameters) and by tests/stage9_run.m.
%#codegen

P.DT          = 0.02;          % s, controller period (SW-002)

% --- States and driver interface (ACC-F-001, -005, -032) -------------------
P.V_LOW       = 30 / 3.6;      % m/s, LSRA minimum operating speed (design choice, ACC-F-005)
P.V_SET_MIN   = 30 / 3.6;      % m/s
P.V_SET_MAX   = 150 / 3.6;     % m/s
P.V_SET_STEP  = 5;             % km/h, +/- jumps to the next multiple of this step
P.GAPS        = [1.0 1.5 1.8 2.2];   % s, selectable time gaps (ACC-F-011, -012)
P.GAP_DEFAULT = 3;             % index of 1.8 s

% --- Control law core, unchanged from v1 ----------------------------------
P.D_MIN       = 5;             % m, c_min (ACC-F-013)
P.KV          = 0.4;
P.KD          = 0.2;
P.KR          = 0.6;

% --- Mode hysteresis (ACC-F-003) -------------------------------------------
P.HYST        = 0.2;           % m/s^2, FOLLOWING if a_v - a_d > +HYST, SPEED if < -HYST
P.D_RANGE_ON  = 150;           % m, target taken into account below this distance
P.D_RANGE_OFF = 160;           % m, released above this distance

% --- ISO 15622 operational limits (ACC-F-020, -021, -022) -----------------
P.V_LIM_LO    = 5;             % m/s, below: low-speed limits
P.V_LIM_HI    = 20;            % m/s, above: high-speed limits (linear in between)
P.DEC_LO      = 5.0;           % m/s^2, max deceleration below V_LIM_LO
P.DEC_HI      = 3.5;           % m/s^2, max deceleration above V_LIM_HI
P.ACC_MAX     = 2.0;           % m/s^2, max acceleration
P.JERK_LO     = 5.0;           % m/s^3, max jerk below V_LIM_LO
P.JERK_HI     = 2.5;           % m/s^3, max jerk above V_LIM_HI

% --- Takeover request (ACC-F-023) ------------------------------------------
P.TOR_FACTOR  = 0.9;           % TOR when needed decel > TOR_FACTOR * authority
P.TOR_HOLD    = 1.0;           % s, TOR held after the cause disappears

% --- Safety mechanisms ------------------------------------------------------
P.SM01_DEBOUNCE   = 3;         % invalid steps (ego / freshness) or invalid NEW radar scans (target) before a fault
P.SM01_V_MAX      = 70;        % m/s, plausible speed range [0, V_MAX]
P.SM01_D_MAX      = 300;       % m, plausible distance range when a target is valid
P.SM01_DV_MAX     = 15;        % m/s^2, max plausible change of the ego speed
P.SM01_DD_MAX     = 80;        % m/s, max plausible change of the distance (over the time between scans)
P.SM01_VT_MIN     = -0.5;      % m/s, min plausible target speed: tolerance for a stationary target
                               %   (~8 sigma: ego 0.05 + relative 0.03 m/s, Stage 11b)
P.SM03_TOR_TIME   = 2.0;       % s, takeover request shown after a fault
end
