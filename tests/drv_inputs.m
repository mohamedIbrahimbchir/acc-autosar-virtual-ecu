function G = drv_inputs(op, varargin)
% DRV_INPUTS  Build driver-input matrices for the MIL harnesses.
%   Columns: t, 1 main, 2 set, 3 resume, 4 cancel, 5 speed up, 6 speed down, 7 gap,
%   8 brake, 9 accel, 10 fault_mode (ACC inputs, Stage 9) and, for acc_aeb_harness,
%   11 accel_pos (kick-down), 12 indicator, 13 aeb_off button, 14 aeb_sensor_fault,
%   15 acc_force (ACC output forced to -9 m/s^2, ACC-V-004 test).
%
%   G = drv_inputs('grid', T)                     zero matrix, 0.02 s grid, 10 columns
%   G = drv_inputs('grid', T, ncol)               same with ncol input columns
%   G = drv_inputs('level', G, col, t1, t2, val)  set column col to val on [t1, t2)
%   G = drv_inputs('press', G, col, t)            0.1 s button press at t
%   G = drv_inputs('press_n', G, col, t0, n)      n presses every 0.2 s from t0
%   G = drv_inputs('pad', G, ncol)                add zero columns up to ncol inputs
%   (set-speed presses: see drv_to_vset)

switch op
  case 'grid'
    T = varargin{1};
    ncol = 10;
    if numel(varargin) > 1, ncol = varargin{2}; end
    t = (0:0.02:T)';
    G = [t, zeros(numel(t), ncol)];
  case 'level'
    [G, col, t1, t2, val] = varargin{:};
    k = G(:, 1) >= t1 - 1e-9 & G(:, 1) < t2 - 1e-9;
    G(k, col + 1) = val;
  case 'press'
    [G, col, t] = varargin{:};
    G = drv_inputs('level', G, col, t, t + 0.1, 1);
  case 'press_n'
    [G, col, t0, n] = varargin{:};
    for k = 1:n
      G = drv_inputs('press', G, col, t0 + 0.2 * (k - 1));
    end
  case 'pad'
    [G, ncol] = varargin{:};
    G = [G, zeros(size(G, 1), ncol + 1 - size(G, 2))];
  otherwise
    error('drv_inputs: unknown operation %s', op);
end
end
