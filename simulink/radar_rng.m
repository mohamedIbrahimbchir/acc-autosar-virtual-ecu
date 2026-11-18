function [g, s] = radar_rng(s, kind)
% RADAR_RNG  Deterministic random numbers for the radar model (codegen-friendly).
%   [u, s] = radar_rng(s, 'u')   uniform in (0, 1]
%   [g, s] = radar_rng(s, 'n')   standard normal (Box-Muller)
%   s: uint32 state (xorshift32), never 0. Same seed -> same sequence on every platform
%   (no dependence on the MATLAB rng, so MIL and a later SIL run can be compared).
%#codegen
if kind == 'u'
  [g, s] = next_u(s);
else
  [u1, s] = next_u(s);
  [u2, s] = next_u(s);
  g = sqrt(-2 * log(u1)) * cos(2 * pi * u2);
end
end

function [u, s] = next_u(s)
s = bitxor(s, bitshift(s, 13));
s = bitxor(s, bitshift(s, -17));
s = bitxor(s, bitshift(s, 5));
u = (double(s) + 1) / 4294967297;
end
