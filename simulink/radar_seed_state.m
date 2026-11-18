function s = radar_seed_state(seed, stream)
% RADAR_SEED_STATE  uint32 xorshift state for one noise stream (never 0).
%   seed   : scenario seed (1, 2, ...)
%   stream : 1 ego speed, 2 radar measurement noise, 3 detection (dropouts)
%#codegen
v = mod(seed * 2654435761 + stream * 40503 + 12345, 4294967291);
s = uint32(max(v, 1));
for k = 1:8                      % discard the first values (weak seeds)
  [~, s] = radar_rng(s, 'u');
end
end
