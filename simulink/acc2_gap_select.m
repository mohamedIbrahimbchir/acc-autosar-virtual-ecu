function [t_gap, st] = acc2_gap_select(gap_ev, st)
% ACC2_GAP_SELECT  Time-gap selector (ACC-F-011, -012, -032).
%   One button cycles 1.0 -> 1.5 -> 1.8 -> 2.2 -> 1.0 s; default 1.8 s.
%   st = selected index (0 at start = default)
%#codegen
P = acc2_params();
if st < 1
  st = P.GAP_DEFAULT;
end
if gap_ev
  st = mod(st, numel(P.GAPS)) + 1;
end
t_gap = P.GAPS(st);
end
