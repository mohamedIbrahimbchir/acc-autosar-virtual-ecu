function slb_link(sys, src, dst)
% SLB_LINK  Connect src port to dst port (e.g. 'Gain/1' -> 'Out/1'), smart autorouting.
add_line(sys, src, dst, 'autorouting', 'smart');
end
