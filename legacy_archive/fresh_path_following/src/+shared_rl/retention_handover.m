function [active,done]=retention_handover(tick,window,done,ey,epsi,threshold)
assert(isequal(size(window),[1,2]) && window(2)-window(1)+1==threshold.max_ticks);
within=tick>=window(1) && tick<=window(2);
if tick>window(2) || (within && (abs(ey)>=threshold.ey || abs(epsi)>=threshold.epsi)),done=true;end
active=within && ~done;
end
