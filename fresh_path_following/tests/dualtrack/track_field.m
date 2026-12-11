function f=track_field(t,xy,scenario,road)
% Spatial soil patches are fixed in world coordinates. The policy cannot read them.
soil=ismember(string(scenario),["adverse","soil_only"]);
if ~soil
    f=[.73;.73;.45;.032;0;0;0;0];return
end
phase=mod(road.seed,17)/3;
dist=(road.terrainCenters-xy(:)')./[8.5 5.8];
mud=max(exp(-.5*sum(dist.^2,2)));
split=sin(.105*xy(1)+.087*xy(2)+phase);
muL=.62-mud*(.36+.10*split);muR=.65-mud*(.37-.12*split);
rr=.04+.075*mud;
gx=.023*sin(.033*xy(1)+phase)+.012*sin(.18*t);
gy=.037*cos(.041*xy(2)+phase)+.055*mud*sin(.042*xy(1)+phase);
payload=1900*(.5-.5*cos(2*pi*t/145));
f=[muL;muR;.42-.21*mud;rr;gx;gy;payload;.025+.11*mud*split];
end
