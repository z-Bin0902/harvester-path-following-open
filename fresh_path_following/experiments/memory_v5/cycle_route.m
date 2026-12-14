function road=cycle_route(seed)
% Three exact repeats of a left/right turn pair. Translation in world
% coordinates is the only difference, with no discontinuity in heading.
road=track_route(seed,2);
a=road.samples(1:end-1,:);dx=a(end,2:3)-a(1,2:3);L=a(end,1);
assert(abs(a(end,4))<1e-8 && a(end,5)==0);
shift=[L dx 0 0];road.samples=[a;a(2:end,:)+shift;a(2:end,:)+2*shift];
road.length=3*L;b=road.gates;shift=[L L L L 0 0];
road.gates=[b;b+shift;b+2*shift];
end
