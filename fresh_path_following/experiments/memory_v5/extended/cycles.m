function road=cycles(seed,count)
road=track_route(seed,2);
a=road.samples(1:end-1,:);dx=a(end,2:3)-a(1,2:3);L=a(end,1);
assert(abs(a(end,4))<1e-8 && a(end,5)==0)
road.samples=a;b=road.gates;
for k=1:count-1
    road.samples=[road.samples;a(2:end,:)+k*[L dx 0 0]];
    road.gates=[road.gates;b+k*[L L L L 0 0]];
end
road.length=count*L;
end
