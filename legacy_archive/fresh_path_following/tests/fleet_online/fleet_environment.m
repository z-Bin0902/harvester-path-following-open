function e=fleet_environment(road)
rs=RandStream('mt19937ar','Seed',road.seed+74821);u=@()rand(rs);
z=2*u()-1;e.tracked=dualtrack.vehicle("shifted",z);e.par=dualtrack.vector(e.tracked);
e.wheel=[6900+1850*u();(18500+8900*u());.64+.57*u();1.97+1.21*u();.40+.26*u();.051+.045*u()];
e.phase=8*u();e.grade=.6+.65*u();e.mud=.65+.33*u();e.amp=.7+.6*u();
e.navPhase=33*u();e.noise=.65+.7*u();e.offset=(2*u()-1)*.23;e.heading=(2*u()-1)*.04;
% Design half of the jumps near bends and half inside crop rows on the nominal 2 m/s clock.
m=road.maneuvers;n=min(12,2*floor(size(m,1)/4));ix=round(linspace(2,size(m,1)-1,n));
site=zeros(n,1);
for j=1:n
    i=ix(j);
    if mod(j,2),site(j)=m(i,1)+(.20+.54*u())*(m(i,2)-m(i,1));
    else,site(j)=m(i,2)+(.2+.52*u())*(m(i+1,1)-m(i,2));end
end
e.events=round(site/2/.2);e.levels=zeros(n+1,1);
for j=1:n+1
    if mod(j,2),e.levels(j)=round(40+310*u());else,e.levels(j)=round(1500+750*u());end
end
assert(all(diff(e.events)>60));e.noiseSeed=road.seed+649111;
end
