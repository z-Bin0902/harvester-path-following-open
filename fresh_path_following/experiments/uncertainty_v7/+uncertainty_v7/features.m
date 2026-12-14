function x=features(z,u,old,mid,previousMid)
d=z(3);slip=z(5)-z(4);b=[z(1:3);u;old];
x=[b;1;slip;mid-z(4);previousMid-z(4);abs(d)*b;slip*b];
end
