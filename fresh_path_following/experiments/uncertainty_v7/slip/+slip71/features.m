function x=features(z,u,old,mid,previousMid)
slip=z(5)-z(4);b=[z(1:3);u;old];
x=[b;1;slip;mid-z(4);previousMid-z(4);slip*b];
end
