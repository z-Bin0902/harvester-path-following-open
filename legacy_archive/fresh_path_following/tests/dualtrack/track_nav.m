function [est,fix]=track_nav(raw,w,t,bad,phase,prev)
% raw: true sensor channels only at the sensor boundary. Missing fix uses gyro
% and last measured header velocity. The policy sees est, never raw.
if bad
    noise=[.028;.028;.007;.037;.037;.009;.018;.018];
    clock=mod(t+phase,37);fix=~(t>9 && (clock<1.8 || (clock>=20 && clock<20.8)));
else
    noise=[.004;.004;.0014;.008;.008;.002;.004;.004];fix=true;
end
est=raw+noise.*w;
if bad
    est(1:2)=est(1:2)+.024*[sin(.11*t+phase);cos(.073*t+phase)];
    est(3)=est(3)+.004*sin(.047*t+phase);
    est(6)=est(6)+.0025;
end
if ~fix && ~isempty(prev)
    est(3)=prev(3)+.2*est(6);
    ang=.5*(prev(3)+est(3));est(4:5)=prev(4:5);
    est(1:2)=prev(1:2)+.2*[cos(ang),-sin(ang);sin(ang),cos(ang)]*est(4:5);
end
end
