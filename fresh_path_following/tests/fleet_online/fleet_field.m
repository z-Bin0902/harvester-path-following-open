function [f,u]=fleet_field(e,t,x,payload)
% A fixed spatial soil pattern and a temporal disturbance; identical functions in paired arms.
ph=e.phase;X=x(1);Y=x(2);psi=x(3);
mud=e.mud*(.5+.5*sin(.051*X+.038*Y+ph))^3*(.65+.35*cos(.025*Y-ph)^2);
split=sin(.112*X+.095*Y+ph);ml=.65-mud*(.38+.10*split);mr=.67-mud*(.39-.10*split);
roll=.04+.072*mud;gx=e.grade*(.020*sin(.036*X+ph)+.010*sin(.18*t));gy=e.grade*(.037*cos(.043*Y+ph)+.038*mud*split);
f=[ml;mr;.43-.21*mud;roll;gx;gy;payload;.03+.105*mud*split];
if nargout>1
    mass=e.wheel(1)+payload;h=(e.wheel(1)*1.70+payload*2.10)/mass;
    Fx=mass*9.80665*(cos(psi)*gx+sin(psi)*gy)+730*e.amp*sin(.27*t+ph);
    Fy=mass*9.80665*(-sin(psi)*gx+cos(psi)*gy)+1050*e.amp*sin(.32*t+.4*ph);
    u=[0;2;Fx;Fy;230*e.amp*sin(.14*t+ph);h;h;mean([ml,mr]);f(3)];
end
end
