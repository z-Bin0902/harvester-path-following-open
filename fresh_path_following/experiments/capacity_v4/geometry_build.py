"""Keep the QP parameterization and limits identical to V3. Change only the projection."""
from branch_build import V,one,write
text=(V/'+feedback_v3/solve.m').read_text()
text=one(text,'=solve(x,fit,k,v,w,ub,ur,old,mode)','=geometry(x,fit,a,v,w,ub,ur,old,mode)')
text=one(text,'persistent D I opts','''% Relinearize the header's Frenet projection at the measured state every tick.
% Project body longitudinal and header lateral velocity onto the tangent.
h0=x(2);ell=x(4);L=cos(h0);B=sin(h0);
station=max(.2,(v*L-ell*B)/max(.25,1-a.k(1)*x(1)));
idx=min(numel(a.k)-1,[0;cumsum(station)]/max(.2,a.v));
ii=min(numel(a.k)-1,1+floor(idx));c=a.k(ii)+(idx-ii+1).*(a.k(ii+1)-a.k(ii));
k=[c(1:end-1),c(2:end)]';
persistent D I opts''')
text=one(text,"for t=1:n","""L=cos(x(2));sn=sin(x(2));ell=x(4);
for t=1:n""")
text=one(text,"""    dh=.2*(.5*(Z(1,:)+next(1,:))-c(t)*v(t)*one);
    de=v(t)*(h+.5*dh)+.5*(Z(2,:)+next(2,:));""","""    % de/dt = v*sin(h)+lat*cos(h), dh/dt = yaw - curvature * ds/dt.
    % ds/dt = (v*cos(h)-lat*sin(h))/(1-curvature*e). First-order
    % sensitivity in e, h and lat keeps the constrained problem quadratic.
    lat=.5*(Z(2,:)+next(2,:));
    forward=v(t)*L-ell*sn;side=v(t)*sn+ell*L;den=max(.25,1-c(t)*x(1));
    ds=(forward*one-sn*(lat-ell*one)-side*(h-x(2)*one))/den ...
        +(forward*c(t)/den^2)*(e-x(1)*one);
    dh=.2*(.5*(Z(1,:)+next(1,:))-c(t)*ds);
    de=v(t)*sn*one+L*lat+forward*(h+.5*dh-x(2)*one);""")
write('+capacity_v4/geometry.m',text)
