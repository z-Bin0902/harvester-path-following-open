function P=cost(x,a,v,model,offset,lambda,S,warm,learned,mode)
% Cost in [1; steering(16); commanded mean drive deviation(10)].
n=16;k=10;l=n+k+1;E=eye(l);one=E(1,:);U=E(2:17,:);
z=x(3:5)*one;e=x(1)*one;h=x(2)*one;old=x(6)*one;
F=eye(3)+model(1:3,:)';G=model(4:6,:)';
L=cos(x(2));sn=sin(x(2));ell=x(4);R=zeros(n,l);H=R;T=R;
nom=[1;warm(:);zeros(k,1)];
station=max(.2,(v*L-ell*sn)/max(.25,1-a.k(1)*x(1)));
idx=min(numel(a.k)-1,[0;cumsum(station)]/max(.2,a.v));
ii=min(numel(a.k)-1,1+floor(idx));grad=(a.k(ii+1)-a.k(ii))/(.2*max(.2,a.v));
cur=a.k(ii)+(idx-ii+1).*(a.k(ii+1)-a.k(ii));curve=.5*(cur(1:n)+cur(2:n+1));
dpos=zeros(1,l);dv=zeros(1,l);
for i=1:n
    next=F*z+G*[U(i,:);old;one]+lambda(i)*offset'*[z;U(i,:);old;one];
    if i<=k
        % Baseline model and learned model both see the change in reference
        % progress. Only the learned branch predicts the extra yaw response.
        jac=S.Jv(i,:);jac(1:n)=0;
        if learned && mode~="kinematic"
            jac(1:n)=S.Jv(i,1:n);
        end
        dv=S.support(i)*[0,jac];
        dv=dv-(dv*nom)*one;
        if learned
            Y=S.J(1:3,:,i);
            if mode=="kinematic",Y(:,17:end)=0;end
            Y(:,17:end)=S.support(i)*Y(:,17:end);
            line=[S.z(1:3,i)-Y(:,1:n)*warm,Y];
            if i<=5
                next=line;anchor=next;
            else
                anchor=F*anchor+G*[U(i,:);old;one]+lambda(i)*offset'*[anchor;U(i,:);old;one];
                next=anchor+S.support(i)*(line-anchor);
            end
        end
    else
        dv=.55*dv;
    end
    old=U(i,:);c=curve(i);
    % Linearize reference curvature with progress; do not freeze distance
    % when the vehicle changes speed. Only offset relative to warm plan.
    dp=dpos+.2*L*dv/max(.25,1-x(1)*c);
    dc=.5*(grad(i)*dpos+grad(i+1)*dp);dpos=dp;
    lat=.5*(z(2,:)+next(2,:));forward=v(i)*L-ell*sn;
    side=v(i)*sn+ell*L;den=max(.25,1-c*x(1));
    ds=(forward*one+L*dv-sn*(lat-ell*one)-side*(h-x(2)*one))/den ...
        +(forward/den^2)*(c*(e-x(1)*one)+x(1)*dc);
    dh=.2*(.5*(z(1,:)+next(1,:))-c*ds-(forward/den)*dc);
    de=sn*(v(i)*one+dv)+L*lat+forward*(h+.5*dh-x(2)*one);
    e=e+.2*de;h=h+dh;z=next;R(i,:)=e;H(i,:)=h;T(i,:)=de;
end
A=[R;H;T;diff([x(6)*one;U])];
g=.985.^(0:n-1)';
weight=[25*(1+2*min(1,curve.^2/.0324)).*g;.18*g;2*g;10*(.5585053606/1.05)^2*g];
P=A'*(weight.*A);
end
