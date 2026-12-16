function S=linearize(c,model,prec,steer,servo)
% Nominal closed-loop PI commands, then the open-loop Jacobian with both
% actuator channels free. Variable order = steering sequence, mean deviations.
N=16;K=10;L=N+K;
z=c.judge.prev;last=c.previous;m=c.mid;integ=c.integral;
h=c.hNow';rho=[.25;.25;.50;.50;.75;.75];
basis=eye(L);dz=zeros(5,L);dh=zeros(6,L);dm=zeros(1,L);du=dm;
S.z=zeros(5,K);S.mem=zeros(6,K);S.M=zeros(K,1);S.leverage=zeros(K,1);
S.J=zeros(5,L,K);S.v=zeros(K,1);S.Jv=zeros(K,L);
for k=1:K
    u=steer(k);s=z(5)-z(4);b=[z(1:3);u;last];
    e=c.speedTarget-z(4)-c.resources(6)*max(0,s);
    integ=min(.55,max(-.24,integ+.045*e));
    mid=max(1.3,min(2.7,m+min(.09,max(-.09,c.speedTarget+.48*e+integ-m))));
    if ~isempty(servo),mid=servo(k);end
    q=[b;1;s;mid-z(4);m-z(4);s*b;h];
    un=basis(k,:);mn=basis(N+k,:);db=[dz(1:3,:);un;du];ds=dz(5,:)-dz(4,:);
    dq=[db;zeros(1,L);ds;mn-dz(4,:);dm-dz(4,:);s*db+b*ds;dh];
    zn=z+model'*q;dn=dz+model'*dq;
    S.M(k)=mid;S.leverage(k)=max(0,q'*prec*q);S.z(:,k)=zn;S.J(:,:,k)=dn;
    S.v(k)=.5*(z(4)+zn(4));S.Jv(k,:)=.5*(dz(4,:)+dn(4,:));
    % Update both drive histories, including the derivative of measured
    % track speed. The nominal command itself is a decision variable.
    r=mid-.5*(z(5)+zn(5));t=u-.5*(z(3)+zn(3));
    dr=mn-.5*(dz(5,:)+dn(5,:));dt=un-.5*(dz(3,:)+dn(3,:));
    h=rho.*h+(1-rho).*repmat([r-t;r+t],3,1);
    dh=rho.*dh+(1-rho).*repmat([dr-dt;dr+dt],3,1);
    S.mem(:,k)=h;
    z=zn;dz=dn;m=mid;dm=mn;last=u;du=un;
end
S.support=cumprod(1./(1+S.leverage));
end
