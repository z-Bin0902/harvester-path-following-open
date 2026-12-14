function [lam,shift,record,velocity]=update(ctrl,best)
% Roll a feasible plan forward using measured history as initial conditions.
mode=ctrl.variant9;J=ctrl.judge;rl=ctrl.rl;
last=ctrl.previous;plan=best(:,2);mid=ctrl.mid;I=ctrl.integral;
[prior,~,~]=speed_v6.support("bothFree",plan,last,rl,ctrl.memory);
[B,G,lag]=history9.conditional(J,mode);
z=J.prev;prev=last;A=rl.bank;C=rl.C(7:12,:);R=rl.offset;
X=repmat(z,1,3);angle=zeros(1,3);Y=zeros(1,3);
h=zeros(1,5);ctx=h;M=h;S=h;V=h;W=B(:,1:3);
shift=zeros(8,3,16);local=zeros(8,3,5);
for k=1:5
    u=plan(k);s=z(5)-z(4);cc=tanh(s/.25);ctx(k)=cc;S(k)=s;V(k)=z(4);
    err=ctrl.speedTarget-z(4)-ctrl.resources(6)*max(0,s);
    I=min(.55,max(-.24,I+.045*err));
    cmd=ctrl.speedTarget+.48*err+I;
    M(k)=max(1.3,min(2.7,mid+max(-.09,min(.09,cmd-mid))));
    q=slip71.features(z,u,prev,M(k),mid);
    local(1:6,:,k)=[W(1:5,:)+s*W(10:14,:);W(6,:)+q(7:9)'*W(7:9,:)];
    if size(B,1)==18
        q=[q;lag];
        % The QP can revise yaw and steering. Their differences are affine
        % decision variables from step two. The longitudinal preview stays fixed.
        if k==1
            local(6,:,k)=local(6,:,k)+lag'*W(15:18,:);
        else
            local(6,:,k)=local(6,:,k)+lag([2 4])'*W([16 18],:);
            local(7:8,:,k)=W([15 17],:);
        end
    end
    h(k)=q'*(G\q);
    shift(1:6,:,k)=(cc-rl.context)*C;
    L=A+shift(1:6,:,k);r=X(1:3,1);f=X(1:3,2);
    nxt=z+B'*q;
    Y1=[r+L'*[r;u;prev;1],f+(L+R)'*[f;u;prev;1],nxt(1:3)];
    angle1=angle+.1*(X(1,:)+Y1(1,:));
    Y=Y+.1*(z(4)*sin(angle)+X(2,:).*cos(angle)+nxt(4)*sin(angle1)+Y1(2,:).*cos(angle1));
    lag=[nxt(1)-z(1);nxt(4)-z(4);u-prev;M(k)-mid];
    if mode=="body",lag(3:4)=0;end
    X(1:3,:)=Y1;angle=angle1;mid=M(k);prev=u;z=nxt;
end
d=Y(2)-Y(1);g=max(0,min(1,d*(Y(3)-Y(1))/(d^2+eps)));
a=d^2/(d^2+.01^2*(1+mean(h)));
lam=prior(:);lam(1:5)=lam(1:5)+a*(g-lam(1:5));
for k=1:5
    gain=1/(1+h(k));if mode=="direct" || mode=="pure",gain=1;end
    shift(:,:,k)=shift(:,:,k)+gain*(local(:,:,k)-[A+lam(k)*R;zeros(2,3)]-shift(:,:,k));
end
velocity=.5*(V+[V(2:end),z(4)]);
record=[ctx,M,V,S,h,Y,g,a,mean(abs(best(:,2)-reshape(ctrl.rl.nextPlan(1:16),16,1))),mean(abs(best(:,1)-best(:,2)))];
assert(all(isfinite(record)) && numel(record)==32);
end
