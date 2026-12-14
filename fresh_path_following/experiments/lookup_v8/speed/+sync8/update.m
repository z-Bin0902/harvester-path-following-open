function [lam,shift,record,velocity]=update(ctrl,proposal,original,best)
% Re-evaluate the selected speed and a feasible future command sequence.
% No field, gate, simulator parameter or future recorded control enters here.
velocity=[];mode=ctrl.variant8;B=ctrl.judge;rl=ctrl.rl;v=B.prev(4);
last=ctrl.previous;plan=best(:,2);mid=ctrl.mid;I=ctrl.integral;
lam=original(:);shift=zeros(6,3,16);record=nan(1,32);
if any(mode==["joint","rate","rateSlip"]),return;end
if mode=="query",plan=proposal(:);end
[prior,~,~]=speed_v6.support("bothFree",plan,last,rl,ctrl.memory);
% Use the same speed servo and limits as at execution. Its future bias
% is estimated using the last available reserve and the predicted slip.
z=B.prev;prev=last;A=rl.bank;C=rl.C(7:12,:);G=B.local;
R=rl.offset;X=repmat(z,1,3);angle=zeros(1,3);Y=zeros(1,3);
h=zeros(1,5);ctx=h;M=h;S=h;V=h;local=zeros(6,3,5);
if mode=="center"
    P=(rl.Gf+diag([.1,.1,.1,.1,.1,5]))\rl.Gf;
end
for k=1:5
    u=plan(k);s=z(5)-z(4);cc=tanh(s/.25);ctx(k)=cc;S(k)=s;V(k)=z(4);
    bias=ctrl.resources(6)*max(0,s);
    err=ctrl.speedTarget-z(4)-bias;I=min(.55,max(-.24,I+.045*err));
    cmd=ctrl.speedTarget+.48*err+I;
    M(k)=max(1.3,min(2.7,mid+max(-.09,min(.09,cmd-mid))));
    q=slip71.features(z,u,prev,M(k),mid);h(k)=q'*(G\q);
    W=B.coef(:,1:3);
    local(:,:,k)=[W(1:5,:)+s*W(10:14,:);W(6,:)+q(7:9)'*W(7:9,:)];
    if mode~="refine",shift(:,:,k)=(cc-rl.context)*C;end
    L=A+shift(:,:,k);D=R;
    if mode=="center",D=R-P*shift(:,:,k);end
    r=X(1:3,1);f=X(1:3,2);
    nxt=z+B.coef'*q;
    % For both endpoints use the same conditional longitudinal speed.
    Y1=[r+L'*[r;u;prev;1],f+(L+D)'*[f;u;prev;1],nxt(1:3)];
    angle1=angle+.1*(X(1,:)+Y1(1,:));
    Y=Y+.1*(z(4)*sin(angle)+X(2,:).*cos(angle)+nxt(4)*sin(angle1)+Y1(2,:).*cos(angle1));
    X(1:3,:)=Y1;angle=angle1;mid=M(k);prev=u;z=nxt;
end
d=Y(2)-Y(1);g=max(0,min(1,d*(Y(3)-Y(1))/(d^2+eps)));
a=d^2/(d^2+.01^2*(1+mean(h)));
if mode~="query"
    lam=prior(:);lam(1:5)=lam(1:5)+a*(g-lam(1:5));
end
for k=1:5
    if mode=="center",shift(:,:,k)=shift(:,:,k)-lam(k)*P*shift(:,:,k);end
    if mode=="local" || mode=="sync" || mode=="partial"
        gain=1/(1+h(k));
        if mode=="partial",gain=gain*lam(k);end
        shift(:,:,k)=shift(:,:,k)+gain*(local(:,:,k)-A-shift(:,:,k)-lam(k)*R);
    end
end
velocity=.5*(V+[V(2:end),z(4)]);
record=[ctx,M,V,S,h,Y,g,a,mean(abs(best(:,2)-proposal(:))),mean(abs(best(:,1)-best(:,2)))];
assert(all(isfinite(record)))
end
