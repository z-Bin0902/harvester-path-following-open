function [lam,shift,record,velocity,dbg]=update(ctrl,best)
% Predict coupled track states and their control derivatives in one recurrence.
tag=ctrl.variant9;
N=5;
if any(tag==["deep","lateral","deepTwice","fixed10","flat10","stop10"]),N=10;end
if tag=="eight",N=8;end
if tag=="wide",N=16;end
if tag=="shorter",N=3;end
runN=max(5,N);
J=ctrl.judge;rl=ctrl.rl;n=J.n;
last=ctrl.previous;plan=best(:,2);mid=ctrl.mid;I=ctrl.integral;
[prior,~,~]=speed_v6.support("bothFree",plan,last,rl,ctrl.memory);
T=J.data(1:n,:);
% Prior over causal decays is fixed. Their readout is identified from
% measured belt increments, with the instantaneous response factored out.
rho=[.25;.25;.5;.5;.75;.75];ng=6;mem=ctrl.mem10(1:n+1,:);
Y=T(:,15:19);F=[T(:,1:14),mem(1:n,:)];
if any(tag==["simple","fixed10"])
    W=eye(6);W=W(:,3:4);
elseif tag=="bank"
    W=eye(6);
elseif any(tag==["blank","flat10"])
    W=zeros(6,0);
else
    reg=.002*eye(20);reg(6,6)=.01;
    G0=F'*F+reg;
    P=G0\(F'*[Y(:,5)-Y(:,3),Y(:,5)+Y(:,3)]);
    W=zeros(6,2);
    for b=1:2
        coeff=max(0,P(14+b:2:20,b));
        W(b:2:6,b)=(coeff+.002)/(sum(coeff)+.006);
    end
end
X=[T(:,1:14),mem(1:n,:)*W];
reg=.002*eye(size(X,2));reg(6,6)=.01;
B0=(X'*X+reg)\(X'*Y);
wt=exp(-.5*((T(:,20)-J.signal)/.03).^2);
WX=X'.*wt';G=WX*X+reg;B=G\(WX*Y+reg*B0);
% Project the fitted coefficients back onto the filter bank for propagation.
Eproj=blkdiag(eye(14),W);B=Eproj*B;Vinv=Eproj*(G\Eproj');
A=rl.bank;C=rl.C(7:12,:);R=rl.offset;
z=J.prev;prev=last;h=mem(end,:)';
l=z(1:3);r=l;angle=zeros(1,3);dist=angle;
lev=zeros(1,runN);ctx=lev;M=lev;S=lev;V=lev;
shift=struct('map',zeros(3,17,runN));
E=eye(runN);D=zeros(5,runN);Du=zeros(1,runN);Dg=zeros(ng,runN);
dbg=zeros(1,35);
for k=1:runN
    u=plan(k);s=z(5)-z(4);cc=tanh(s/.25);ctx(k)=cc;S(k)=s;V(k)=z(4);
    err=ctrl.speedTarget-z(4)-ctrl.resources(6)*max(0,s);
    I=min(.55,max(-.24,I+.045*err));
    cmd=ctrl.speedTarget+.48*err+I;
    M(k)=max(1.3,min(2.7,mid+max(-.09,min(.09,cmd-mid))));
    q=[slip71.features(z,u,prev,M(k),mid);h];
    lev(k)=q'*Vinv*q;nxt=z+B'*q;
    % Keep the common command preview fixed in this steering QP.
    dx=[D(1:3,:);E(k,:);Du];ds=D(5,:)-D(4,:);
    dq=[dx;zeros(1,runN);ds;-D(4,:);-D(4,:);s*dx+q(1:5)*ds;Dg];
    DN=D+B'*dq;
    if ~any(tag==["coupled","coupledTwice"]), DN(4:5,:)=0;end
    shift.map(:,1:runN+1,k)=[nxt(1:3)-DN(1:3,:)*plan(1:runN),DN(1:3,:)];
    L=A+(cc-rl.context)*C;
    nl=l+L'*[l;u;prev;1];nr=r+(L+R)'*[r;u;prev;1];
    b=[l,r,z(1:3)];e=[nl,nr,nxt(1:3)];
    angle1=angle+.1*(b(1,:)+e(1,:));
    dist=dist+.1*(z(4)*sin(angle)+b(2,:).*cos(angle)+nxt(4)*sin(angle1)+e(2,:).*cos(angle1));
    if k==5,dist5=dist;end
    effect=B(15:end,:)'*h;
    dbg((k-1)*7+(1:7))=[effect(1),effect(4),nxt'];
    if ~any(tag==["static","stop10"])
        meanerr=M(k)-.5*(z(5)+nxt(5));turnerr=u-.5*(z(3)+nxt(3));
        dm=-.5*(D(5,:)+DN(5,:));dt=E(k,:)-.5*(D(3,:)+DN(3,:));
        h=rho.*h+(1-rho).*repmat([meanerr-turnerr;meanerr+turnerr],ng/2,1);
        Dg=rho.*Dg+(1-rho).*repmat([dm-dt;dm+dt],ng/2,1);
    end
    D=DN;Du=E(k,:);prev=u;mid=M(k);l=nl;r=nr;z=nxt;angle=angle1;
end
shift.map=shift.map(:,:,1:N);shift.lev=lev;shift.dyn=dbg;
dbg=dbg(1:35);dist=dist5;ctx=ctx(1:5);M=M(1:5);S=S(1:5);lev=lev(1:5);
d=dist(2)-dist(1);g=max(0,min(1,d*(dist(3)-dist(1))/(d^2+eps)));
a=d^2/(d^2+.01^2*(1+mean(lev)));
lam=prior(:);lam(1:5)=lam(1:5)+a*(g-lam(1:5));
velocity=.5*(V+[V(2:end),z(4)]);
record=[ctx,M,V(1:5),S,lev,dist,g,a,mean(abs(best(:,2)-reshape(rl.nextPlan(1:16),16,1))),mean(abs(best(:,1)-best(:,2)))];
assert(all(isfinite([record,dbg])) && numel(record)==32);
end
