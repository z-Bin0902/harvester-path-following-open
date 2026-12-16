function [u,meanCommand,plans,record,stats]=plan(c,x,a,slow,offset,lambda,w,vs,warm,S,ub)
% Receding horizon: one physically shared mean drive, two recourse
% steering trajectories. Both branches must use the identical first move.
N=16;K=10;D=eye(N)-diag(ones(N-1,1),-1);Dm=D(1:K,1:K);
b=[c.previous;zeros(N-1,1)];bm=[c.mid;zeros(K-1,1)]-Dm*S.M;
mix=S.support;mix(1:5)=1./(1+S.leverage(1:5));
v=vs;v(1:K)=max(.3,min(3.4,vs(1:K)+mix.*(S.v-vs(1:K))));
L=2*N-1+K;im=2*N-1+(1:K);ir=[1,N+(1:N-1)];
last=c.previous;
M=zeros(L+1);weights=[w,1-w];ranges=[1:N;ir];
for j=1:2
    ix=[1,ranges(j,:)+1,im+1];
    P=drive12.cost(x,a,v,slow(:,:,j),offset(:,:,j),lambda,S,warm(:,2),j==2,c.mode);
    M(ix,ix)=M(ix,ix)+weights(j)*P;
end
% The drive regularizer is relative to the existing causal speed servo.
% Changes are in m/s, not throttle fractions. Penalize both displacement
% and slew relative to the nominal command sequence.
q=25*(.05/.2)^2;
if c.mode=="agile",q=q/4;elseif ~any(c.mode==["integrated","separate","loose"]),q=q*4;end
M(im+1,im+1)=M(im+1,im+1)+q*(diag(.985.^(0:K-1))+Dm'*Dm);
H=M(2:end,2:end);f=M(2:end,1);
G=zeros(L);G(1:N,1:N)=D;G(N+1:2*N-1,ir)=D(2:end,:);G(im,im)=Dm;
b0=[b;b(2:end);bm];rate=[.105*ones(2*N-1,1);.09*ones(K,1)];
lo=[-1.05*ones(2*N-1,1);1.3-S.M];hi=[1.05*ones(2*N-1,1);2.7-S.M];
start=[warm(:,1);warm(2:end,2);zeros(K,1)];
if any(c.mode==["separate","split"])
    % Matched control: same objective and dynamics, common drive fixed by PI.
    ii=1:2*N-1;
else
    ii=1:L;
end
persistent opts
if isempty(opts),opts=optimoptions('quadprog','Algorithm','active-set','Display','off');end
A=G(ii,ii);r=rate(ii);p=b0(ii);
[sol,~,status,info]=quadprog((H(ii,ii)+H(ii,ii)')/2,f(ii),[A;-A],[r+p;r-p],[],[],lo(ii),hi(ii),start(ii),opts);
y=zeros(L,1);
if status==1
    y(ii)=sol;
else
    y(1:2*N-1)=ub;
end
plans=[y(1:N),y(ir)];m=S.M+y(im);
u=counterfactual_v2.Controller.limit(y(1),last);
meanCommand=max(1.3,min(2.7,c.mid+max(-.09,min(.09,m(1)-c.mid))));
assert(max(abs(diff([c.mid;m])))<=.090002 && min(m)>=1.299998 && max(m)<=2.700002)
assert(max(abs(diff([last,last;plans])),[],'all')<=.105002 && max(abs(plans),[],'all')<=1.050002)
value=[1;y]'*M*[1;y];
record=[u status info.iterations min(m) max(m) meanCommand S.M(1) ...
    max(abs(diff([last,last;plans])),[],'all') max(abs(plans),[],'all') value];
jump=y(ir)-warm(:,2);du=[jump;y(im)];
dv=S.Jv*du;dy=squeeze(S.J(1,:,:))'*du;
stats=[S.M(1),meanCommand,status,value,info.iterations,c.mid,ub,u,...
    S.M',m',S.leverage',S.v',dv',dy',v(1:K)'];
end
