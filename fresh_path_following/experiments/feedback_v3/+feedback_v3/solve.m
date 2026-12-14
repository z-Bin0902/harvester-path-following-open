function [u,pick,allocation,record,preview,loss]=solve(x,fit,k,v,w,ub,ur,old,mode)
% Optimize the current command jointly with two constrained continuations.
% The branch point is an approximation to recourse, not knowledge of the plant.
n=numel(v);assert(n==16);
persistent D I opts
if isempty(opts)
    I=eye(n);D=I-diag(ones(n-1,1),-1);
    opts=optimoptions('quadprog','Algorithm','active-set','Display','off');
end
last=x(6);b=last*I(:,1);grid=(0:8)/8;
alpha=old+max(-.15,min(.15,grid-old));
nine=(1-alpha)*ub+alpha*ur;
[p1,r1,c1]=condense(x,fit(:,:,1),k,v,D,b);
[p2,r2,c2]=condense(x,fit(:,:,2),k,v,D,b);
if mode=="shared" || mode=="common"
    H=w*p1+(1-w)*p2;f=w*r1+(1-w)*r2;
    A=D;q=b;
else
    % Decision vector = [u0, u1:M...u15:M, u1:R...u15:R].
    ix=[1,n+(1:n-1)];A=zeros(2*n,2*n-1);H=zeros(2*n-1);f=zeros(2*n-1,1);
    H(1:n,1:n)=w*p1;H(ix,ix)=H(ix,ix)+(1-w)*p2;
    f(1:n)=w*r1;f(ix)=f(ix)+(1-w)*r2;
    A(1:n,1:n)=D;A(n+1:end,ix)=D;q=[b;b];
    A(n+1,:)=[];q(n+1)=[];
end
lo=-1.05*ones(size(f));hi=-lo;
if mode=="hull" || mode=="common"
    lo(1)=min(ub,ur);hi(1)=max(ub,ur);
end
start=min(hi(1),max(lo(1),last))*ones(size(f));
[z,~,success,info]=quadprog((H+H')/2,f,[A;-A],[.105+q;.105-q],[],[],lo,hi,start,opts);
loss=Inf;
if success==1
    loss=z'*H*z+2*f'*z+w*c1+(1-w)*c2;
    assert(max(abs(A*z-q))<=.105+1e-6 && max(abs(z))<=1.05+1e-6);
    best=counterfactual_v2.Controller.limit(z(1),last);
    if mode=="shared" || mode=="common",preview=[z,z];else,preview=[z(1:n),z(ix)];end
else
    best=ub;preview=ones(n,2)*ub;
end
pick=15;allocation=old;u=best;
if mode=="grid"
    % Project the continuous minimizer onto the same first-action set.
    dist=abs(nine-best);tied=find(dist<=min(dist)+1e-12);
    [~,pos]=min(abs(alpha(tied)-old));pick=tied(pos);
    allocation=alpha(pick);u=nine(pick);
end
record=[best,success,info.iterations,min(nine),max(nine),min(ub,ur),max(ub,ur), ...
    max(abs(diff([last,last;preview])),[],'all'),max(abs(preview),[],'all')];
end
function [P,r,cost0]=condense(x,model,k,v,D,b)
% z = [yaw; header-side velocity; belt half-difference; previous command; 1].
% Exact affine input sensitivities for the small-angle dynamics used by
% the regulator. Each row below is [constant, coefficients for all commands].
n=numel(v);U=[zeros(n,1),eye(n)];one=zeros(1,n+1);one(1)=1;
x0=x(3:5);Z=x0*one;e=x(1)*one;h=x(2)*one;old=x(6)*one;
F=eye(3)+model(1:3,:)';G=model(4:6,:)';
E=zeros(n,n+1);B=E;rate=E;c=mean(k,1)';
for t=1:n
    next=F*Z+G*[U(t,:);old;one];old=U(t,:);
    dh=.2*(.5*(Z(1,:)+next(1,:))-c(t)*v(t)*one);
    de=v(t)*(h+.5*dh)+.5*(Z(2,:)+next(2,:));
    e=e+.2*de;h=h+dh;Z=next;E(t,:)=e;B(t,:)=h;rate(t,:)=de;
end
T=[E;B;rate;[-b,D]];
discount=.985.^(0:n-1)';
weights=[25*(1+2*min(1,c.^2/.0324)).*discount;.18*discount;2*discount; ...
    10*(.5585053606/1.05)^2*discount];
L=T(:,2:end)'*(weights.*T);P=L(:,2:end);r=L(:,1);cost0=T(:,1)'*(weights.*T(:,1));
end
