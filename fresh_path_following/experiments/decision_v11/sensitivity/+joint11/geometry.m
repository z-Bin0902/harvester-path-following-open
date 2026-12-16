function [u,pick,allocation,record,preview,loss,margin,expected]=geometry(x,fit,a,v,w,ub,ur,old,mode,offset,lambda,shift)
% Optimize the current command jointly with two constrained continuations.
% The branch point is an approximation to recourse, not knowledge of the plant.
n=numel(v);assert(n==16);
% Relinearize the header's Frenet projection at the measured state every tick.
% Project body longitudinal and header lateral velocity onto the tangent.
h0=x(2);ell=x(4);L=cos(h0);B=sin(h0);
station=max(.2,(v*L-ell*B)/max(.25,1-a.k(1)*x(1)));
idx=min(numel(a.k)-1,[0;cumsum(station)]/max(.2,a.v));
ii=min(numel(a.k)-1,1+floor(idx));c=a.k(ii)+(idx-ii+1).*(a.k(ii+1)-a.k(ii));
k=[c(1:end-1),c(2:end)]';
persistent D I opts
if isempty(opts)
    I=eye(n);D=I-diag(ones(n-1,1),-1);
    opts=optimoptions('quadprog','Algorithm','active-set','Display','off');
end
last=x(6);b=last*I(:,1);grid=(0:8)/8;
alpha=old+max(-.15,min(.15,grid-old));
nine=(1-alpha)*ub+alpha*ur;
[p1,r1,c1]=condense(x,fit(:,:,1),k,v,D,b,offset(:,:,1),lambda,[]);
[p2,r2,c2]=condense(x,fit(:,:,2),k,v,D,b,offset(:,:,2),lambda,shift);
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
loss=Inf;margin=0;expected=0;
if success==1
    loss=z'*H*z+2*f'*z+w*c1+(1-w)*c2;
    assert(max(abs(A*z-q))<=.105+1e-6 && max(abs(z))<=1.05+1e-6);
    % Each column delays exactly one move. A nominally rate-feasible
    % plan is recovered by clipping to the cone from the held command.
    % The first action of the two branches remains identical.
    a1=catchup(z(1:n),last);
    if numel(z)==2*n-1
        a2=catchup(z(ix),last);lag=[a1;a2(2:end,:)];
    else
        lag=a1;
    end
    assert(max(abs(A*lag-q),[],'all')<=.105002)
    % Only the part still unreachable AFTER the skipped increment.
    % Cancel the skipped diagonal, retain the actuator cone on the suffix.
    % Quadratic sensitivity in the same units as the nominal loss.
    spill=tril(a1-z(1:n),-1);
    if numel(z)==2*n-1
        second=tril(a2-z(ix),-1);
        spill=[spill;second(2:end,:)];
    end
    energy=max(0,sum(spill.*(H*spill),1));margin=max(energy);expected=mean(energy);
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
function [P,r,cost0]=condense(x,model,k,v,D,b,offset,lambda,shift)
% z = [yaw; header-side velocity; belt half-difference; previous command; 1].
% Exact affine input sensitivities for the small-angle dynamics used by
% the regulator. Each row below is [constant, coefficients for all commands].
n=numel(v);U=[zeros(n,1),eye(n)];one=zeros(1,n+1);one(1)=1;
x0=x(3:5);Z=x0*one;e=x(1)*one;h=x(2)*one;old=x(6)*one;
F=eye(3)+model(1:3,:)';G=model(4:6,:)';
E=zeros(n,n+1);B=E;rate=E;c=mean(k,1)';
L=cos(x(2));sn=sin(x(2));ell=x(4);
for t=1:n
    next=F*Z+G*[U(t,:);old;one]+lambda(t)*offset'*[Z;U(t,:);old;one];
    if ~isempty(shift) && t<=size(shift.map,3)
        % Two independent paths to the same horizon, with the same command variables.
        if t<=5
            next=shift.map(:,:,t);
            anchor=next;
        else
            anchor=F*anchor+G*[U(t,:);old;one]+lambda(t)*offset'*[anchor;U(t,:);old;one];
            next=anchor+shift.support(t)*(shift.map(:,:,t)-anchor);
        end
    end
    old=U(t,:);
    % de/dt = v*sin(h)+lat*cos(h), dh/dt = yaw - curvature * ds/dt.
    % ds/dt = (v*cos(h)-lat*sin(h))/(1-curvature*e). First-order
    % sensitivity in e, h and lat keeps the constrained problem quadratic.
    lat=.5*(Z(2,:)+next(2,:));
    forward=v(t)*L-ell*sn;side=v(t)*sn+ell*L;den=max(.25,1-c(t)*x(1));
    ds=(forward*one-sn*(lat-ell*one)-side*(h-x(2)*one))/den ...
        +(forward*c(t)/den^2)*(e-x(1)*one);
    dh=.2*(.5*(Z(1,:)+next(1,:))-c(t)*ds);
    de=v(t)*sn*one+L*lat+forward*(h+.5*dh-x(2)*one);
    e=e+.2*de;h=h+dh;Z=next;E(t,:)=e;B(t,:)=h;rate(t,:)=de;
end
T=[E;B;rate;[-b,D]];
discount=.985.^(0:n-1)';
weights=[25*(1+2*min(1,c.^2/.0324)).*discount;.18*discount;2*discount; ...
    10*(.5585053606/1.05)^2*discount];
L=T(:,2:end)'*(weights.*T);P=L(:,2:end);r=L(:,1);cost0=T(:,1)'*(weights.*T(:,1));
end

function holds=catchup(plan,last)
n=numel(plan);d=(1:n)'-(1:n);
root=[last;plan(1:end-1)]';span=max(0,d)*.105;
holds=min(root+span,max(root-span,plan));
holds=tril(holds)+triu(repmat(plan,1,n),1);
end
