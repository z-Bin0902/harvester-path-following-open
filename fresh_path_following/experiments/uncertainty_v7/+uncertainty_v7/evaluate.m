function [alpha,brake,diag7]=evaluate(B,rl,memory,plan,last,v,mid,lambda,exposure,near,mode)
% A second, independently parameterized model rates the *same* steering plan.
% W goes from 19 measured/action features to [dr, dl, dd, dv, db].
z=B.prev(1:5);h=zeros(3,1);p=h;X=repmat(z,1,3);u0=last;
W=B.coef;G=B.local;
leverage=0;
for j=1:5
    u=plan(j);
    r=X(1:3,1);s=X(1:3,2);
    q=uncertainty_v7.features(X(:,3),u,u0,mid,mid);
    Y=X;
    Y(1:3,1)=r+rl.bank'*[r;u;u0;1];
    Y(1:3,2)=s+rl.model'*[s;u;u0;1];
    Y(:,3)=X(:,3)+W'*q;
    h1=h+.1*(X(1,:)+Y(1,:))';
    p=p+.1*(X(4,:)'.*sin(h)+X(2,:)'.*cos(h)+Y(4,:)'.*sin(h1)+Y(2,:)'.*cos(h1));
    leverage=leverage+q'*(G\q);
    X=Y;h=h1;u0=u;
end
d=p(2)-p(1);e=p(3)-p(1);ho=leverage/5;
% Direction from the projection onto the segment joining the two forecasts.
% Near agreement or poor support leaves the prior weights in place.
g=max(0,min(1,d*e/(d^2+eps)));
authority=d^2/(d^2+.01^2*(1+ho));
gap=exposure.*(1-near);a0=mean(gap);sig=abs(d)/hypot(.05,d);
alpha=lambda;brake=a0;
if startsWith(mode,"rate") || startsWith(mode,"both")
    alpha(1:5)=lambda(1:5)+authority*(g-lambda(1:5));
elseif startsWith(mode,"blend")
    alpha=lambda+authority*(g-lambda);
elseif startsWith(mode,"full")
    alpha=ones(16,1);
end
if endsWith(mode,"Nom"),brake=0;
elseif endsWith(mode,"Move"),brake=a0*sig;
elseif endsWith(mode,"Cost"),brake=a0*(1-(1-sig)^2);
elseif endsWith(mode,"Risk"),brake=mean(exposure)*sig;
elseif endsWith(mode,"Mass")
    brake=a0*(1-B.mass/B.n);
elseif endsWith(mode,"Spread")
    brake=a0*sqrt(max(0,1-B.mass/B.n));
elseif endsWith(mode,"Union")
    brake=a0*(1-(1-sig)*B.mass/B.n);
elseif endsWith(mode,"Count")
    brake=a0*50/(50+B.mass);
elseif endsWith(mode,"CountMix")
    brake=a0*(1-(1-sig)*B.mass/(50+B.mass));
elseif endsWith(mode,"Watch")
    scale=abs(B.innovation)/hypot(.05,B.innovation);
    brake=a0*(1-(1-sig)*(1-scale));
end
diag7=[p',g,authority,sig,a0,brake,ho,B.signal,B.mass,B.innovation,last,v,mid];
assert(all(isfinite(diag7)) && brake>=0 && brake<=1+1e-10)
end
