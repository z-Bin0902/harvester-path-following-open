function [B,Vinv]=identify(ctrl)
% Each candidate has access to the identical causal information set.
J=ctrl.judge;n=J.n;
T=J.data(1:n,:);
% Prior over causal decays is fixed. Their readout is identified from
% measured belt increments, with the instantaneous response factored out.
mem=ctrl.mem10(1:n+1,:);
Y=T(:,15:19);F=[T(:,1:14),mem(1:n,:)];
if ctrl.mode=="nomemory"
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
end
