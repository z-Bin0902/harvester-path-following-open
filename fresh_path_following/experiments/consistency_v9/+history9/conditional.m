function [B,G,lag]=conditional(J,mode)
% Regress the same measured increments, optionally including 1 more sample of history.
% The first 14 regressors and the response live in J.data, ordered by completed transition.
n=J.n;T=J.data(1:n,:);Y=T(:,15:19);
X=T(:,1:14);z=J.prev;
lag=zeros(4,1);
if any(mode==["body","history","direct","smooth"])
    % Last yaw/speed increment. No future difference enters an input row.
    delta=[0 0;Y(1:end-1,[1 4])];
    cmd=[X(:,4)-X(:,5) X(:,8)-X(:,9)];
    cmd=[0 0;cmd(1:end-1,:)];
    lag=[Y(end,1);Y(end,4);X(end,4)-X(end,5);X(end,8)-X(end,9)];
    if mode=="body",cmd(:)=0;lag(3:4)=0;end
    X=[X delta cmd];
    context=T(:,20);
    if mode=="smooth",context=filter(.2,[1 -.8],context);end
    reg=.002*eye(size(X,2));reg(6,6)=.01;
    prior=(X'*X+reg)\(X'*Y);
    wt=exp(-.5*((context-context(end))/.03).^2);
    W=X'.*wt';G=W*X+reg;B=G\(W*Y+reg*prior);
else
    G=J.local;B=J.coef;
end
end
