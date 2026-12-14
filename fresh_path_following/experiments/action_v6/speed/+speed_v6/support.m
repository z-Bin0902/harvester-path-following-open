function [lambda,exposure,near]=support(label,plan,last,rl,memory)
% Only the provisional action plan and the measured prefix are used.
q=plan(:);
switch erase(label,"Free")
    case "none"
        lambda=zeros(16,1);
    case "all"
        lambda=ones(16,1);
    case "delay"
        lambda=exp(-(0:15)'/4);
    case "halfway"
        lambda=.5*ones(16,1);
    case "narrow"
        lambda=exp(-.5*((q-last)/.105).^2);
    case "local"
        lambda=exp(-.5*((q-last)/.21).^2);
    case "cloud"
        G=rl.Gf;mu=G(4,6)/G(6,6);sd=sqrt(max(0,G(4,4)/G(6,6)-mu^2)+.105^2);
        lambda=exp(-.5*((q-mu)/sd).^2);
    case {"near","action","cover","wide","recent","both","paired","residual","balance"}
        % Distance to the closest measured transition in the last two seconds.
        T=[memory.x]';u=[memory.applied]';du=u-T(:,6);
        X=[rl.current.z;last;last;1];F=zeros(16,6);
        for j=1:16
            X(4)=q(j);F(j,:)=X';
            X(1:3)=X(1:3)+rl.model'*X;X(5)=q(j);
        end
        D=((q-u')/.21).^2;
        if ~startsWith(label,"near")
            D=D+((q-F(:,5)-du')/.105).^2;
        end
        if ~startsWith(label,["near","action"])
            D=D+((F(:,3)-T(:,5)')/.21).^2+((F(:,1)-T(:,3)')/.105).^2;
        end
        if startsWith(label,"recent"),D=D-2*log(.90)*(9:-1:0);end
        if startsWith(label,"wide"),D=D/4;end
        lambda=exp(-.5*min(D,[],2));
        if startsWith(label,["both","paired","balance"])
            % Long-model uncertainty on these same queries. When weakly
            % supported, the base response is itself an extrapolation.
            R=blkdiag(rl.firstGram,diag([.05 .05 .05 .05 .05 .5]));
            Q=[F,F*rl.context];
            leverage=sum(Q'.*((rl.Gc+R)\Q'),1)';
            ratio=rl.Gf(6,6)*max(0,leverage);
            if startsWith(label,"paired"),ratio=ratio*10;end
            near=lambda;exposure=ratio./(1+ratio);
            lambda=(lambda+ratio)./(1+ratio);
        end
        if startsWith(label,["residual","balance"])
            % Compare measured one-step prediction errors over the window.
            z=T(:,3:5);pred=[z u T(:,6) ones(10,1)];
            dz=diff([z;rl.current.z'],1,1);
            err=dz-pred*rl.bank;move=pred*rl.offset;
            alpha=max(0,min(1,sum(move.*err,'all')/(sum(err.^2,'all')+eps)));
            lambda=lambda+(1-lambda)*alpha;
        end
    case "info"
        X=[rl.current.z;last;last;1];F=zeros(6,16);
        for j=1:16
            X(4)=q(j);F(:,j)=X;
            X(1:3)=X(1:3)+rl.model'*X;X(5)=q(j);
        end
        G=rl.Gf+diag([.1 .1 .1 .1 .1 5]);
        lambda=1./(1+sum(F.*(G\F),1)'*3);
    otherwise
        error("Unknown projection %s",label)
end
end
