function varargout=b1r_common(action,varargin)
%B1R_COMMON Shared B1R helpers (docs/RESIDUAL_FUSION_B1R_PROTOCOL.md).
%   q = b1r_common("residual",W,mode,noise)        runner option shadow.residual
%   x = b1r_common("ou",seed,n)                     OU exploration noise
%   [r,terms] = b1r_common("reward",ey,epsi,yaw,vx,kappa,a,near)
%   [tr,ret] = b1r_common("transitions",trace)      TD3 transitions from the residual trace
%   v = b1r_common("ey_rms",r)                      controller-side e_y RMS (diag column 1)
switch string(action)
    case "residual"
        [W,mode,noise]=varargin{:};
        varargout={struct('actor',W,'mode',string(mode),'noise',noise,'max_deg',1,'rate_deg_s',2)};
    case "ou"
        [seed,n]=varargin{:}; g=RandStream('mt19937ar','Seed',seed); rho=exp(-.2/1); sigma=.3;
        x=zeros(1,n); for k=2:n, x(k)=rho*x(k-1)+sigma*sqrt(1-rho^2)*randn(g); end
        varargout={x};
    case "reward"
        [varargout{1:2}]=reward(varargin{:});
    case "transitions"
        [varargout{1:2}]=transitions(varargin{1});
    case "ey_rms"
        c=varargin{1}.logs.controller.values; ok=c(:,11)>.5 & c(:,5)>.5;
        varargout={sqrt(mean(c(ok,1).^2))};
    otherwise
        error('PFCS:B1R:Common','Unknown action.');
end
end

function [r,terms]=reward(ey,epsi,yaw,vx,kappa,a,near)
terms=struct('lateral',-2*ey^2,'heading',-3*epsi^2,'yaw_tracking',-5*(yaw-vx*kappa)^2, ...
    'magnitude',-.5*a^2,'boundary',-11*double(near));
r=terms.lateral+terms.heading+terms.yaw_tracking+terms.magnitude+terms.boundary;
end

function [tr,ret]=transitions(T)
% Stored action = applied residual / 1 deg (what actually reached the command).
ix=residual_command_runtime("trace_index",[]); rMax=deg2rad(1);
tr=struct('obs',zeros(17,0),'act',zeros(1,0),'rew',zeros(1,0),'next',zeros(17,0),'done',zeros(1,0)); ret=NaN;
if isempty(T), return; end
[~,keep]=unique(T(:,ix.tick),'last'); T=T(sort(keep),:);   % one row per controller tick
active=find(T(:,ix.active)>.5); n=numel(active);
obs=zeros(17,n); act=zeros(1,n); rew=zeros(1,n); nxt=zeros(17,n); done=zeros(1,n);
for j=1:n
    k=active(j); last=j==n;
    if ~last && T(active(j+1),ix.tick)==T(k,ix.tick)+1
        k2=active(j+1); d=0;
    elseif k+1<=size(T,1) && T(k+1,ix.tick)==T(k,ix.tick)+1
        k2=k+1; d=1;          % next tick inactive (reference invalid or path end)
    else
        k2=k; d=1;            % run stopped at this tick
    end
    a=T(k,ix.r)/rMax;
    rew(j)=reward(T(k2,ix.ey),T(k2,ix.epsi),T(k2,ix.yaw),max(T(k2,ix.vx),.1),T(k2,ix.kappa),a,T(k2,ix.near)>.5);
    obs(:,j)=T(k,ix.obs).'; act(j)=a; done(j)=d;
    if d==1, nxt(:,j)=T(k,ix.obs).'; else, nxt(:,j)=T(k2,ix.obs).'; end
end
if n>0, tr=struct('obs',obs,'act',act,'rew',rew,'next',nxt,'done',done); ret=sum(rew); end
end
