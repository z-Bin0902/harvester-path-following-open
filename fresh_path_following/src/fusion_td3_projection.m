function [action,command,detail]=fusion_td3_projection(request,context,cfg)
%FUSION_TD3_PROJECTION Differentiable counterpart of fusion_residual_action.
% Context is numeric and non-learnable. REQUEST may be a traced dlarray.
validateattributes(context,{'double'},{'real','finite','2d','nrows',34});
count=size(context,2); raw=request;
if isa(request,'dlarray'), raw=extractdata(request); end
assert(isnumeric(raw) && isreal(raw) && isequal(size(raw),[1,count]) && all(isfinite(raw)), ...
    'PFCS:FusionTD3:ActionShape','One finite requested action per context is required.');
i=cfg.index; f=cfg.fusion; tol=1e-12;
alpha=context(i.alpha,:); enabled=context(i.enabled,:);
base=context(i.base,:)*cfg.base_scale;
previous=context(9,:)*f.history_scale_rad;
assert(all(alpha>=0 & alpha<=f.alpha_max) && all(ismember(enabled,[0,1])) && ...
    all(enabled==1 | alpha==0),'PFCS:FusionTD3:Trust','Invalid applied trust or enable flag.');
assert(all(context(i.speed,:)>0) && all(context(i.remaining,:)>=0 & context(i.remaining,:)<=1), ...
    'PFCS:FusionTD3:ContextRange','Invalid speed or remaining distance.');
assert(all(abs(context(9:10,:)*f.history_scale_rad)<=f.command_max_rad+tol,'all') && ...
    all(abs(base)<=f.base_command_max_rad+tol) && ...
    all(abs(base-previous)<=f.command_increment_max_rad+tol), ...
    'PFCS:FusionTD3:UnsafeBase','Baseline and applied-command histories violate the contract.');
lower=max([-alpha*f.residual_max_rad;-f.command_max_rad-base; ...
    previous-f.command_increment_max_rad-base],[],1);
upper=min([alpha*f.residual_max_rad;f.command_max_rad-base; ...
    previous+f.command_increment_max_rad-base],[],1);
assert(all(lower<=upper+tol),'PFCS:FusionTD3:Infeasible','Empty residual interval.');
denominator=(alpha+double(alpha==0))*f.residual_max_rad;
lo=lower./denominator; hi=upper./denominator;
lo(alpha==0)=-1; hi(alpha==0)=1;
bounded=min(1,max(-1,request));
action=enabled.*min(hi,max(lo,bounded));
command=base+alpha.*f.residual_max_rad.*action;
detail=struct('lower_normalized',lo,'upper_normalized',hi, ...
    'base_command_rad',base,'previous_command_rad',previous,'alpha',alpha, ...
    'actor_eligible',enabled==1 & alpha>0);
end
