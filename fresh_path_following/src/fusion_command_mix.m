function out = fusion_command_mix(mpc,rl,previous,alpha,cfg)
%FUSION_COMMAND_MIX Convex combination in a common applied-command interval.
% Invalid RL explicitly falls back to MPC. An invalid MPC candidate is an
% interface error, not silently clipped. This is not a Plant safety proof.
tol=1e-12;
validateattributes(previous,{'double'},{'real','finite','scalar'});
validateattributes(alpha,{'double'},{'real','finite','scalar'});
assert(isfinite(cfg.alpha_max) && cfg.alpha_max>0 && cfg.alpha_max<=1 && ...
    alpha>=0 && alpha<=cfg.alpha_max, ...
    'PFCS:SharedRL:Alpha','Trust must belong to [0,alpha_max] within [0,1].');
validateattributes(cfg.command_max_rad,{'double'},{'real','finite','scalar','positive'});
validateattributes(cfg.command_increment_max_rad,{'double'}, ...
    {'real','finite','scalar','positive'});
assert(abs(previous)<=cfg.command_max_rad+tol, ...
    'PFCS:SharedRL:History','Previous applied command is outside its bound.');
lo=max(-cfg.command_max_rad,previous-cfg.command_increment_max_rad);
hi=min(cfg.command_max_rad,previous+cfg.command_increment_max_rad);
assert(candidateValid(mpc,lo,hi,tol),'PFCS:SharedRL:MPCCandidate', ...
    'MPC candidate must use the actual previous command and common bounds.');
valid=candidateValid(rl,lo,hi,tol); used=alpha; reason="OK";
if ~valid, used=0; reason="INVALID_RL_MPC_ONLY"; end
% Do not multiply an invalid candidate by zero; preserve exact endpoints.
if used==0
    command=mpc;
elseif used==1
    command=rl;
else
    command=(1-used)*mpc+used*rl;
end
assert(command>=lo-tol && command<=hi+tol, ...
    'PFCS:SharedRL:Command','Mixed command violated the common interval.');
out=struct('command_rad',command,'mpc_command_rad',mpc,'rl_command_rad',rl, ...
    'previous_command_rad',previous,'candidate_difference_rad',rl-mpc, ...
    'alpha_requested',alpha,'alpha_used',used,'rl_valid',valid, ...
    'lower_rad',lo,'upper_rad',hi,'reason',reason);
end

function valid=candidateValid(x,lo,hi,tol)
valid=isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && ...
    x>=lo-tol && x<=hi+tol;
end
