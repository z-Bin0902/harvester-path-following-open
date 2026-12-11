function [applied,next,trace]=continuous_step(t,sensor,estimate,mpc,diag,previous,h,cfg,path,reference)
% One uninterrupted controller. Only the scheduled steering weight is overridden.
[applied,trust,trace]=fusion13_step(sensor,estimate,mpc,diag,previous,h(1:14),cfg,path,reference);
original=trace(7); s=diag(3); stages=h(15:16); exits=h(17:18);
rule=0; % 0 original, 1 MHE approach, 2 RL on approach/arc, 3 MHE after complete turn
for j=1:2
    if trace(14)>.5 && stages(j)<4 && s>=cfg.approach(j)
        if s>=cfg.turn_out(j)
            stages(j)=4; exits(j)=t;
        elseif s>=cfg.arc_out(j)
            stages(j)=3;
        elseif stages(j)<2
            eta=(cfg.arc_in(j)-s)/max(.1,sensor(5));
            stages(j)=1+double(eta<=cfg.lead+1e-10);
        end
    end
    if stages(j)==4 && t>=exits(j)+cfg.exit_s-1e-9
        stages(j)=5;
    end
    if stages(j)==1 || stages(j)==2
        rule=stages(j);
    elseif stages(j)==4 && cfg.exit_mhe
        rule=3;
    end
end
if rule~=0 && trace(14)>.5
    target=cfg.fraction*double(rule==2);
    limits=struct('alpha_max',1,'command_max_rad',cfg.policy.cfg.action_upper_rad, ...
        'command_increment_max_rad',cfg.policy.cfg.action_step_rad);
    mix=fusion_command_mix(trace(3),trace(4),previous,target*double(trace(10)>.5),limits);
    applied=mix.command_rad; trace(5:7)=[applied;target;mix.alpha_used];
end
next=[trust;stages;exits];
trace=[trace;stages;exits;s;original;rule];
end
