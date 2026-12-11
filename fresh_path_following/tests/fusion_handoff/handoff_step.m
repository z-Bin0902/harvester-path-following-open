function [applied,next,trace]=handoff_step(t,sensor,estimate,mpc,diag,previous,h,cfg,path,reference)
[applied,history,trace]=fusion13_step(sensor,estimate,mpc,diag,previous,h(1:14),cfg,path,reference);
plan=handoff_schedule("get");
stage=h(15);s=diag(3);eta=(plan.arc_start-s)/max(.1,sensor(5));original=trace(7);
if plan.intervene && t>=plan.checkpoint_s-1e-9 && stage<2 && trace(14)>.5
    if s>=plan.arc_end
        stage=2;
    elseif stage==0 && eta<=plan.lead_s+1e-10
        stage=1;
    end
    if stage<2
        target=plan.fraction*double(stage==1);
        alpha=target*double(trace(10)>.5);
        limits=struct('alpha_max',1,'command_max_rad',cfg.policy.cfg.action_upper_rad, ...
            'command_increment_max_rad',cfg.policy.cfg.action_step_rad);
        mix=fusion_command_mix(trace(3),trace(4),previous,alpha,limits);
        applied=mix.command_rad;trace(5:7)=[applied;target;mix.alpha_used];
    end
end
next=[history;stage];
trace=[trace;stage;s;eta;original;plan.lead_s];
end
