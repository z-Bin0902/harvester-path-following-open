function summary=stage5_replay(root,out)
%STAGE5_REPLAY Zero-Plant replay gate of docs/MHE_ACTUATOR_STAGE5_PROTOCOL.md.
% Replays the identifier on the stage-4 MP records (K0/K2/K4, low-speed bend
% scenes 4 5 7 8 10 11 13 14): applied command delayed one tick (the runtime's
% Applied Command Delay) and the measured steering angle, stepping only on
% sensor-enabled ticks as mhe_joint_runtime does. Fidelity check first: the
% rate_rms_static replay must reproduce the logged stage-4 actuator estimate.
root=char(root); out=char(out);
addpath(root,fullfile(root,'src'));
assert(strcmp(which('mhe_actuator_identify'),fullfile(root,'src','mhe_actuator_identify.m')));
P=jsondecode(fileread(fullfile(root,'results','mhe_actuator_stage2_20261024','peff_attempt_01','peff_summary.json'))); pe=P.P_eff;
starts=struct('K0',[pe.wn pe.zeta 0],'K2',[1.5 .9 0],'K4',[1.5 .9 1.5]);
acfg=anmpc_config(); scenes=[4 5 7 8 10 11 13 14];
band=@(w,z)abs(w-pe.wn)<=.4 & abs(z-pe.zeta)<=.15;
recs={}; fidelity=0;
for level=["K0","K2","K4"]
    v=starts.(char(level));
    base=struct('Ts',acfg.Ts,'wn',v(1),'zeta',v(2),'rate',acfg.rateMax,'angleMax',acfg.deltaSoftMax,'offset',deg2rad(v(3)));
    for n=scenes
        z=load(fullfile(root,'results','mhe_actuator_stage4_20261025','matrix',sprintf('mp_%s_s%02d',lower(level),n),'run.mat'),'r'); r=z.r;
        old=base; old.gateMetric="rate_rms_static"; [~,eOld]=replay(mhe_actuator_identify("config",old),r);
        logged=r.logs.mhe.actuator.values(end,:).';
        fidelity=max([fidelity;abs(eOld(3:6)-logged(3:6));abs(eOld(10)-logged(10))]);
        neu=base; neu.gateMetric="burst_info"; [acc,e,stats]=replay(mhe_actuator_identify("config",neu),r);
        rec=struct('level',level,'scene',n,'speed',r.config.vx_ref_mps,'final_wn',e(3),'final_zeta',e(4), ...
            'final_offset_deg',rad2deg(e(6)),'final_in_band',band(e(3),e(4)),'accepted_full',size(acc,1), ...
            'accepted_in_band',nnz(band(acc(:,1),acc(:,2))),'first_full_t',firstOr(acc(:,4)),'attempts',stats.attempts, ...
            'tried',stats.tried,'rejected_improvement',stats.improvement,'rejected_std',stats.std, ...
            'rejected_fit',stats.fit,'static_updates',stats.static,'max_burst_deg_s',stats.maxBurst, ...
            'stage4_final_wn',logged(3),'stage4_final_zeta',logged(4));
        rec.accepted=acc; recs{end+1}=rec; %#ok<AGROW>
        fprintf('REPLAY %s s%02d: wn %.3f zeta %.3f off %.2f full=%d (in band %d) tried=%d static=%d\n', ...
            level,n,e(3),e(4),rad2deg(e(6)),rec.accepted_full,rec.accepted_in_band,stats.tried,stats.static);
    end
end
R=[recs{:}]; lv=string({R.level});
k2=nnz([R(lv=="K2").final_in_band]); k4=nnz([R(lv=="K4").final_in_band]);
k0bad=sum([R(lv=="K0").accepted_full]-[R(lv=="K0").accepted_in_band]);
summary=struct('fidelity_max_abs_difference',fidelity,'fidelity_passed',fidelity<=1e-9, ...
    'k2_final_in_band',k2,'k4_final_in_band',k4,'k0_accepted_out_of_band',k0bad, ...
    'k0_accepted_full',sum([R(lv=="K0").accepted_full]),'records',{recs},'conclusion_allowed',false);
summary.passed=summary.fidelity_passed && k2>=6 && k4>=6 && k0bad==0;
fid=fopen(fullfile(out,'replay_summary.json'),'w'); fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true)); fclose(fid);
fprintf('REPLAY passed=%d fidelity=%.2g K2 %d/8 K4 %d/8 K0 out-of-band %d\n',summary.passed,fidelity,k2,k4,k0bad);
end

function [acc,e,stats]=replay(cfg,r)
u=r.logs.applied.values(:,1); tu=r.logs.applied.t; ts=r.logs.sensor.t; sv=r.logs.sensor.values;
s=mhe_actuator_identify("init",cfg); acc=zeros(0,4); prev=0;
stats=struct('attempts',0,'tried',0,'improvement',0,'std',0,'fit',0,'static',0,'maxBurst',0);
e=mhe_actuator_identify("estimate",cfg,s);
for k=1:numel(ts)
    j=find(abs(tu-ts(k))<1e-9,1,'last'); assert(~isempty(j),'PFCS:Stage5:Align','Applied log misses tick %g.',ts(k));
    if sv(k,1)>.5
        [s,e,info]=mhe_actuator_identify("step",cfg,s,prev,sv(k,8));
        if isfield(info,'attempt') && info.attempt && isfield(info,'burst')
            stats.attempts=stats.attempts+1; stats.maxBurst=max(stats.maxBurst,rad2deg(info.burst));
            stats.tried=stats.tried+info.tried; stats.static=stats.static+info.static;
            if info.accepted
                acc(end+1,:)=[info.params(1),info.params(2),rad2deg(info.params(3)),ts(k)]; %#ok<AGROW>
            elseif info.tried
                okFit=isfinite(info.fitRms) && info.fitRms<=cfg.maxFitRms;
                stats.fit=stats.fit+~okFit;
                stats.improvement=stats.improvement+(okFit && info.improvement<cfg.minImprovement);
                stats.std=stats.std+(okFit && info.improvement>=cfg.minImprovement);
            end
        end
    else
        e=mhe_actuator_identify("estimate",cfg,s);
    end
    prev=u(j);
end
end

function v=firstOr(x)
if isempty(x), v=NaN; else, v=x(1); end
end
