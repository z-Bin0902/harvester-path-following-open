function summary=stage5h_replay(root,out)
%STAGE5H_REPLAY Zero-Plant replay gate of docs/MHE_ACTUATOR_STAGE5H_PROTOCOL.md.
% Replays the identifier on all 75 stage-4 MP records (K0..K4 x 15 scenes):
% applied command delayed one tick and the measured steering angle,
% stepping only on sensor-enabled ticks as mhe_joint_runtime does. Fidelity:
% the rate_rms_static replay must reproduce the logged stage-4 estimate.
root=char(root); out=char(out);
addpath(root,fullfile(root,'src'));
assert(strcmp(which('mhe_actuator_identify'),fullfile(root,'src','mhe_actuator_identify.m')));
P=jsondecode(fileread(fullfile(root,'results','mhe_actuator_stage2_20261024','peff_attempt_01','peff_summary.json'))); pe=P.P_eff;
starts=struct('K0',[pe.wn pe.zeta 0],'K1',[pe.wn pe.zeta 0],'K2',[1.5 .9 0],'K3',[pe.wn pe.zeta 1.5],'K4',[1.5 .9 1.5]);
acfg=anmpc_config(); scenes=1:15; lowBend=[4 5 7 8 10 11 13 14];
band=@(w,z)abs(w-pe.wn)<=.4 & abs(z-pe.zeta)<=.15;
recs={}; fidelity=0;
for level=["K0","K1","K2","K3","K4"]
    v=starts.(char(level));
    base=struct('Ts',acfg.Ts,'wn',v(1),'zeta',v(2),'rate',acfg.rateMax,'angleMax',acfg.deltaSoftMax,'offset',deg2rad(v(3)));
    for n=scenes
        z=load(fullfile(root,'results','mhe_actuator_stage4_20261025','matrix',sprintf('mp_%s_s%02d',lower(level),n),'run.mat'),'r'); r=z.r;
        old=base; old.gateMetric="rate_rms_static"; [~,eOld]=replay(mhe_actuator_identify("config",old),r);
        logged=r.logs.mhe.actuator.values(end,:).';
        fidelity=max([fidelity;abs(eOld(3:6)-logged(3:6));abs(eOld(10)-logged(10))]);
        neu=base; neu.gateMetric="burst_hybrid"; [pub,e,stats]=replay(mhe_actuator_identify("config",neu),r);
        rec=struct('level',level,'scene',n,'low_speed_bend',ismember(n,lowBend),'speed',r.config.vx_ref_mps, ...
            'final_wn',e(3),'final_zeta',e(4),'final_offset_deg',rad2deg(e(6)),'final_in_band',band(e(3),e(4)), ...
            'published',size(pub,1),'published_in_band',nnz(band(pub(:,1),pub(:,2))),'first_publish_t',firstOr(pub(:,4)), ...
            'full_updates',size(stats.full,1),'full_in_band',nnz(band(stats.full(:,1),stats.full(:,2))), ...
            'tried',stats.tried,'candidates',stats.candidates,'near_bound',stats.nearBound,'pooled',stats.pooled, ...
            'static_updates',stats.static,'stage4_final_wn',logged(3),'stage4_final_zeta',logged(4));
        rec.publications=pub; rec.full=stats.full; rec.candidate_params=stats.candParams; recs{end+1}=rec; %#ok<AGROW>
        fprintf('REPLAY %s s%02d: wn %.3f zeta %.3f off %.2f robust published=%d (in band %d) full=%d (in band %d) first=%g\n', ...
            level,n,e(3),e(4),rad2deg(e(6)),rec.published,rec.published_in_band,rec.full_updates,rec.full_in_band,rec.first_publish_t);
    end
end
R=[recs{:}]; lv=string({R.level});
lb=[R.low_speed_bend];
k2=nnz([R(lv=="K2" & lb).final_in_band]); k4=nnz([R(lv=="K4" & lb).final_in_band]);
noFalse=["K0","K1","K3"]; bad=struct();
for l=noFalse, q=R(lv==l); bad.(l)=sum([q.published]-[q.published_in_band]); end
fullOut=struct(); for l=["K0","K1","K2","K3","K4"], q=R(lv==l); fullOut.(l)=sum([q.full_updates]-[q.full_in_band]); end
summary=struct('fidelity_max_abs_difference',fidelity,'fidelity_passed',fidelity<=1e-9,'full_branch_out_of_band_reported',fullOut, ...
    'k2_final_in_band',k2,'k4_final_in_band',k4,'published_out_of_band',bad, ...
    'published_total',struct('K0',sum([R(lv=="K0").published]),'K1',sum([R(lv=="K1").published]),'K3',sum([R(lv=="K3").published])), ...
    'full_total',sum([R.full_updates]), ...
    'records',{recs},'conclusion_allowed',false);
summary.passed=summary.fidelity_passed && k2>=6 && k4>=6 && bad.K0==0 && bad.K1==0 && bad.K3==0;
fid=fopen(fullfile(out,'replay_summary.json'),'w'); fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true)); fclose(fid);
fprintf('REPLAY passed=%d fidelity=%.2g K2 %d/8 K4 %d/8 out-of-band K0 %d K1 %d K3 %d\n',summary.passed,fidelity,k2,k4,bad.K0,bad.K1,bad.K3);
end

function [pub,e,stats]=replay(cfg,r)
u=r.logs.applied.values(:,1); tu=r.logs.applied.t; ts=r.logs.sensor.t; sv=r.logs.sensor.values;
s=mhe_actuator_identify("init",cfg); pub=zeros(0,4); prev=0;
stats=struct('tried',0,'candidates',0,'nearBound',0,'pooled',0,'static',0,'candParams',zeros(0,4),'full',zeros(0,4));
e=mhe_actuator_identify("estimate",cfg,s);
for k=1:numel(ts)
    j=find(abs(tu-ts(k))<1e-9,1,'last'); assert(~isempty(j),'PFCS:Stage5H:Align','Applied log misses tick %g.',ts(k));
    if sv(k,1)>.5
        [s,e,info]=mhe_actuator_identify("step",cfg,s,prev,sv(k,8));
        if isfield(info,'branch') && info.branch=="full"
            if info.accepted, stats.full(end+1,:)=[s.params(1),s.params(2),rad2deg(s.params(3)),ts(k)]; end
        elseif isfield(info,'published')
            stats.tried=stats.tried+info.tried; stats.static=stats.static+info.static;
            if info.accepted
                stats.candidates=stats.candidates+1; stats.candParams(end+1,:)=[info.params(1),info.params(2),rad2deg(info.params(3)),ts(k)];
            end
            stats.nearBound=stats.nearBound+info.nearBound; stats.pooled=stats.pooled+info.pooled;
            if info.published, pub(end+1,:)=[s.params(1),s.params(2),rad2deg(s.params(3)),ts(k)]; end %#ok<AGROW>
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
