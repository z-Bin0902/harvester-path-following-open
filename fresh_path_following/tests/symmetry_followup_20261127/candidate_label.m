function candidate_label(root)
% Query the deployed Fixed-MPC core on logged causal student and expert histories.
% Output only. Do not connect teacher commands to the Plant.
root=char(root); addpath(root,fullfile(root,'src'));
fprintf('FG_LABEL_ENTER\n');
entry=fullfile(pwd,'matlab_entered.json');
if ~isfile(entry)
    fid=fopen(entry,'w'); assert(fid>=0); fprintf(fid,'{"entered":true}\n'); fclose(fid);
end
src=fullfile(root,'results','force_switch_20261127','runs');
out=fullfile(root,'results','symmetry_followup_20261127','candidate_labels');
if ~isfolder(out), mkdir(out); end
d=jsondecode(fileread(fullfile(src,'s02_off_0_FG','declaration.json')));
raw=init_pfcs18_params(); raw.plant.Calpha0=raw.plant.Calpha0*d.rhoCalpha;
[nom,~]=fixed_mpc_initial_parameter_snapshot(raw);
cfg=controller_config(); w=d.run_context.weights;
for name=string(fieldnames(w))', cfg.(name)=w.(name); end
cfg.captureQpSnapshots=false; cfg.actuatorModel="second";
q=d.shadow.mpc_actuator_parameters;
nom.actuator=struct('wn',q.wn,'zeta',q.zeta,'offset',deg2rad(q.offset_deg),'rate',cfg.rateMax);
cfg.referenceModel="steady_state_blend"; cfg.referenceBlendSpeeds=[.8 2];
sensorCfg=sensor_config("SENS-IDEAL-SYNC");
frozen=load(fullfile(root,'results','rl_bc_coverage_r4_20261112','bc_M_s04','bc_policy.mat'),'policy');
rl=frozen.policy.cfg;
started=tic;
scenes=[2 2 6 6 2 6 10 14];
conds=["off_0","straight_-1000","off_0","straight_-1000","straight_1000","straight_1000","off_0","off_0"];
for j=1:numel(scenes)
    n=scenes(j); cond=conds(j);
        for arm=["FG","RL"]
            id=sprintf('s%02d_%s_%s',n,cond,arm);
            dst=fullfile(out,[id '.csv']);
            if isfile(dst), continue; end
            if n<=6
                f=fullfile(src,id,'run.mat');
            elseif arm=="FG"
                f=fullfile(root,'results','mpc_confirm_c1_20261028','matrix',sprintf('fg_k0_s%02d',n),'run.mat');
            else
                f=fullfile(root,'results','rl_bc_coverage_r4_20261112','roll_M_s04',sprintf('c1_s%02d',n),'run.mat');
            end
            z=load(f,'r'); r=z.r;
            fprintf('FG_LABEL_QUERY %s\n',id);
            [t,idx]=unique(r.logs.controller.t(:),'last');
            keep=t<r.termination.logical_time_s-1e-8; t=t(keep); idx=idx(keep);
            meas=align(r.logs.sensor,t); applied=align(r.logs.applied,t);
            if arm=="RL", trace=align(r.logs.policy_trace,t); end
            mem=[]; state=[]; obsState=[]; prevU=0; prevD=meas(1,8); validPrev=false;
            values=zeros(numel(t),16);
            for k=1:numel(t)
                u=meas(k,:)'; assert(u(1)>.5);
                m=struct('enable',true,'Xc',u(2),'Yc',u(3),'psi',u(4),'vx',u(5),'vy',u(6),'r',u(7), ...
                    'deltaCal',u(8),'VX',u(9),'VY',u(10));
                fb=controller_preprocess(m,prevD,sensorCfg,cfg);
                [ref,state]=reference_error(r.path,[fb.Xc,fb.Yc,fb.psi],fb.vx,state,r.refCfg);
                assert(ref.refValid>.5);
                prev=reference_preview(r.path,ref.sStar,fb.vx,cfg.Np,r.refCfg);
                fb.e_y=ref.ey; fb.e_psi=ref.ePsi; fb.kappaPrev=prev.kappa; fb.enable=true;
                if ~isempty(mem), mem.lastU=prevU; end
                [proposal,stats,mem]=controller_core_step(fb,nom.modelGain,mem,nom,cfg);
                assert(stats.exitflag>0 && ~mem.fault,'FG query failed at t=%g for %s',t(k),id);
                [obs,~,obsState,ok]=rl_td3_preview_observation(u,r.path,obsState,r.refCfg,rl,prevU,prevD,validPrev);
                assert(ok && abs(ref.ey-r.logs.controller.values(idx(k),1))<1e-7);
                if arm=="RL"
                    assert(max(abs(obs(:)-trace(k,1:12)'))<1e-6,'Student observation mismatch');
                end
                label=(proposal-prevU)/rl.action_step_rad;
                assert(abs(label)<=1+2e-6);
                values(k,:)=[t(k),obs(:)',label,applied(k),proposal];
                prevU=applied(k); prevD=u(8); validPrev=ok;
            end
            err=max(abs(values(:,15)-values(:,16)));
            if arm=="FG"
                assert(err<1e-6,'Self-replay disagreed with %s, max %g rad',id,err);
            end
            cols=["t_s","obs"+(1:12),"teacher_increment","applied_rad","teacher_request_rad"];
            tab=array2table(values,'VariableNames',cellstr(cols));
            tmp=fullfile(out,[id '.partial.csv']); writetable(tab,tmp); movefile(tmp,dst);
            fprintf('FG_LABEL %s rows=%d max_difference_rad=%g\n',id,height(tab),err);
            if toc(started)>41, fprintf('FG_LABEL_SOFT_STOP\n'); return; end
        end
end
end
function v=align(log,t)
[source,idx]=unique(double(log.t(:)),'last');
v=interp1(source,double(log.values(idx,:)),t,'previous','extrap');
end
