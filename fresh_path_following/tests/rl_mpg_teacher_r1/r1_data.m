function r1_data(root,out)
%R1_DATA Steps 1-2 of docs/RL_MPG_TEACHER_R1_PROTOCOL.md (no simulation).
% 1 observation gate: on the 15 RL-U frozen-RL runs, the teacher-style reconstruction of the 12-d preview
%   observation must equal the online policy_trace observation (max |difference| <= 1e-6).
% 2 teacher data: frozen MPG (K0) unified records -> truth-free expert transitions, split TRAIN / HOLDOUT, and the
%   steering-equation residual of each teacher record (as in I1, Analysis only).
root=char(root); out=char(out); R=fullfile(root,'results');
addpath(root,fullfile(root,'src'));
if ~isfolder(out), mkdir(out); end
[c0,~,source]=fusion_shared_rl_scenario_runner('configuration'); cfg=c0.policy.cfg;
res=struct('frozen_actor_sha256',source.sha256(1),'conclusion_allowed',false);

% 1. observation gate
gate=struct([]);
for n=1:15
    z=load(fullfile(R,'rl_unified_compare_20261027','matrix',sprintf('rl_s%02d',n),'run.mat'),'r'); r=z.r;
    online=rl_td3_preview_transitions(r,cfg,false);
    rebuilt=rl_td3_preview_transitions(r,cfg,true);
    m=min(size(online.obs,2),size(rebuilt.obs,2));
    gate=[gate struct('scene',n,'online_transitions',size(online.obs,2),'rebuilt_transitions',size(rebuilt.obs,2), ...
        'obs_max_abs_difference',double(max(abs(online.obs(:,1:m)-rebuilt.obs(:,1:m)),[],'all')), ...
        'next_max_abs_difference',double(max(abs(online.next(:,1:m)-rebuilt.next(:,1:m)),[],'all')), ...
        'reward_max_abs_difference',double(max(abs(online.reward(1:m)-rebuilt.reward(1:m)))))]; %#ok<AGROW>
end
res.observation_gate=struct('runs',gate,'obs_max',max([gate.obs_max_abs_difference]), ...
    'passed',max([gate.obs_max_abs_difference])<=1e-6 && max([gate.next_max_abs_difference])<=1e-6);
fprintf('OBS_GATE max=%.3g passed=%d\n',res.observation_gate.obs_max,res.observation_gate.passed);
if ~res.observation_gate.passed
    writeRes(out,res); return;
end

% 2. teacher data
P=init_pfcs18_params(); p=P.plant; holdout=[4 9 14];
train=emptySet(); hold=emptySet(); rows=struct([]);
for n=1:15
    if mod(n,3)==0
        f=fullfile(R,'mhe_actuator_stage5h_20261026','matrix',sprintf('mp5h_k0_s%02d',n),'run.mat'); src="stage5h_mp5h_k0";
    else
        f=fullfile(R,'mpc_weight_schedule_s1_20261027','sweep',sprintf('c2_k0_s%02d',n),'run.mat'); src="s1_c2_k0";
    end
    z=load(f,'r'); r=z.r;
    [d,audit]=rl_td3_preview_transitions(r,cfg,true);
    stall=steeringResidual(r,p);
    rows=[rows struct('scene',n,'source',src,'speed_mps',r.config.vx_ref_mps,'transitions',size(d.obs,2), ...
        'role',string(ifelse(ismember(n,holdout),"HOLDOUT","TRAIN")),'action_abs_max',double(max(abs(d.action))), ...
        'feedback_error',audit.observation_feedback_error,'steering_excursions',stall.excursions, ...
        'steering_resid_max_degps2',stall.resid_max)]; %#ok<AGROW>
    d.scene=repmat(n,1,size(d.obs,2));
    if ismember(n,holdout), hold=appendSet(hold,d); else, train=appendSet(train,d); end
end
expertTrain=train; expertHoldout=hold; %#ok<NASGU>
save(fullfile(out,'teacher_data.mat'),'expertTrain','expertHoldout','cfg','-v7.3');
writetable(struct2table(rows),fullfile(out,'teacher_records.csv'));
res.teacher=struct('records',rows,'train_samples',size(train.obs,2),'holdout_samples',size(hold.obs,2), ...
    'passed',true);
writeRes(out,res);
fprintf('DATA_FINISH train=%d holdout=%d\n',size(train.obs,2),size(hold.obs,2));
end

function s=emptySet()
s=struct('obs',zeros(12,0,'single'),'action',zeros(1,0,'single'),'next',zeros(12,0,'single'), ...
    'reward',zeros(1,0,'single'),'done',false(1,0),'applied',zeros(1,0,'single'),'expert',false(1,0),'scene',zeros(1,0));
end

function s=appendSet(s,d)
for f=string(fieldnames(s)).', s.(f)=[s.(f) d.(f)]; end
end

function v=ifelse(c,a,b)
if c, v=a; else, v=b; end
end

function s=steeringResidual(r,p)
[t,iu]=unique(r.logs.truth.t,'last'); v=r.logs.truth.values(iu,:);
d=v(:,7); dd=v(:,8); zh=v(:,34); dt=diff(t); a=@(x)(x(1:end-1)+x(2:end))/2;
acc=p.steerWn^2*(a(zh)-a(d))-2*p.steerZeta*p.steerWn*a(dd); ad=a(dd); tol=p.projectionTolerance;
acc(ad>=p.deltaRateMax-tol & acc>0)=0; acc(ad<=-p.deltaRateMax+tol & acc<0)=0;
res=rad2deg(diff(dd)./max(dt,eps)-acc); res(dt<=0)=0;
big=abs(res)>50; st=find(big & ~[false; big(1:end-1)]); en=find(big & ~[big(2:end); false]);
dur=t(en+1)-t(st);
s=struct('excursions',sum(dur>=0.005),'resid_max',max([0; abs(res)]));
end

function writeRes(out,res)
fid=fopen(fullfile(out,'data.json'),'w'); fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);
end
