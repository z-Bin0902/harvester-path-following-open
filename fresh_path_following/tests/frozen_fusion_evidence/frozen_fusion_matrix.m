function report=frozen_fusion_matrix(action,root)
% Frozen contribution experiment; all new Plant attempts counted, no retries.
base=fullfile(root,'results','frozen_fusion_mhe_evidence_20261021');z=load(fullfile(base,'prepared.mat'));
old=fullfile(root,'results','restored_shared_rl_baseline','check_20261020_063423_456');
if string(action)=="preflight"
    suite=matlab.unittest.TestSuite.fromFile(fullfile(root,'tests','fusionSharedRlInterfaceTest.m'));
    tests=run(suite);assert(all([tests.Passed]));maximum=0;
    for n=[1,12]
        d=z.scenes{n};[c,~,~]=fusion_shared_rl_scenario_runner('matrix_configuration',d,'FUSION',900);
        c.feedback_mode="FULL";q=load(fullfile(old,sprintf('raw_%02d_3.mat',n)),'raw');r=q.raw;
        m1=fusion_shared_rl_runtime('init',c);m2=frozen_evidence_runtime('init',c);
        for k=1:min(80,numel(r.logs.sensor.t))
            t=r.logs.sensor.t(k);s=r.logs.sensor.values(k,:).';e=r.logs.mhe_estimate.values(k,:).';
            [m1,u1,~,f1]=fusion_shared_rl_runtime('step',c,m1,t,s,e);
            [m2,u2,~,f2]=frozen_evidence_runtime('step',c,m2,t,s,e);
            maximum=max([maximum,abs(u1-u2),max(abs(f1-f2),[],'omitnan')]);
            assert(maximum<1e-9,'Full branch changed.');
        end
        for mode=["STATE_ONLY","PARAMETER_ONLY"]
            c.feedback_mode=mode;c.control_variant="MPC_ONLY_ABLATION";m=frozen_evidence_runtime('init',c);
            for k=1:15
                s=r.logs.sensor.values(k,:).';e=r.logs.mhe_estimate.values(k,:).';t=r.logs.sensor.t(k);
                [m,~,~,f]=frozen_evidence_runtime('step',c,m,t,s,e);sc=fusion_shared_rl_output_schema();
                assert(f(sc.index.alpha_used)==0);
                if mode=="STATE_ONLY",assert(max(abs(f(sc.theta)-c.nom.modelGain(:)))<1e-10);end
                if mode=="PARAMETER_ONLY" && s(1)>.5
                    expected=[f(1)*0;0;s(6)+c.mhe.velocityLever*s(7);s(7)];
                    assert(max(abs(f(sc.xi(3:4))-expected(3:4)))<1e-10);
                end
            end
        end
    end
    report=struct('passed',true,'original_interface_tests',numel(tests), ...
        'full_runtime_replay_ticks',160,'full_runtime_max_difference',maximum,'conclusion_allowed',false);
    jsonfile(fullfile(base,'matrix_preflight.json'),report);return
end
assert(string(action)=="run");p=jsondecode(fileread(fullfile(base,'matrix_preflight.json')));assert(p.passed);
out=fullfile(base,'matrix');if ~isfolder(out),mkdir(out);end
clock=tic;startedUnix=posixtime(datetime('now','TimeZone','UTC'));elapsedOffset=0;
if isfile(fullfile(out,'started.json'))
    oldReport=jsondecode(fileread(fullfile(out,'report.json')));
    assert(oldReport.new_attempts==0 && oldReport.rows==0 && contains(string(oldReport.failure),'r.config.seed'), ...
        'No recovery after a consumed trajectory.');
    assert(~isfile(fullfile(out,'prelaunch_resume_used.json')));
    window=jsondecode(fileread(fullfile(out,'started.json')));elapsedOffset=startedUnix-window.start_unix;
    jsonfile(fullfile(out,'prelaunch_resume_used.json'),struct('reason',"Read old RL random_seed field; no Plant attempt consumed", ...
        'same_deadline_unix',window.deadline_unix,'elapsed_seconds',elapsedOffset));
else
    jsonfile(fullfile(out,'started.json'),struct('start_unix',startedUnix,'deadline_unix',startedUnix+21600,'max_new_attempts',144));
end
names=["FIXED_MPC","MHE_STATE_ONLY","MHE_PARAMETER_ONLY","MHE_MPC","ORIGINAL_RL","MHE_RL_FUSION"];
conditionNames=["baseline","disturbed"];
rows=table();curves=cell(2,12,6);proofs=cell(2,12,6);attempts=0;reused=0;actual=0;failure="";budgetStop=false;
policy=z.c.policy;actorBefore=policy.actor.Learnables;policyProtocol=restored_shared_rl_baseline_protocol();
try
    for condition=1:2
        for n=1:12
            d=z.scenes{n};a=d.row;original=[];
            for arm=[5,1,2,3,4,6]
                remaining=21600-elapsedOffset-toc(clock)-300;
                if remaining<30 || attempts>=144,budgetStop=true;break;end
                wallLimit=min(900,remaining);[c,v,~]=fusion_shared_rl_scenario_runner('matrix_configuration',d,'MPC_ONLY_ABLATION',wallLimit);
                c.feedback_mode="FULL";if arm==2,c.feedback_mode="STATE_ONLY";elseif arm==3,c.feedback_mode="PARAMETER_ONLY";end
                if arm==6,c.control_variant="FUSION";end
                variant=[];
                if condition==2
                    variant=z.declarations{4}.variants{n};[plant,np,forcing]=pfcs_mismatch_plant_bind(variant,a.requested_duration_s);
                    nom=fusion_mpc_nominal_model(np);assert(max(abs(nom.modelGain-c.nom.modelGain))<1e-10);
                    props=pfcs_mass_properties(plant.massModel,0);q=reference_path_eval(c.path,2);lever=c.reference.controlPointX-props.lr;
                    x=v.plant.x0;x(1)=q.X-.4*sin(q.psi)-lever*cos(q.psi);x(2)=q.Y+.4*cos(q.psi)-lever*sin(q.psi);plant.x0=x;
                    v.plant=plant;v.environment_data=[forcing.lateral_force_data(:,1), ...
                        repmat([v.vxRef,0,0,0,0,forcing.height_m,v.muX,v.muY],size(forcing.lateral_force_data,1),1)];
                    v.environment_data(:,4)=forcing.lateral_force_data(:,2);
                end
                source="";r=[];raw=[];elapsed=0;
                if condition==1 && ismember(arm,[4,5,6])
                    oldArm=1;if arm==4,oldArm=4;elseif arm==6,oldArm=3;end
                    source=fullfile(old,sprintf('raw_%02d_%d.mat',n,oldArm));
                    if n==12 && arm==4,source=fullfile(fileparts(old),'check_20261020_071200_270','raw_12_4.mat');end
                    verifySealed(source);q=load(source);
                    if arm==5,r=q.run;
                    else
                        raw=q.raw;expected=rmfield(c,{'policy','feedback_mode'});
                        assert(isequaln(raw.configuration,expected) && isequaln(raw.scenario.plant,v.plant));
                        r=restored_shared_rl_baseline_analysis('bridge',raw,original);
                    end
                    assert(isequaln(r.path,d.path) && r.config.random_seed==a.random_seed && r.config.vx_ref_mps==a.speed_mps);
                    reused=reused+1;
                elseif condition==2 && arm==1 && fixedSourcesMatch(z.declarations{4}.protected_sources,root)
                    source=fullfile(root,z.paths(4),sprintf('raw_%02d_1.mat',n));verifySealed(source);q=load(source,'run');r=q.run;reused=reused+1;
                    assert(isequaln(r.path,d.path) && r.config.vx_ref_mps==a.speed_mps && r.meta.truth_isolation_wiring_verified);
                else
                    attempts=attempts+1;attempt=struct('number',attempts,'condition',condition,'scenario',n,'arm',names(arm), ...
                        'wall_limit_s',wallLimit,'start_unix',posixtime(datetime('now','TimeZone','UTC')));
                    jsonfile(fullfile(out,sprintf('attempt_%03d.json',attempts)),attempt);
                    configuration=rmfield(c,'policy');save(fullfile(out,sprintf('configuration_%d_%02d_%d.mat',condition,n,arm)),'configuration','v','variant','-v7.3');
                    fprintf('MATRIX START new=%d/144 condition=%d case=%d arm=%s\n',attempts,condition,n,names(arm));
                    watch=tic;ownedBefore=find_system('type','block_diagram');
                    watchdog=timer('ExecutionMode','singleShot','StartDelay',wallLimit,'TimerFcn',@(~,~)stopNewModels(ownedBefore));
                    start(watchdog);guard=onCleanup(@()closeTimer(watchdog));
                    if arm==5
                        ctx=struct('plant_solver',"ode15s",'wall_clock_limit_s',wallLimit,'controller_interface',"ORIGINAL", ...
                            'model_file',string(fullfile(out,sprintf('evidence_rl_%d_%02d.slx',condition,n))), ...
                            'study_purpose',"FROZEN_ACTOR_CONTRIBUTION_ABLATION",'training_exploration',false);
                        loadId="empty";override=struct('rhoCalpha',1.1);if condition==2,loadId="variant";override=struct();end
                        r=rl_td3_scenario_runner(d.path,a.speed_mps,loadId,a.sensor_profile_id,a.random_seed, ...
                            struct('s',2,'ey',.4,'ePsi',0),a.requested_duration_s,policy,override,ctx,variant);
                    elseif arm==1
                        fixed_mpc_scenario_runner('reset');
                        ctx=struct('tuning_set_id',"FROZEN_CONTRIBUTION_DIAGNOSIS",'candidate_id',"gentle_tracking", ...
                            'phase',"NOMINAL_CANDIDATE",'weights',z.declarations{2}.weights);
                        loadId="empty";override=struct('rhoCalpha',1.1);if condition==2,loadId="variant";override=struct();end
                        r=fixed_mpc_scenario_runner(d.path,a.speed_mps,loadId,a.sensor_profile_id,a.random_seed, ...
                            struct('s',2,'ey',.4,'ePsi',0),override,a.requested_duration_s,ctx,[],variant);
                        fixed_mpc_scenario_runner('reset');
                    else
                        raw=frozen_evidence_scenario(c,v,fullfile(out,sprintf('evidence_%d_%02d_%d.slx',condition,n,arm)));
                        r=restored_shared_rl_baseline_analysis('bridge',raw,original);
                    end
                    elapsed=toc(watch);clear guard;
                    save(fullfile(out,sprintf('raw_%d_%02d_%d.mat',condition,n,arm)),'r','raw','elapsed','-v7.3');
                    assert(elapsed<wallLimit && ~isempty(r.logs.truth.t),'Runtime failure or single trajectory budget reached.');
                    actual=actual+r.termination.simulation_final_time_s;
                end
                if arm==5,original=r;end
                assert(r.meta.truth_isolation_wiring_verified && max(abs(r.logs.truth.values(1,:)-original.logs.truth.values(1,:)))<1e-9);
                assert(max(abs(r.logs.sensor.values(1,:)-original.logs.sensor.values(1,:)))<1e-9);
                proof=struct('truth_isolation',true,'initial_values_match',true,'source',source);
                if strlength(source)>0,proof.source_sha256=filehash(source);end
                if arm~=1,proof.actor=restored_shared_rl_baseline_analysis('replay',r,policy,policyProtocol);end
                [row,metrics,series]=restored_shared_rl_baseline_analysis('metrics',r,d,names(arm),elapsed);
                row.condition=conditionNames(condition);
                row.reused=strlength(source)>0;row.source_file=source;
                if condition==2
                    t=series.controller.t_s;mask=t*a.speed_mps>=45 & t*a.speed_mps<=55;
                    row.post_disturbance_rmse_m=sqrt(mean(series.controller.ey_truth_m(mask).^2));
                else,row.post_disturbance_rmse_m=NaN;end
                rows=[rows;row];curves{condition,n,arm}=series;proofs{condition,n,arm}=proof; %#ok<AGROW>
                save(fullfile(out,sprintf('analysis_%d_%02d_%d.mat',condition,n,arm)),'row','metrics','series','proof','-v7');
                writetable(rows,fullfile(out,'tracking_metrics.csv'));
                fprintf('MATRIX DONE rows=%d/144 new=%d reused=%d condition=%d case=%d arm=%s success=%d rmse=%.9f\n', ...
                    height(rows),attempts,reused,condition,n,names(arm),row.operational_pass,row.full_rmse_m);
                assert(isequaln(policy.actor.Learnables,actorBefore),'Actor mutated.');
            end
            if budgetStop,break;end
        end
        if budgetStop,break;end
    end
catch err
    failure=string(getReport(err,'extended','hyperlinks','off'));fprintf(2,'%s\n',failure);
end
report=struct('rows',height(rows),'new_attempts',attempts,'reused',reused,'new_actual_plant_seconds',actual, ...
    'wall_seconds',elapsedOffset+toc(clock),'max_wall_seconds',21600,'max_new_attempts',144,'failure',failure,'budget_stop',budgetStop, ...
    'training_updates',0,'critic_updates',0,'conclusion_allowed',false,'complete',height(rows)==144 && strlength(failure)==0);
save(fullfile(out,'report.mat'),'report','rows','curves','proofs','-v7.3');jsonfile(fullfile(out,'report.json'),report);
end

function yes=fixedSourcesMatch(s,root)
mask=startsWith(string(s.path),'src/') & ~contains(string(s.path),'rl_td3');s=s(mask,:);yes=~isempty(s);
for j=1:height(s),if filehash(fullfile(root,s.path(j)))~=string(s.sha256(j)),yes=false;return;end,end
end
function verifySealed(file)
p=fileparts(file);q=load(fullfile(p,'run_lifecycle.mat'),'run_lifecycle');s=q.run_lifecycle;
assert(s.state=="SEALED");[~,n,e]=fileparts(file);index=find(string({s.manifest.relative_path})==string(n)+e);assert(isscalar(index));
assert(filehash(file)==string(s.manifest(index).sha256),'Source seal mismatch.');
end
function stopNewModels(before)
nowModels=find_system('type','block_diagram');
for j=1:numel(nowModels)
    if ~ismember(nowModels{j},before) && ~strcmp(get_param(nowModels{j},'SimulationStatus'),'stopped')
        set_param(nowModels{j},'SimulationCommand','stop');
    end
end
end
function closeTimer(t)
if isvalid(t),stop(t);delete(t);end
end
function jsonfile(p,s)
fid=fopen(p,'w');assert(fid>=0);g=onCleanup(@()fclose(fid));fprintf(fid,'%s\n',jsonencode(s,PrettyPrint=true));
end
function h=filehash(p)
fid=fopen(p,'rb');assert(fid>=0);g=onCleanup(@()fclose(fid));d=java.security.MessageDigest.getInstance('SHA-256');
while ~feof(fid),b=fread(fid,1048576,'*uint8');d.update(typecast(b,'int8'));end
h=lower(string(reshape(dec2hex(typecast(d.digest(),'uint8'),2).',1,[])));
end
