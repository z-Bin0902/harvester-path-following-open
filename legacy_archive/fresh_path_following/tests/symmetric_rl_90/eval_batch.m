function eval_batch(request)
% Independent locked-policy comparison at the original numerical settings.
job=jsondecode(fileread(request)); root=char(job.root); out=char(job.out);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','mpc_confirm_c1'),...
    fullfile(root,'tests','unified_four_algorithm_20261023'),fullfile(root,'tests','frozen_fusion_evidence'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
savejson(fullfile(pwd,'entered.json'),struct('entered',true));
for i=1:numel(job.cases)
    c=job.cases(i); id=string(c.id); arm=string(c.arm); templateArm=arm;
    if arm=="NEW", templateArm="RL"; end
    src=fullfile(root,'results','headland_90_20261127','runs',string(c.level)+"_"+c.side+"_"+templateArm,'run.mat');
    old=load(src,'d','decl'); d=old.d; decl=old.decl;
    assert(strcmp(decl.side,c.side) && strcmp(decl.arm,templateArm) && decl.force_n==0);
    assert(abs(decl.initial_errors.ey-c.ey_m)<1e-12 && abs(rad2deg(decl.initial_errors.ePsi)-c.heading_deg)<1e-9);
    if strcmp(c.track,'holdout')
        routeName="turn_left"; if strcmp(c.side,'R'), routeName="turn_right"; end
        route=reference_path_library(routeName,struct('radius',c.radius_m,'arcAngle',pi/2,'leadIn',c.lead_in,'leadOut',c.lead_out));
        decl.path_id=routeName+"_R555_A90_holdout"; decl.radius_m=c.radius_m;
        decl.lead_in_m=c.lead_in; decl.lead_out_m=c.lead_out;
        decl.speed_mps=c.speed_mps; decl.random_seed=c.seed;
        decl.requested_duration_s=route.totalLength/c.speed_mps+30;
        decl.forcing.time_s(end)=decl.requested_duration_s;
        if isfield(d.path,'characterizationId'), route.characterizationId=decl.path_id; end
        d.path=route; d.row.path_id=decl.path_id;d.row.speed_mps=c.speed_mps; d.row.random_seed=c.seed;
        d.row.path_total_length_m=route.totalLength;d.row.path_segment_count=route.nSegments;
        d.row.requested_duration_s=decl.requested_duration_s;
    end
    assert(c.seed==decl.random_seed && decl.radius_m==c.radius_m && c.speed_mps==decl.speed_mps);
    decl.id=id; decl.track=c.track;decl.arm=arm;
    if arm=="NEW",decl.policy_file=job.policy;end
    dir=fullfile(out,'runs',id);assert(~isfolder(dir));mkdir(dir);
    savejson(fullfile(dir,'declaration.json'),decl);
    plant=init_pfcs18_params();plant.plant.Calpha0=decl.rhoCalpha*plant.plant.Calpha0;
    variant=pfcs_mismatch_plant("constant_load_force_test",plant,0,0,decl.forcing);
    ticCase=tic;fprintf('START %s\n',id);
    if templateArm=="RL"
        data=load(decl.policy_file,'policy');policy=data.policy;label="RL";
        assert(~policy.UseExplorationPolicy && policy.cfg.Ts==.2);
        r=rl_td3_scenario_runner(d.path,decl.speed_mps,"variant",decl.sensor_profile_id,c.seed,decl.initial_errors,...
            decl.requested_duration_s,policy,struct(),decl.run_context,variant);
    else
        fixed_mpc_scenario_runner('reset');label="A";if arm=="MHE",label="D";end
        r=fixed_mpc_scenario_runner(d.path,decl.speed_mps,"variant",decl.sensor_profile_id,c.seed,...
            decl.initial_errors,struct(),decl.requested_duration_s,decl.run_context,decl.shadow,variant);
    end
    elapsed=toc(ticCase);save(fullfile(dir,'run.mat'),'r','d','decl','elapsed','-v7.3');
    s=struct('id',id,'arm',arm,'execution_status',r.execution_status,'analysis_status',"NO_TRAJECTORY",'path_completed',false);
    if isfield(r,'logs') && ~isempty(r.logs) && ~isempty(r.logs.truth.t)
        e=r.logs.environment;
        assert(all(e.values(:,3)==0) && all(e.values(:,6)==1) && r.meta.truth_isolation_wiring_verified);
        writetable(table(e.t(:),e.values(:,3),e.values(:,6),'VariableNames',{'t_s','lateral_force_n','height_m'}),fullfile(dir,'plant_input.csv'));
        s=unified_analyze(r,d,label,elapsed,1,dir,[]);
        s.verified_force_samples=numel(e.t);s.analysis_status="COMPLETED";s.execution_status=r.execution_status;
        s.truth_isolation_verified=logical(r.meta.truth_isolation_wiring_verified);s.termination=r.termination.logical_reason;
        s.initial_errors=decl.initial_errors;s.path_id=decl.path_id;s.arm=arm;s.id=id;
        if templateArm=="RL"
            ts=readtable(fullfile(dir,'series.csv'));n=height(ts);
            signals=r.logs.policy_trace.values(1:n,:); x=single(signals(:,1:12)');
            refl=-ones(12,1,'single');refl(3)=1;
            direct=double(extractdata(predict(policy.actor,dlarray(x,'CB'))))';
            mirror=double(extractdata(predict(policy.actor,dlarray(x.*refl,'CB'))))';
            s.replay_requested_deg=max(abs(3.2*(direct-signals(:,13))));
            cmd=max(-32,min(32,32*double(x(8,:))'+3.2*direct));
            s.replay_command_deg=max(abs(cmd-rad2deg(ts.delta_cmd_rad)));
            s.replay_odd_defect_deg=max(abs(3.2*(direct+mirror)));
            assert(max(s.replay_command_deg,s.replay_requested_deg)<1e-5);
            if arm=="NEW",assert(s.replay_odd_defect_deg<1e-5);end
        end
    end
    savejson(fullfile(dir,'summary.json'),s);fprintf('FINISH %s %s\n',id,s.execution_status);
end
end
function savejson(file,value)
fid=fopen(file+".tmp",'w','n','UTF-8');assert(fid>=0);clean=onCleanup(@()fclose(fid));
fprintf(fid,'%s\n',jsonencode(value,'PrettyPrint',true));clear clean
movefile(file+".tmp",file);
end
