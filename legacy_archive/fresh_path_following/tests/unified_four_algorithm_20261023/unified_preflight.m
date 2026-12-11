function report=unified_preflight(root,out,subdir)
%UNIFIED_PREFLIGHT Zero-Plant checks before any unified-test trajectory.
% Resolution, scenes and condition definitions, fusion/Actor configuration,
% original fusion interface tests and 80-tick runtime replay (as in the
% 2026-10-21 frozen-fusion preflight), MHE runtime packing with the D
% options, and an analysis self-test on sealed records of every arm type.
root=char(root); out=char(out); here=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'src'),fullfile(root,'tests','frozen_fusion_evidence'),here);
if nargin<3, subdir='preflight'; end
pdir=fullfile(out,char(subdir)); if ~isfolder(pdir), mkdir(pdir); end
checks={}; failure=""; passed=false;
try
    for name=["fixed_mpc_scenario_runner","rl_td3_scenario_runner","fusion_shared_rl_scenario_runner", ...
            "mhe_joint_runtime","mhe_joint_sfun","restored_shared_rl_baseline_analysis","pfcs_metrics", ...
            "pfcs_performance_series","fusion_shared_rl_runtime"]
        assert(strcmp(which(char(name)),fullfile(root,'src',char(name)+".m")),'Resolution: %s',name);
    end
    assert(strcmp(which('frozen_evidence_scenario'),fullfile(root,'tests','frozen_fusion_evidence','frozen_evidence_scenario.m')));
    checks{end+1}=struct('name',"production_and_frozen_test_functions_resolve",'passed',true);

    S=unified_scenes(root); rows=strings(15,1); lengths=zeros(15,1); durations=zeros(15,1);
    for n=1:15
        d=S.scenes{n}; v=reference_path_validate(d.path,reference_config());
        assert(v.pass,'Path validation failed for scene %d.',n);
        rows(n)=string(d.row.path_id)+"@"+string(d.row.speed_mps);
        lengths(n)=d.path.totalLength; durations(n)=d.row.requested_duration_s;
        assert(durations(n)<=600 && d.row.load_id=="empty" && d.row.rho_calpha==1.1 && ...
            d.row.initial_ey_m==.4 && d.row.initial_epsi_rad==0 && d.row.random_seed==2026082501);
    end
    q=load(fullfile(root,'results','mhe_input_curvature_repair_20261023','case_01','predeclared.mat'),'declaration');
    sb=S.scenes{13}.path; if isfield(sb,'characterizationId'), sb=rmfield(sb,'characterizationId'); end
    old=q.declaration.path; if isfield(old,'characterizationId'), old=rmfield(old,'characterizationId'); end
    assert(isequaln(sb,old),'S-bend differs from the 2026-10-23 package.');
    checks{end+1}=struct('name',"fifteen_scenes_validate_and_sbend_matches_previous_package",'passed',true, ...
        'detail',struct('scenes',rows,'total_length_m',lengths,'requested_duration_s',durations));

    for n=1:12
        a=S.scenes{n}.row;
        rebuilt=unified_disturbed_variant(S.nominal_pfcs,a.speed_mps,a.requested_duration_s);
        assert(isequaln(rebuilt,S.declarations{4}.variants{n}),'Disturbed rule differs at sealed scene %d.',n);
    end
    for k=2:3
        for n=1:15
            [~,~,forcing]=pfcs_mismatch_plant_bind(S.variants{k,n},S.scenes{n}.row.requested_duration_s);
            assert(all(isfinite(forcing.lateral_force_data(:))));
        end
    end
    checks{end+1}=struct('name',"disturbed_rule_reproduces_twelve_sealed_variants_and_all_variants_bind",'passed',true);

    [c,~,source]=fusion_shared_rl_scenario_runner('configuration');
    for n=1:15
        fusion_shared_rl_scenario_runner('matrix_configuration',S.scenes{n},'FUSION',820);
        fusion_shared_rl_scenario_runner('matrix_configuration',S.scenes{n},'MPC_ONLY_ABLATION',820);
    end
    w=load(fullfile(root,'results','fixed_mpc_path_speed_matrix','gentle_20260911_144754_812','report.mat'),'report');
    assert(isequaln(orderfields(S.weights),orderfields(w.report.declaration.weights)),'Weights are not gentle_tracking.');
    p=init_pfcs18_params(); p.plant.Calpha0=1.1*p.plant.Calpha0;
    nom=anmpc_nominal_model(p); ac=anmpc_config(); names=fieldnames(S.weights);
    for j=1:numel(names), ac.(names{j})=S.weights.(names{j}); end
    standalone=mhe_joint_config(nom,ac,sensor_config("SENS-IDEAL-SYNC"));
    differences=configDifferences(c.mhe,standalone);
    checks{end+1}=struct('name',"fusion_and_actor_configuration_and_weights",'passed',true, ...
        'detail',struct('actor_sha256',source.sha256(1),'fusion_mhe_vs_standalone_matrix_mhe_differences',differences));

    suite=matlab.unittest.TestSuite.fromFile(fullfile(root,'tests','fusionSharedRlInterfaceTest.m'));
    result=run(suite); assert(all([result.Passed]),'Original fusion interface tests failed.');
    oldDir=fullfile(root,'results','restored_shared_rl_baseline','check_20261020_063423_456');
    maximum=0;
    for n=[1,12]
        [cm,~,~]=fusion_shared_rl_scenario_runner('matrix_configuration',S.scenes{n},'FUSION',820);
        cm.feedback_mode="FULL"; z=load(fullfile(oldDir,sprintf('raw_%02d_3.mat',n)),'raw'); rr=z.raw;
        m1=fusion_shared_rl_runtime('init',cm); m2=frozen_evidence_runtime('init',cm);
        for kk=1:min(80,numel(rr.logs.sensor.t))
            t=rr.logs.sensor.t(kk); sv=rr.logs.sensor.values(kk,:).'; e=rr.logs.mhe_estimate.values(kk,:).';
            [m1,u1,~,f1]=fusion_shared_rl_runtime('step',cm,m1,t,sv,e);
            [m2,u2,~,f2]=frozen_evidence_runtime('step',cm,m2,t,sv,e);
            maximum=max([maximum,abs(u1-u2),max(abs(f1-f2),[],'omitnan')]);
        end
    end
    assert(maximum<=1e-9,'Frozen evidence runtime differs from production fusion runtime.');
    checks{end+1}=struct('name',"fusion_interface_tests_and_80_tick_runtime_replay",'passed',true, ...
        'detail',struct('tests',numel(result),'replay_max_difference',maximum));

    cfgD=c.mhe; cfgD.inputReconstruction="linear_measured"; cfgD.curvatureReconstruction="path_station";
    m0=mhe_joint_runtime("init",c.mhe); v0=mhe_joint_runtime("pack",c.mhe,m0);
    mD=mhe_joint_runtime("init",cfgD); vD=mhe_joint_runtime("pack",cfgD,mD);
    assert(isequaln(mhe_joint_runtime("unpack",cfgD,vD),mD) && numel(vD)>numel(v0));
    checks{end+1}=struct('name',"fusion_mhe_runtime_packs_with_D_options",'passed',true, ...
        'detail',struct('legacy_pack',numel(v0),'d_pack',numel(vD)));

    selftest=struct();
    protocol=restored_shared_rl_baseline_protocol();
    z=load(fullfile(root,'results','frozen_fusion_mhe_evidence_20261021','matrix','raw_1_01_1.mat'),'r');
    selftest.A=runSelf(pdir,"A",z.r,S.scenes{1},1,[]);
    z=load(fullfile(oldDir,'raw_01_1.mat'),'run');
    proof=restored_shared_rl_baseline_analysis('replay',z.run,c.policy,protocol);
    selftest.RL=runSelf(pdir,"RL",z.run,S.scenes{1},1,[]); selftest.RL.replay_passed=proof.passed;
    z=load(fullfile(root,'results','frozen_fusion_mhe_evidence_20261021','matrix','raw_2_01_6.mat'),'r');
    proof=restored_shared_rl_baseline_analysis('replay',z.r,c.policy,protocol);
    selftest.FUSION=runSelf(pdir,"FUSION",z.r,S.scenes{1},3,z.r.fusion_configuration.mhe);
    selftest.FUSION.replay_passed=proof.passed;
    z=load(fullfile(root,'results','mhe_input_curvature_repair_20261023','case_01','run.mat'),'run');
    dd=S.scenes{13}; dd.path=z.run.path;
    selftest.D=runSelf(pdir,"D",z.run,dd,1,[]);
    checks{end+1}=struct('name',"analysis_self_test_on_sealed_records_no_plant",'passed',true,'detail',selftest);
    passed=true;
catch ME
    failure=string(getReport(ME,'extended','hyperlinks','off'));
end
report=struct('passed',passed,'optimization_calls',0,'vehicle_trajectories',0, ...
    'checks',{checks},'failure',failure,'conclusion_allowed',false);
fid=fopen(fullfile(pdir,'summary.json'),'w'); assert(fid>=0); cleanup=onCleanup(@()fclose(fid));
fprintf(fid,'%s\n',jsonencode(report,PrettyPrint=true));
fprintf('PREFLIGHT passed=%d\n',passed);
if ~passed, fprintf(2,'%s\n',failure); end
end

function s=runSelf(pdir,arm,r,d,conditionIndex,mheCfg)
target=char(fullfile(pdir,"selftest_"+arm)); if ~isfolder(target), mkdir(target); end
summary=unified_analyze(r,d,arm,NaN,conditionIndex,target,mheCfg);
s=struct('full_rmse_m',summary.full_rmse_m,'outcome',summary.outcome, ...
    'p95',summary.extra.ey_p95_abs_m,'mhe_enabled',summary.mhe.enabled);
end

function out=configDifferences(a,b)
names=union(fieldnames(a),fieldnames(b)); out=strings(0,1);
for j=1:numel(names)
    f=names{j};
    if ~isfield(a,f), out(end+1)="only_standalone:"+f; %#ok<AGROW>
    elseif ~isfield(b,f), out(end+1)="only_fusion:"+f; %#ok<AGROW>
    elseif ~isequaln(a.(f),b.(f)), out(end+1)="value_differs:"+f; %#ok<AGROW>
    end
end
end
