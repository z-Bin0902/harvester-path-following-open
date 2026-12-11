function run_large_mirror(specFile)
% Frozen controllers, matched 60-degree geometry, mirrored initial poses, zero force.
job=jsondecode(fileread(specFile)); root=char(job.root); out=char(job.out);
assert(startsWith(string(pwd)+filesep,string(out)+filesep),'Job directory is outside the study.');
writeJson(fullfile(pwd,'matlab_entered.json'),struct('entered',true,'utc',utc()));
addpath(root,fullfile(root,'src'),fullfile(root,'tests','mpc_confirm_c1'), ...
    fullfile(root,'tests','unified_four_algorithm_20261023'),fullfile(root,'tests','frozen_fusion_evidence'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'), ...
    'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
C=c1_scenes(root);
policyFile=fullfile(root,'results','rl_bc_coverage_r4_20261112','bc_M_s04','bc_policy.mat');
z=load(policyFile,'policy'); policy=z.policy;
assert(~policy.UseExplorationPolicy && policy.cfg.Ts==0.2);
for k=1:numel(job.cases)
    if iscell(job.cases), c=job.cases{k}; else, c=job.cases(k); end
    runCase(c,C,policy,policyFile,root,out);
end
end

function runCase(c,C,policy,policyFile,root,out)
arm=string(c.arm); n=double(c.scene); id=string(c.id);
assert(ismember(arm,["RL","FG","MHE"]) && n==6);
assert(strlength(id)>0 && ~contains(id,filesep) && id~="." && id~="..");
folder=fullfile(out,'runs',char(id));
if ~isfolder(folder), mkdir(folder); end
dst=fullfile(folder,'summary.json'); startFile=fullfile(folder,'started.json');
if isfile(dst)
    existing=jsondecode(fileread(dst));
    assert(strcmp(existing.id,id) && strcmp(existing.arm,arm) && existing.scene==n && ...
        existing.initial_errors.ey==c.ey_m && abs(rad2deg(existing.initial_errors.ePsi)-c.psi_deg)<1e-9,'Case ID reused with different inputs.');
    return
end
assert(~isfile(startFile),'A prior attempt did not commit its summary. See the run directory before continuing.');
d=C.scenes{n}; originalRow=d.row;
side=string(c.side); level=string(c.level);
assert(ismember(side,["L","R"]) && ismember(level,["toward","away"]) && c.force_n==0);
if side=="L"
    original=d.path;
    mirror=reference_path_library("turn_left",struct('radius',5.8,'arcAngle',pi/3));
    if isfield(original,'characterizationId'), mirror.characterizationId="mirror_left_R58_A60"; end
    assert(abs(original.totalLength-mirror.totalLength)<1e-12);
    for station=linspace(0,original.totalLength,201)
        q=reference_path_eval(original,station); v=reference_path_eval(mirror,station);
        assert(max(abs([q.X-v.X q.Y+v.Y q.psi+v.psi q.kappa+v.kappa]))<1e-9);
    end
    d.path=mirror; d.row.path_id="mirror_left_R58_A60";
    if isfield(originalRow,'path_library_name') || (istable(originalRow) && ismember('path_library_name',originalRow.Properties.VariableNames))
        d.row.path_library_name="turn_left";
    end
end
a=d.row;
init=C.initial_errors; init.ey=c.ey_m; init.ePsi=deg2rad(c.psi_deg);
assert(abs(init.ey)==.6 && abs(c.psi_deg)==10 && init.s==2);
assert((side=="L")==(init.ey>0) && (level=="toward")==(init.ey*c.psi_deg<0));
assert(all(isfinite([init.ey init.ePsi])));
if arm=="RL"
    orig=fullfile(root,'results','rl_bc_coverage_r4_20261112','roll_M_s04',sprintf('c1_s%02d',n));
    prior=load(fullfile(orig,'predeclared.mat'),'rctx','init');
    assert(isequaln(prior.init,C.initial_errors) && ~prior.rctx.training_exploration);
    ctx=prior.rctx; shadow=[]; label="RL"; base="RL";
else
    if arm=="FG"
        base="fg"; label="A";
        if a.speed_mps>1.25, base="f"; end
    else
        base="mpg"; label="D";
        if a.speed_mps>1.25, base="mp5h"; end
    end
    orig=fullfile(root,'results','mpc_confirm_c1_20261028','matrix', ...
        sprintf('%s_k0_s%02d',base,n));
    prior=load(fullfile(orig,'predeclared.mat'),'declaration');
    assert(isequaln(prior.declaration.initial_errors,C.initial_errors) && ...
        isequaln(prior.declaration.scene_row,originalRow) && strcmpi(prior.declaration.arm,base));
    ctx=prior.declaration.run_context; shadow=prior.declaration.shadow;
end
raw=init_pfcs18_params(); raw.plant.Calpha0=1.1*raw.plant.Calpha0;
ts=[0;1;1.2;2.8;3;a.requested_duration_s];
force=struct('time_s',ts,'lateral_force_n',[0;0;c.force_n;c.force_n;0;0],'application_height_m',1);
variant=pfcs_mismatch_plant("constant_load_force_test",raw,0,0,force);
[~,~,binding]=pfcs_mismatch_plant_bind(variant,a.requested_duration_s);
assert(isequal(binding.lateral_force_data,[ts force.lateral_force_n]));
decl=struct('id',id,'arm',arm,'scene',n,'speed_mps',a.speed_mps, ...
    'side',side,'level',level,'path_id',string(a.path_id),'condition',"K0",'sensor_profile_id',string(a.sensor_profile_id), ...
    'random_seed',a.random_seed,'force_n',c.force_n,'onset_s',c.onset_s,'phase',string(c.phase),'initial_errors',init, ...
    'baseline_arm',base,'baseline_dir',string(orig),'policy_file',string(policyFile), ...
    'run_context',ctx,'shadow',shadow,'rhoCalpha',1.1,'load_id',"empty",'payload_kg',0,'forcing',force,'conclusion_allowed',false);
writeJson(fullfile(folder,'declaration.json'),decl);
s=struct('id',id,'arm',arm,'scene',n,'force_n',c.force_n,'onset_s',c.onset_s,'phase',string(c.phase), ...
    'speed_mps',a.speed_mps,'side',side,'level',level,'path_id',string(a.path_id),'initial_errors',init, ...
    'baseline_dir',string(orig),'baseline_arm',base,'execution_status',"FAILED", ...
    'analysis_status',"NO_TRAJECTORY",'path_completed',false,'truth_isolation_verified',false, ...
    'fault_count',NaN,'fallback_count',NaN,'command_angle_violations',NaN, ...
    'command_rate_violations',NaN,'physical_angle_violations',NaN,'physical_rate_violations',NaN, ...
    'termination',"UNKNOWN",'outcome',"FAILED",'conclusion_allowed',false);
writeJson(startFile,struct('id',id,'utc',utc()));
fprintf('CASE_START %s\n',id);
ticCase=tic; r=[]; exception=[]; elapsed=NaN;
try
    if arm=="RL"
        r=rl_td3_scenario_runner(d.path,a.speed_mps,"variant",a.sensor_profile_id,a.random_seed, ...
            init,a.requested_duration_s,policy,struct(),ctx,variant);
    else
        fixed_mpc_scenario_runner('reset');
        r=fixed_mpc_scenario_runner(d.path,a.speed_mps,"variant",a.sensor_profile_id,a.random_seed, ...
            init,struct(),a.requested_duration_s,ctx,shadow,variant);
    end
catch err
    exception=exceptionRecord(err); s.exception=exception;
end
elapsed=toc(ticCase); s.wall_seconds=elapsed;
raw=fullfile(folder,'run.partial.mat');
save(raw,'r','d','decl','exception','elapsed','-v7.3');
movefile(raw,fullfile(folder,'run.mat'));
try
    if ~isempty(r)
        if isfield(r,'execution_status'), s.execution_status=string(r.execution_status); end
        if isfield(r,'termination') && isfield(r.termination,'logical_reason')
            s.termination=string(r.termination.logical_reason);
        end
        if isfield(r,'error_message'), s.runner_error_message=string(r.error_message); end
        if isfield(r,'skip_reason'), s.runner_skip_reason=string(r.skip_reason); end
    end
    if isempty(exception) && ~isempty(r) && isfield(r,'logs') && ~isempty(r.logs.truth.t)
        assert(logical(r.meta.truth_isolation_wiring_verified),'Truth isolation verification failed.');
        env=r.logs.environment; tv=r.logs.truth.values;
        expected=interp1(ts,force.lateral_force_n,min(ts(end),env.t),'linear');
        assert(all(isfinite(expected)) && max(abs(env.values(:,3)-expected(:)))<1e-5,'Plant input mismatch');
        assert(abs(max(abs(env.values(:,3)))-abs(c.force_n))<1e-6 && all(env.values(:,6)==1),'Pulse amplitude or height mismatch');
        assert(all(tv(:,43)==0) && max(tv(:,38))-min(tv(:,38))<1e-8,'Unexpected load change');
        s.mass_kg=tv(1,38); s.payload_kg=tv(1,43); s.verified_force_peak_n=max(abs(env.values(:,3)));
        s.verified_force_samples=numel(env.t);
        writetable(table(env.t(:),env.values(:,3),env.values(:,6),'VariableNames', ...
            {'t_s','lateral_force_n','height_m'}),fullfile(folder,'plant_input.csv'));
        stats=unified_analyze(r,d,label,elapsed,1,folder,[]);
        fields=fieldnames(stats);
        for j=1:numel(fields), s.(fields{j})=stats.(fields{j}); end
        s.arm=arm;
        if isfield(r,'termination') && isfield(r.termination,'logical_reason')
            s.termination=string(r.termination.logical_reason);
        end
        trace=readtable(fullfile(folder,'series.csv'));
        s.first_ey_m=trace.ey_truth_m(1); s.first_epsi_rad=trace.epsi_truth_rad(1);
        assert(abs(s.first_ey_m-init.ey)<1e-6 && abs(s.first_epsi_rad-init.ePsi)<1e-6, ...
            'Actual projected initial pose disagrees with the declared pose.');
        assert(isfile(fullfile(folder,'truth.csv')) && isfile(fullfile(folder,'run.mat')));
        s.analysis_status="COMPLETED";
    end
catch err
    s.analysis_status="FAILED"; s.analysis_exception=exceptionRecord(err);
end
s.finished_utc=utc(); writeJson(dst,s);
fprintf('CASE_FINISH %s %s %s %s\n',id,s.execution_status,s.analysis_status,s.termination);
assert(s.execution_status=="COMPLETED" && s.analysis_status=="COMPLETED", ...
    'Force study paused after incomplete record %s',id);
end

function s=exceptionRecord(err)
s=struct('identifier',string(err.identifier),'message',string(err.message), ...
    'detail',string(getReport(err,'extended','hyperlinks','off')));
end

function stamp=utc()
stamp=string(datetime('now','TimeZone','UTC','Format',"yyyy-MM-dd'T'HH:mm:ss.SSS'Z'"));
end

function writeJson(file,v)
assert(~isfile(file),'Record already exists: %s',file);
tmp=[file '.partial'];
fid=fopen(tmp,'w','n','UTF-8'); assert(fid>=0,'Cannot open %s',tmp);
cleanup=onCleanup(@()fclose(fid)); fprintf(fid,'%s\n',jsonencode(v,'PrettyPrint',true));
clear cleanup
movefile(tmp,file);
end
