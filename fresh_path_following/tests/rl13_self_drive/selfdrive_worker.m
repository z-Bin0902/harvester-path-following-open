function selfdrive_worker(root, out, worker)
addpath(root,fullfile(root,'src'),fullfile(root,'tests','mpc_confirm_c1'), ...
    fullfile(root,'tests','unified_four_algorithm_20261023'),fullfile(root,'tests','frozen_fusion_evidence'), ...
    fullfile(root,'tests','dense_preview_90'),fullfile(root,'results','dense_preview_90','runtime','harness'), ...
    fullfile(out,'runtime'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'), ...
    'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
frozen=load(fullfile(root,'results','dense_preview_90','training','candidate.mat'),'policy');
for side={'L','R'}
    sd=side{1};
    templates.(sd)=load(fullfile(root,'results','headland_90_20261127','runs',['away_' sd '_RL'],'run.mat'),'d','decl');
end
assert(~frozen.policy.UseExplorationPolicy && isequal(frozen.policy.cfg.preview_times_s,(1:13)/5));
writeJson(fullfile(pwd,'ready.json'),struct('ready',true));
previousPath='';
while ~isfile(fullfile(worker,'stop'))
    request=fullfile(worker,'next.json');
    if ~isfile(request), pause(.15);continue;end
    job=jsondecode(fileread(request));
    try
        if ~strcmp(previousPath,job.network)
            policy=dense_runtime_policy(frozen.policy,job.network,true);
            previousPath=job.network;
        end
        if strcmp(job.phase,'export')
            actor=policy.actor; %#ok<NASGU>
            tmp=[job.destination '.partial.mat'];save(tmp,'policy','actor','-v7.3');movefile(tmp,job.destination,'f');
        else
            runOne(job,policy,templates.(job.scene.side));
        end
        result=struct('ok',true);
    catch err
        result=struct('ok',false,'identifier',err.identifier,'error',getReport(err,'extended','hyperlinks','off'));
    end
    delete(request);
    writeJson(job.ack,result);
end
end

function runOne(job,policy,template)
c=job.scene; d=template.d; decl=template.decl;
direction="turn_left";if strcmp(c.side,'R'),direction="turn_right";end
d.path=reference_path_library(direction,struct('radius',c.R_m,'arcAngle',pi/2,'leadIn',c.lead_in_m,'leadOut',c.lead_out_m));
d.row.path_id=string(c.case_id);d.row.speed_mps=c.speed_mps;d.row.random_seed=c.seed;
d.row.path_library_name=direction;d.row.path_total_length_m=d.path.totalLength;d.row.path_segment_count=d.path.nSegments;
if isfield(d.path,'characterizationId'), d.path.characterizationId=d.row.path_id;end
duration=d.path.totalLength/c.speed_mps+30; d.row.requested_duration_s=duration;
initial=struct('s',2,'ey',c.ey_m,'ePsi',deg2rad(c.heading_deg));
ctx=decl.run_context;ctx.training_exploration=strcmp(job.phase,'train');
ctx.study_purpose='SELF_DRIVE_DETERMINISTIC';
decl.forcing.time_s(end)=duration;assert(all(decl.forcing.lateral_force_n==0));
physical=init_pfcs18_params();physical.plant.Calpha0=physical.plant.Calpha0*c.tire;
physical.plant.steerWn=c.wn;physical.plant.steerZeta=c.zeta;
plant=pfcs_mismatch_plant("constant_load_force_test",physical,0,c.payload,decl.forcing);
if ~isfolder(job.directory),mkdir(job.directory);end
if ctx.training_exploration
    ctx.study_purpose='SELF_DRIVE_ON_POLICY';
    assert(job.sigma>0 && job.sigma<=.4);
    policy.cfg.learn.exploration_noise=job.sigma;
    runner=@selfdrive_training_runner;
    rng(job.noise_seed,'twister');
else
    assert(job.sigma==0);
    runner=@dense_runtime_runner;
end
clk=tic;
r=runner(d.path,c.speed_mps,"variant","SENS-IDEAL-SYNC",c.seed,initial,duration,policy,struct(),ctx,plant);
elapsed=toc(clk);
assert(r.meta.truth_isolation_wiring_verified && ~isempty(r.logs.policy_trace.t));
assert(r.meta.training_exploration==ctx.training_exploration);
stop=r.termination.logical_time_s;
[t,ix]=unique(r.logs.controller.t(:),'last');[pt,pii]=unique(r.logs.policy_trace.t(:),'last');
assert(isequal(t,pt));keep=t<=stop+1e-8;t=t(keep);
diag=r.logs.controller.values(ix(keep),:);z=r.logs.policy_trace.values(pii(keep),:);
assert(numel(t)>=2 && max(abs(t-(0:numel(t)-1)'*.2))<1e-8 && size(z,2)==24);
assert(all(diag(:,11)>.5) && max(abs(z(:,1)*2-diag(:,1)))<1e-5);
assert(max(abs(z(:,24)-diag(:,13)))<1e-8);
tt=r.logs.truth.t(:);v=r.logs.truth.values(tt<=stop+1e-8,:);
assert(all(abs(v(:,38)-(7800+c.payload))<1e-8) && all(r.logs.environment.values(:,3)==0));
assert(max(abs(r.meta.plant_summary.calpha0_n_per_rad(:)-physical.plant.Calpha0(:)))<1e-8);
violations=[sum(abs(z(:,24))>deg2rad(32)+1e-9),sum(abs(diff([0;z(:,24)]))>deg2rad(3.2)+1e-9), ...
            sum(abs(v(:,7))>deg2rad(33)+1e-9),sum(abs(v(:,8))>deg2rad(16)+1e-9)];
complete=strcmp(r.termination.logical_reason,'PATH_END_REACHED');
safe=complete && all(diag(:,5)>.5) && all(diag(:,10)<.5) && all(diag(:,30)<.5) && all(violations==0);
ey=200*z(:,1);curve=abs(z(:,7))>1e-7;cost=1000;
if safe
    assert(any(curve));last=t(find(curve,1,'last'));
    bend=curve | (t>last & t<=last+6+1e-8);initialPhase=t<6;straight=~(bend|initialPhase);
    cost=sqrt(mean(ey(bend).^2))+.32*sqrt(mean(ey(straight).^2))+.018*sqrt(mean(ey(initialPhase).^2));
end
writematrix([t,z,diag(:,5)],fullfile(job.directory,'trace.csv'));
s=struct('phase',job.phase,'case_id',c.case_id,'level',c.level,'side',c.side,'cost',cost, ...
    'complete',complete,'safe',safe,'termination',r.termination.logical_reason,'ticks',numel(t), ...
    'violations',violations,'fault_count',sum(diag(:,10)>.5),'fallback_count',sum(diag(:,30)>.5), ...
    'initial_cm',sqrt(mean(ey(t<6).^2)),'wall_s',elapsed,'logical_time_s',stop, ...
    'network_sha256',job.network_sha256,'noise_seed',job.noise_seed,'sigma',job.sigma);
if job.native
    decl=struct('scene',c,'initial_errors',initial,'run_context',ctx,'protocol_sha256',job.protocol_sha256, ...
                'network_sha256',job.network_sha256,'phase',job.phase,'limits_deg',[32,16,33,16]);
    save(fullfile(job.directory,'run.mat'),'r','d','decl','elapsed','-v7.3');
    unified=unified_analyze(r,d,"RL",elapsed,1,job.directory,[]);
    s.true_peak_cm=100*unified.peak_m;
    assert(unified.path_completed==complete && unified.fault_count==s.fault_count && ...
        isequal(violations,[unified.command_angle_violations,unified.command_rate_violations, ...
                             unified.physical_angle_violations,unified.physical_rate_violations]));
end
writeJson(fullfile(job.directory,'result.json'),s);
end

function writeJson(path,data)
temp=[char(path) '.tmp'];fp=fopen(temp,'w');assert(fp>=0);g=onCleanup(@()fclose(fp));
fwrite(fp,jsonencode(data));clear g;movefile(temp,path,'f');
end
