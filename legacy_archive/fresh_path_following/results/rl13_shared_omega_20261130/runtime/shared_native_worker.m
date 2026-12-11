function shared_native_worker(root,out,worker,basePolicyFile)
addpath(root,fullfile(root,'src'),fullfile(root,'tests','mpc_confirm_c1'), ...
    fullfile(root,'tests','frozen_fusion_evidence'),fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','rl_plant_mismatch_pm1'),fullfile(root,'tests','rl13_mismatch_90'), ...
    fullfile(root,'tests','dense_preview_90'),fullfile(root,'results','rl13_mismatch_90','runtime'), ...
    fullfile(root,'results','dense_preview_90','runtime','harness'),fullfile(root,'results','rl13_self_drive_20261128','runtime'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
if nargin<4,basePolicyFile=fullfile(root,'results','rl13_self_drive_20261128','candidate.mat');end
base=load(basePolicyFile,'policy');
t=load(fullfile(root,'results','rl_initial_error_sweep_20261125','runs','E5_s16_RL','run.mat'),'d','decl');
for mode={'low','high'}
    group=mode{1};arms={'fg','mpg'};n=13;
    if strcmp(group,'high'),arms={'f','mp5h'};n=16;end
    for j=1:2
        labels={'fixed','mhe'};folder=fullfile(root,'results','mpc_confirm_c1_20261028','matrix',sprintf('%s_k0_s%02d',arms{j},n));
        q=load(fullfile(folder,'predeclared.mat'),'declaration');
        cfg.(group).(labels{j})=q.declaration;
    end
end
assert(~base.policy.UseExplorationPolicy && isequal(base.policy.cfg.preview_times_s,(1:13)/5));
writeJson(fullfile(worker,'ready.json'),struct('ready',true));lastNet='';
while ~isfile(fullfile(worker,'stop'))
    file=fullfile(worker,'next.json');if ~isfile(file),pause(.15);continue;end
    job=jsondecode(fileread(file));
    try
        if ~strcmp(lastNet,job.network)
            policy=dense_runtime_policy(base.policy,job.network,true);lastNet=job.network;
        end
        if strcmp(job.phase,'export')
            actor=policy.actor;tmp=[job.destination '.partial.mat'];save(tmp,'policy','actor','-v7.3');movefile(tmp,job.destination,'f');
        elseif strcmp(job.phase,'verify')
            verifyExport(job,out,base.policy);
        else
            runOne(job,t,policy,cfg);
        end
        status=struct('ok',true);
    catch err
        status=struct('ok',false,'identifier',err.identifier,'error',getReport(err,'extended','hyperlinks','off'));
    end
    delete(file);writeJson(job.ack,status);
end
end

function runOne(job,t,policy,cfg)
c=job.scene;d=t.d;arm=job.arm;
opts=struct('radius',c.R_m,'length',c.row_m,'rowSpacing',c.spacing_m,'transitionLength',c.transition_m);
d.path=reference_path_library('compound_omega',opts);assert(d.path.nSegments==17);
duration=d.path.totalLength/c.speed_mps+30;
d.row.path_id=string(c.case_id);d.row.path_library_name="compound_omega";d.row.speed_mps=c.speed_mps;
d.row.random_seed=c.seed;d.row.requested_duration_s=duration;d.row.path_total_length_m=d.path.totalLength;d.row.path_segment_count=17;
longitudinalForce=wave_force_input(duration,c);
initial=struct('s',2,'ey',c.ey_m,'ePsi',deg2rad(c.heading_deg));
forcing=struct('time_s',[0 1 1.2 2.8 3 duration],'lateral_force_n',zeros(1,6),'application_height_m',1);
raw=init_pfcs18_params();nom=raw;nom.plant.Calpha0=1.1*raw.plant.Calpha0;
physical=raw;physical.plant.Calpha0=c.tire*raw.plant.Calpha0;physical.plant.steerWn=c.wn;physical.plant.steerZeta=c.zeta;
actual=pfcs_mismatch_plant("constant_load_force_test",physical,0,c.payload,forcing);
isMpc=ismember(arm,{'mhe','fixed'});before=tic;prior=struct();shadow=[];
nativeFile=fullfile(job.directory,'run.mat');
analysisFile=fullfile(job.directory,'analysis.mat');
resume=job.native && isfile(nativeFile);
if resume
    cached=load(nativeFile,'r','d','decl','elapsed');
    assert(isequaln(cached.decl.scene,c) && strcmp(cached.decl.arm,arm) && ...
        strcmp(cached.decl.protocol_sha256,job.protocol_sha256) && isequaln(cached.decl.initial_errors,initial));
    r=cached.r;d=cached.d;ctx=cached.decl.run_context;elapsed=cached.elapsed;
elseif isMpc
    mode='low';if c.speed_mps>1.25,mode='high';end
    reference=cfg.(mode).(arm);ctx=reference.run_context;shadow=reference.shadow;
    nominal=pfcs_mismatch_plant("constant_load_force_test",nom,0,0,forcing);
    if strcmp(c.level,'k0')
        runner=@fixed_mpc_scenario_runner;variant=nominal;
    else
        runner=@wave_mpc_runner;variant=struct('nominal',nominal,'actual',actual);
    end
    runner('reset');r=runner(d.path,c.speed_mps,"variant","SENS-IDEAL-SYNC",c.seed,initial,struct(),duration,ctx,shadow,variant,longitudinalForce);
else
    ctx=t.decl.run_context;ctx.training_exploration=strcmp(job.phase,'train');runner=@wave_rl_runner;
    if ctx.training_exploration
        assert(job.sigma>0);ctx.study_purpose='SELF_DRIVE_ON_POLICY';policy.cfg.learn.exploration_noise=job.sigma;
        rng(job.noise_seed,'twister');runner=@shared_training_runner;
    else
        assert(job.sigma==0);
    end
    r=runner(d.path,c.speed_mps,"variant","SENS-IDEAL-SYNC",c.seed,initial,duration,policy,struct(),ctx,actual,longitudinalForce);
end
if ~resume,elapsed=toc(before);end
stop=r.termination.logical_time_s;
if ~isfield(r,'logs') || isempty(r.logs.truth.t)
    save(fullfile(job.directory,'failed_native.mat'),'r','d','job','-v7.3');
    msg="";if isfield(r,'error_message'),msg=string(r.error_message);end
    error('PFCS:Omega:NoTrajectory','Native status %s, reason %s, detail %s',string(r.execution_status),string(r.termination.logical_reason),msg);
end
assert(r.meta.truth_isolation_wiring_verified && all(r.logs.environment.values(:,3)==0));
assert(max(abs(r.meta.plant_summary.calpha0_n_per_rad(:)-physical.plant.Calpha0(:)))<1e-8);
[time,ix]=unique(r.logs.controller.t(:),'last');sel=time<=stop+1e-8;time=time(sel);
diag=r.logs.controller.values(ix(sel),:);command=diag(:,13);
tt=r.logs.truth.t(:);truth=r.logs.truth.values(tt<=stop+1e-8,:);
assert(all(abs(truth(:,38)-(7800+c.payload))<1e-7) && all(abs(truth(:,43)-c.payload)<1e-8));
assert(max(abs(time-(0:numel(time)-1)'*.2))<1e-8);
violations=[sum(abs(command)>deg2rad(32)+1e-9),sum(abs(diff([0;command]))>deg2rad(3.2)+1e-9), ...
    sum(abs(truth(:,7))>deg2rad(33)+1e-9),sum(abs(truth(:,8))>deg2rad(16)+1e-9)];
if job.native
    % The common benchmark specifies its numerical tolerance in rad/s.
    rate=[command(1)/.2;diff(command)./diff(time)];
    violations(2)=sum(abs(rate)>deg2rad(16)+1e-9);
end
complete=strcmp(r.termination.logical_reason,'PATH_END_REACHED');
active=diag(:,11)>.5;fault=sum(active & diag(:,10)>.5);fallback=sum(active & diag(:,30)>.5);
safe=complete && all(diag(active,5)>.5) && fault==0 && fallback==0 && ~any(violations);
cost=1000;
if ~isMpc
    [pt,pii]=unique(r.logs.policy_trace.t(:),'last');assert(isequal(pt(pt<=stop+1e-8),time));
    z=r.logs.policy_trace.values(pii(pt<=stop+1e-8),:);assert(size(z,2)==24 && all(active));
    assert(max(abs(z(:,24)-command))<1e-8 && r.meta.training_exploration==ctx.training_exploration);
    if safe
        curve=abs(z(:,7))>1e-7;last=time(find(curve,1,'last'));bend=curve|(time>last & time<=last+6+1e-8);
        start=time<6;straight=~(start|bend);ey=200*z(:,1);
        cost=sqrt(mean(ey(bend).^2))+.32*sqrt(mean(ey(straight).^2))+.018*sqrt(mean(ey(start).^2));
    end
    if ~resume,writematrix([time,z,diag(:,5)],fullfile(job.directory,'trace.csv'));end
    if isfield(job,'measure_switches') && job.measure_switches
        phaseFile=fullfile(job.directory,'phase_trace.csv');
        if ~resume || ~isfile(phaseFile)
            % Only signals from the existing controller's sensor-based projection.
            writematrix([time,diag(:,3),diag(:,1),diag(:,5)],phaseFile);
        end
        if ~job.native
            sg=d.path.segments;
            writematrix([[sg.s0]',[sg.length]',[sg.kappa0]',[sg.kappa1]'],fullfile(job.directory,'segments.csv'));
        end
    end
else
    meta=pm1_meta(r);prior=meta.nominal;
    assert(prior.nominal_mass_kg==7800 && max(abs(prior.actuator(1:2)-[2.217,.565]))<1e-8);
    assert(r.meta.controller_summary.frozen_before_plant_override && ~r.meta.controller_summary.runtime_truth_reads_allowed);
end
summary=struct('phase',job.phase,'arm',arm,'case_id',c.case_id,'level',c.level,'cost',cost,'complete',complete,'safe',safe, ...
    'termination',r.termination.logical_reason,'execution_status',r.execution_status,'ticks',numel(time),'violations',violations, ...
    'fault_count',fault,'fallback_count',fallback,'wall_s',elapsed,'logical_time_s',stop,'network_sha256',job.network_sha256, ...
    'noise_seed',job.noise_seed,'sigma',job.sigma,'prior',prior);
if job.native
    if ~resume
        sg=d.path.segments;writematrix([[sg.s0]',[sg.length]',[sg.kappa0]',[sg.kappa1]'],fullfile(job.directory,'segments.csv'));
        decl=struct('scene',c,'arm',arm,'initial_errors',initial,'longitudinal_force_time_n',longitudinalForce,'run_context',ctx,'shadow',shadow,'forcing',forcing,'protocol_sha256',job.protocol_sha256);
        save(nativeFile,'r','d','decl','elapsed','-v7.3');
    end
    label="RL";if strcmp(arm,'fixed'),label="A";elseif strcmp(arm,'mhe'),label="D";end
    if resume && isfile(analysisFile),cached=load(analysisFile,'summary');u=cached.summary;
    else,u=unified_analyze(r,d,label,elapsed,1,job.directory,[]);end
    assert(u.path_completed==complete && u.fault_count==fault && u.fallback_count==fallback && ...
        isequal(violations,[u.command_angle_violations u.command_rate_violations u.physical_angle_violations u.physical_rate_violations]));
    summary.mhe_enabled=u.mhe.enabled;assert(u.mhe.enabled==strcmp(arm,'mhe'));summary.peak_cm=100*u.peak_m;
end
et=r.logs.environment.t(:);ev=r.logs.environment.values;
fx=interp1(longitudinalForce(:,1),longitudinalForce(:,2),min(max(et,0),longitudinalForce(end,1)),'linear');
fxError=max(abs(fx-ev(:,2)));
assert(fxError<1e-7 && max(abs(ev(:,1)-c.speed_mps))<1e-8);
summary.force_input_max_error_n=fxError;
summary.speed_range_mps=[min(truth(:,4)),max(truth(:,4))];
writeJson(fullfile(job.directory,'result.json'),summary);
end

function verifyExport(job,out,base)
s=load(fullfile(out,'candidate.mat'),'policy');
assert(isequaln(s.policy.cfg,base.cfg) && ~s.policy.UseExplorationPolicy);files=dir(fullfile(out,'test','*','*','trained','trace.csv'));
errorMax=0;n=0;mirrorError=0;mirror=-ones(22,1,'single');mirror(3)=1;
for k=1:numel(files)
    q=readmatrix(fullfile(files(k).folder,files(k).name));valid=q(:,26)>.5;x=single(q(valid,2:23)');
    a=double(extractdata(predict(s.policy.actor,dlarray(x,'CB'))));
    b=double(extractdata(predict(s.policy.actor,dlarray(x.*mirror,'CB'))));
    errorMax=max(errorMax,max(abs(a-q(valid,24)')));mirrorError=max(mirrorError,max(abs(a+b)));n=n+numel(a);
end
assert(numel(files)==job.expected && n>0 && max(errorMax,mirrorError)<2e-6);
writeJson(fullfile(job.directory,'result.json'),struct('traces',numel(files),'actions',n,'max_action_error',errorMax,'mirror_error',mirrorError, ...
    'network_sha256',job.network_sha256,'sigma',job.sigma,'noise_seed',job.noise_seed));
end

function writeJson(file,data)
p=[char(file) '.tmp'];fid=fopen(p,'w');assert(fid>=0);guard=onCleanup(@()fclose(fid));
fwrite(fid,jsonencode(data));clear guard;movefile(p,file,'f');
end
