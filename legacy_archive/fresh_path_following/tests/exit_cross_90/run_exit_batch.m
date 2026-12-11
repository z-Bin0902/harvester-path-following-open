function run_exit_batch(spec)
% Restore predecision plant, sensor and controller memory, then branch in true closed loop.
job=jsondecode(fileread(spec)); root=job.root;
addpath(root,fullfile(root,'src'), fullfile(root,'results','dense_preview_90','runtime','harness'), fullfile(job.out,'runtime'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
if ~isfolder(fullfile(job.out,'checkpoints')),mkdir(fullfile(job.out,'checkpoints'));end
for j=1:numel(job.cases)
    c=job.cases(j);
    archive=fullfile(job.sources,c.name);
    z=load(fullfile(archive,'run.mat'),'r','d','decl');
    prior=readtable(fullfile(archive,'series.csv'));r=z.r; decl=z.decl; d=z.d;
    donor=decl.confirmation_case.arm;
    assert(strcmp(donor,'matched3')||strcmp(donor,'dense13'));
    assert(strcmp(decl.confirmation_case.id,c.name) && strcmp(decl.study_policy,job.policies.(donor)));
    sourcePolicy=load(job.policies.(donor),'policy');
    cp=capture(r,decl,d,prior,sourcePolicy.policy);
    cp.source_file=fullfile(archive,'run.mat');
    ckFile=fullfile(job.out,'checkpoints',[c.name '.mat']);
    if ~isfile(ckFile),save(ckFile,'cp','decl','d','-v7.3');end
    saved=load(ckFile,'cp');assert(isequaln(saved.cp,cp));cp=saved.cp;
    for i=1:numel(c.arms)
        arm=char(c.arms(i));if iscell(c.arms),arm=c.arms{i};end
        p=load(job.policies.(arm),'policy');
        dest=fullfile(job.out,'runs',[c.name '_to_' arm]);mkdir(dest);
        runOne(cp,p.policy,arm,donor,d,decl,prior,dest,r);
    end
end
end

function cp=capture(r,decl,d,prior,pol)
assert(strcmp(decl.sensor_profile_id,'SENS-IDEAL-SYNC') && decl.force_n==0 && decl.payload_kg==0);
k=find(abs(prior.kappa_per_m)>1e-9,1,'last')+1;
t0=prior.t_s(k); assert(abs(prior.kappa_per_m(k))<1e-12);
log=r.logs; it=at(log.truth,t0);v=log.truth.values(it,:);
cp=struct('time',t0,'tf',t0+6,'x0',v([1:6 9:16 7:8 34:35]).', ...
    'fault_latched',false,'initial_truth',v,'reference_config',r.refCfg,'source_id',decl.confirmation_case.id);
assert(all(log.truth.values(1:it,31)==1));
cp.solver=char(r.meta.plant_solver);
cp.env=log.environment.values(it,:).';assert(all(abs(log.environment.values-cp.env.')<1e-10,'all') && cp.env(3)==0);
cp.scfg=sensor_config(decl.sensor_profile_id);
prov=log.provenance;
use=prov.t<t0-1e-9;prov.t=prov.t(use);prov.values=prov.values(use,:);
[streams,~]=sensor_provenance_reconstruct(prov,cp.scfg);
cp.sensor_memory=struct();cp.sensor_memory.streams=streams;
last=find(log.sensor.t<t0-1e-9,1,'last');cp.sensor_memory.last_snapshot=log.sensor.values(last,:).';
cp.seed=decl.random_seed;cp.buffer_horizon=decl.requested_duration_s;
ctrl=log.controller;state=[];prev=0;wheel=0;enabled=false;cfg=pol.cfg;
for idx=1:at(ctrl,t0)-1
    tt=ctrl.t(idx);sense=log.sensor.values(at(log.sensor,tt),:).';
    [obs,ref,state,on]=dense_runtime_observation(sense,d.path,state,r.refCfg,cfg,prev,wheel,enabled);
    assert(ref.refValid && on && max(abs(obs.'-log.policy_trace.values(idx,1:numel(obs))))<1e-10);
    prev=log.applied.values(at(log.applied,tt),1);wheel=sense(8);enabled=on;
end
cp.h=[state.initialized;state.sPrev;state.suspectCount;state.latchedInvalid;prev;wheel;enabled];
cp.first_source_sensor=log.sensor.values(at(log.sensor,t0),:).';
cp.truth_before=prior(k-1,:);cp.truth_start=prior(k,:);
end

function i=at(log,t)
i=find(abs(log.t-t)<1e-9,1,'last');assert(~isempty(i),'Missing archived sample at %.12g',t);
end

function runOne(cp,pol,arm,donor,d,decl,prior,dest,source)
assert(~pol.UseExplorationPolicy);p0=pol.cfg;cfg=p0; cfg.exit_history=cp.h;
scfg=cp.scfg;scfg.exit_checkpoint=cp.sensor_memory;
b=init_pfcs18_params();b.plant.Calpha0=b.plant.Calpha0*decl.rhoCalpha;
variant=pfcs_mismatch_plant("constant_load_force_test",b,0,0,decl.forcing);
[plant,~,~]=pfcs_mismatch_plant_bind(variant,decl.requested_duration_s);
props=pfcs_mass_properties(plant.massModel,cp.time);
plant.x0=cp.x0;plant.m=props.m;plant.lr=props.lr;plant.lf=props.lf;plant.Iz=props.Iz;plant.hG=props.hG;
assert(~cp.fault_latched && abs(cfg.Ts-.2)<eps && abs(rad2deg(cfg.action_step_rad)-3.2)<1e-7);
[~,id]=fileparts(tempname);m=['Exit_' regexprep(id,'[^a-zA-Z0-9_]','_')];
new_system(m);cleanup=onCleanup(@()close_system(m,0));
w=get_param(m,'ModelWorkspace');
vars=struct('plant',plant,'sensorCfg',scfg,'seed',cp.seed,'horizon',cp.buffer_horizon,'policy',pol, ...
    'pathDef',d.path,'refCfg',cp.reference_config,'cfg',cfg,'env',cp.env);
fields=fieldnames(vars);for i=1:numel(fields),assignin(w,fields{i},vars.(fields{i}));end
set_param(m,'SolverType','Variable-step','Solver',cp.solver,'MaxStep','0.01','RelTol','1e-6','AbsTol','1e-8', ...
    'StartTime',num2str(cp.time,'%.15g'),'StopTime',num2str(cp.tf,'%.15g'), ...
    'ReturnWorkspaceOutputs','on','SignalLogging','off','SimulationMode','normal');
sfun(m,'Plant','plant_known_18state_sfun','plant');
sfun(m,'Sensor','runtime_exit_sensor','sensorCfg,seed,horizon');
sfun(m,'Controller','runtime_exit_controller','policy,pathDef,refCfg,cfg');
add_block('simulink/Sources/Constant',[m '/Environment'],'Value','env','SampleTime','0');
add_line(m,'Environment/1','Plant/2');add_line(m,'Plant/1','Sensor/1');add_line(m,'Sensor/1','Controller/1');add_line(m,'Controller/1','Plant/1');
ports=get_param([m '/Controller'],'PortHandles');assert(numel(ports.Inport)==1);
line=get_param(ports.Inport(1),'Line');assert(strcmp(get_param(get_param(line,'SrcPortHandle'),'Parent'),[m '/Sensor']));
names={'truth','applied','sensor','controller','policy_trace','environment','provenance'};
links={'Plant/1','Controller/1','Sensor/1','Controller/2','Controller/3','Environment/1','Sensor/2'};
for i=1:numel(names)
    add_block('simulink/Sinks/To Workspace',[m '/' names{i}],'VariableName',names{i},'SaveFormat','Structure With Time','Decimation','1','MaxDataPoints','inf');
    add_line(m,links{i},[names{i} '/1']);
end
timer=tic;out=sim(m);elapsed=toc(timer);logs=struct();
for i=1:numel(names)
    s=out.get(names{i}); t=s.time(:); val=squeeze(s.signals.values);
    if size(val,1)~=numel(t), val=val.';end
    assert(size(val,1)==numel(t));logs.(names{i})=struct('t',t,'values',val);
end
r=struct('logs',logs,'path',d.path,'refCfg',cp.reference_config);
info=struct('donor',donor,'actor',arm,'source_id',cp.source_id,'t0',cp.time,'tf',cp.tf, ...
    'previous_command_rad',cp.h(5),'solver',cp.solver,'elapsed_s',elapsed,'max_step_s',.01,'control_period_s',.2);
t=logs.applied.t;assert(numel(t)==31 && abs(t(1)-cp.time)<1e-9 && abs(t(end)-cp.tf)<1e-9);
assert(max(abs(t-cp.time-(0:30).'*cfg.Ts))<1e-9 && max(diff(logs.truth.t))<=.01+1e-9);
raw=logs.truth.values;assert(max(abs(raw(1,[1:6 9:16 7:8 34:35]).'-cp.x0))<1e-12);
assert(max(abs(logs.sensor.values(1,:).'-cp.first_source_sensor))<1e-10);
truth=raw(arrayfun(@(time)at(logs.truth,time),t),:);assert(all(isfinite(truth),'all'));q=cp.reference_config.controlPointX-truth(:,40);
hx=truth(:,1)+q.*cos(truth(:,3));hy=truth(:,2)+q.*sin(truth(:,3));
state=struct('initialized',true,'sPrev',cp.truth_before.s_truth_m,'suspectCount',0,'latchedInvalid',false);
ref=zeros(31,4);
for i=1:31
    [e,state]=reference_error(d.path,[hx(i),hy(i),truth(i,3)],truth(i,4),state,cp.reference_config);assert(e.refValid);
    ref(i,:)=[e.ey,e.ePsi,e.sStar,e.kappaRef];
end
cmd=logs.applied.values; trace=array2table([t,t-cp.time,ref,cmd,truth(:,[7 8 6 3 4 5]),logs.policy_trace.values(:,end-1)], ...
 'VariableNames',{'t_s','t_rel_s','ey_truth_m','epsi_truth_rad','s_truth_m','kappa_per_m','delta_cmd_rad','delta_rad','delta_rate_rad_s','r_rad_s','psi_rad','vx_m_s','vy_m_s','requested_increment_normalized'});
assert(max(abs(ref(:,4)))<eps && all(logs.controller.values(:,[5 11])>.5,'all') && all(logs.controller.values(:,[10 30])<.5,'all'));
assert(all(raw(:,31)==1) && all(abs(logs.environment.values-cp.env.')<1e-10,'all'));
info.peak_command_deg=max(abs(rad2deg(cmd)));info.peak_command_rate_deg_s=max(abs(rad2deg(diff([cp.h(5);cmd]))))/.2;
info.peak_wheel_deg=max(abs(rad2deg(raw(:,7))));info.peak_wheel_rate_deg_s=max(abs(rad2deg(raw(:,8))));
assert(info.peak_command_deg<=32+1e-8 && info.peak_command_rate_deg_s<=16+1e-8 && info.peak_wheel_deg<=33+1e-8 && info.peak_wheel_rate_deg_s<=16+1e-8);
info.zero_fault_fallback_violation=true;info.achieved_duration_s=t(end)-t(1);
info.self_replay=strcmp(arm,donor);info.exit_rms_cm=100*sqrt(mean(ref(1:30,1).^2));
if info.self_replay
    ii=find(abs(prior.t_s-t(1))<1e-8,1)+(0:30);
    info.diagonal_peak_error_cm=100*max(abs(ref(:,1)-prior.ey_truth_m(ii)));
    info.diagonal_peak_command_diff_deg=max(abs(rad2deg(cmd-prior.delta_cmd_rad(ii))));
    archiveWheel=interp1(source.logs.truth.t,source.logs.truth.values(:,7),t,'linear');
    info.diagonal_peak_wheel_diff_deg=max(abs(rad2deg(truth(:,7)-archiveWheel)));
    info.diagonal_rms_diff_cm=abs(info.exit_rms_cm-100*sqrt(mean(prior.ey_truth_m(ii(1:30)).^2)));
end
save(fullfile(dest,'run.mat'),'r','info','elapsed','decl','d','-v7.3');
writetable(trace,fullfile(dest,'series.csv'));
f=fopen(fullfile(dest,'summary.tmp'),'w');fwrite(f,jsonencode(info,'PrettyPrint',true));fclose(f);movefile(fullfile(dest,'summary.tmp'),fullfile(dest,'summary.json'));
fprintf('DONE %s to %s %.6f cm\n',cp.source_id,arm,info.exit_rms_cm);
end

function sfun(m,name,fn,param)
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[m '/' name], ...
    'FunctionName',fn,'Parameters',param);
end
