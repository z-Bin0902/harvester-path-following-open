function paired_entry(file)
% Exchange frozen 13-point actors immediately before the first curved decision.
job=jsondecode(fileread(file));root=job.root;
addpath(root,fullfile(root,'src'),fullfile(root,'tests','dense_preview_90'),...
    fullfile(root,'results','dense_preview_90','runtime','harness'),fullfile(root,'results','exit_cross_90','runtime'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
tmpl=load(job.policy,'policy');trained=load(job.policies.r06.path,'policy');
policies.bc13=dense_runtime_policy(tmpl.policy,job.policies.bc13.path,true);policies.r06=trained.policy;
assert(isequaln(policies.bc13.cfg,policies.r06.cfg) && ~policies.bc13.UseExplorationPolicy && ~policies.r06.UseExplorationPolicy);
cpDir=fullfile(job.out,'checkpoints');if ~isfolder(cpDir),mkdir(cpDir);end
for n=1:numel(job.cases)
    c=job.cases(n);source=fullfile(job.source,c.name);
    z=load(fullfile(source,'run.mat'),'r','d','decl');prior=readtable(fullfile(source,'series.csv'));
    assert(strcmp(z.decl.arm,c.arm) && strcmp(z.decl.id,c.name) && c.speed_mps==1.15);
    cp=capture(c,z,prior,policies.(c.arm));cp.source_file=fullfile(source,'run.mat');
    dest=fullfile(cpDir,[c.name '.mat']);
    if ~isfile(dest),save(dest,'cp','-v7.3');end
    saved=load(dest,'cp');assert(isequaln(cp,saved.cp));
    for a=["bc13","r06"]
        folder=fullfile(job.out,'branches',[c.name '_to_' char(a)]);
        if isfile(fullfile(folder,'result.json')),continue;end
        assert(~isfolder(folder));mkdir(folder);
        branch(c,cp,policies.(a),a,z,prior,folder);
    end
end
end

function cp=capture(c,z,prior,policy)
r=z.r;d=z.d;decl=z.decl;log=r.logs;
assert(strcmp(decl.sensor_profile_id,'SENS-IDEAL-SYNC') && decl.force_n==0 && decl.payload_kg==0);
k=find(abs(prior.kappa_per_m)>1e-9,1,'first');assert(k>1 && prior.kappa_per_m(k-1)==0);
t0=prior.t_s(k);it=at(log.truth,t0);v=log.truth.values(it,:);
cp=struct('time',t0,'x0',v([1:6 9:16 7:8 34:35]).','initial_truth',v,'source_id',c.name, ...
    'reference_config',r.refCfg,'solver',char(r.meta.plant_solver),'seed',decl.random_seed, ...
    'buffer_horizon',decl.requested_duration_s,'truth_before',prior(k-1,:),'truth_start',prior(k,:));
cfg=policy.cfg;cp.ticks=ceil((pi*c.R_m/(2*c.speed_mps)+2)/cfg.Ts);cp.tf=t0+cp.ticks*cfg.Ts;
assert(all(log.truth.values(1:it,31)==1));
cp.env=log.environment.values(at(log.environment,t0),:).';
assert(all(abs(log.environment.values-cp.env.')<1e-10,'all') && cp.env(3)==0);
cp.scfg=sensor_config(decl.sensor_profile_id);prov=log.provenance;
use=prov.t<t0-1e-9;prov.t=prov.t(use);prov.values=prov.values(use,:);
[streams,~]=sensor_provenance_reconstruct(prov,cp.scfg);cp.sensor_memory=struct();cp.sensor_memory.streams=streams;
last=find(log.sensor.t<t0-1e-9,1,'last');cp.sensor_memory.last_snapshot=log.sensor.values(last,:).';
ctrl=log.controller;state=[];prev=0;wheel=0;enabled=false;
for i=1:at(ctrl,t0)-1
    tt=ctrl.t(i);sense=log.sensor.values(at(log.sensor,tt),:).';
    [obs,ref,state,on]=dense_runtime_observation(sense,d.path,state,r.refCfg,cfg,prev,wheel,enabled);
    assert(ref.refValid && on && max(abs(obs.'-log.policy_trace.values(i,1:22)))<1e-10);
    prev=log.applied.values(at(log.applied,tt),1);wheel=sense(8);enabled=on;
end
cp.h=[state.initialized;state.sPrev;state.suspectCount;state.latchedInvalid;prev;wheel;enabled];
cp.first_source_sensor=log.sensor.values(at(log.sensor,t0),:).';
end

function i=at(log,t)
i=find(abs(log.t-t)<1e-9,1,'last');assert(~isempty(i),'Missing sample at %.12g',t);
end

function branch(c,cp,pol,arm,z,prior,folder)
cfg=pol.cfg;cfg.exit_history=cp.h;scfg=cp.scfg;scfg.exit_checkpoint=cp.sensor_memory;
b=init_pfcs18_params();b.plant.Calpha0=b.plant.Calpha0*z.decl.rhoCalpha;
variant=pfcs_mismatch_plant("constant_load_force_test",b,0,0,z.decl.forcing);
[plant,~,~]=pfcs_mismatch_plant_bind(variant,z.decl.requested_duration_s);
props=pfcs_mass_properties(plant.massModel,cp.time);
plant.x0=cp.x0;plant.m=props.m;plant.lr=props.lr;plant.lf=props.lf;plant.Iz=props.Iz;plant.hG=props.hG;
assert(abs(cfg.Ts-.2)<eps && abs(rad2deg(cfg.action_step_rad)-3.2)<1e-7);
[~,uid]=fileparts(tempname);m=['Entry_' regexprep(uid,'[^a-zA-Z0-9_]','_')];new_system(m);
guard=onCleanup(@()close_system(m,0));w=get_param(m,'ModelWorkspace');
vars=struct('plant',plant,'sensorCfg',scfg,'seed',cp.seed,'horizon',cp.buffer_horizon,'policy',pol, ...
    'pathDef',z.d.path,'refCfg',cp.reference_config,'cfg',cfg,'env',cp.env);
for k=string(fieldnames(vars))',assignin(w,k,vars.(k));end
set_param(m,'SolverType','Variable-step','Solver',cp.solver,'MaxStep','0.01','RelTol','1e-6','AbsTol','1e-8',...
    'StartTime',num2str(cp.time,'%.15g'),'StopTime',num2str(cp.tf,'%.15g'),...
    'ReturnWorkspaceOutputs','on','SignalLogging','off','SimulationMode','normal');
addSfun(m,'Plant','plant_known_18state_sfun','plant');
addSfun(m,'Sensor','runtime_exit_sensor','sensorCfg,seed,horizon');
addSfun(m,'Controller','runtime_exit_controller','policy,pathDef,refCfg,cfg');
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
    v=out.get(names{i});t=v.time(:);val=squeeze(v.signals.values);if size(val,1)~=numel(t),val=val.';end
    assert(size(val,1)==numel(t));logs.(names{i})=struct('t',t,'values',val);
end
t=logs.applied.t;raw=logs.truth.values;nt=numel(t);
assert(nt==cp.ticks+1 && max(abs(t-cp.time-(0:nt-1).'*cfg.Ts))<1e-8 && max(diff(logs.truth.t))<=.01+1e-9);
assert(max(abs(raw(1,[1:6 9:16 7:8 34:35]).'-cp.x0))<1e-12);
assert(max(abs(logs.sensor.values(1,:).'-cp.first_source_sensor))<1e-10);
assert(max(abs(logs.policy_trace.values(1,1:22)-z.r.logs.policy_trace.values(at(z.r.logs.policy_trace,cp.time),1:22)))<1e-9);
truth=raw(arrayfun(@(ti)at(logs.truth,ti),t),:);
X=truth(:,1)+(cp.reference_config.controlPointX-truth(:,40)).*cos(truth(:,3));
Y=truth(:,2)+(cp.reference_config.controlPointX-truth(:,40)).*sin(truth(:,3));
state=struct('initialized',true,'sPrev',cp.truth_before.s_truth_m,'suspectCount',0,'latchedInvalid',false);ref=zeros(nt,4);
for i=1:nt
    [e,state]=reference_error(z.d.path,[X(i),Y(i),truth(i,3)],truth(i,4),state,cp.reference_config);assert(e.refValid);
    ref(i,:)=[e.ey,e.ePsi,e.sStar,e.kappaRef];
end
assert(ref(1,4)~=0 && ref(end,4)==0 && all(diff(ref(:,3))>0) && all(raw(:,31)==1));
assert(all(abs(logs.environment.values-cp.env.')<1e-10,'all'));
cmd=logs.applied.values;
trace=array2table([t,t-cp.time,ref,cmd,truth(:,[7 8 6 3 4 5]),logs.policy_trace.values(:,end-1)], ...
    'VariableNames',{'t_s','t_rel_s','ey_truth_m','epsi_truth_rad','s_truth_m','kappa_per_m','delta_cmd_rad','delta_rad','delta_rate_rad_s','r_rad_s','psi_rad','vx_m_s','vy_m_s','requested_increment_normalized'});
info=struct('source_id',c.name,'donor',c.arm,'actor',arm,'case_id',c.case_id,'side',c.side,'t0',cp.time,'tf',cp.tf,...
    'prev_cmd_rad',cp.h(5),'faults',sum(logs.controller.values(:,10)>.5),'fallbacks',sum(logs.controller.values(:,30)>.5), ...
    'invalid',sum(logs.controller.values(:,5)<.5 | logs.controller.values(:,11)<.5),...
    'limits_violated',[sum(abs(rad2deg(cmd))>32+1e-8),sum(abs(rad2deg(diff([cp.h(5);cmd]))/cfg.Ts)>16+1e-8),...
    sum(abs(rad2deg(raw(:,7)))>33+1e-8),sum(abs(rad2deg(raw(:,8)))>16+1e-8)],'completed',true);
if strcmp(arm,c.arm)
    ii=find(abs(prior.t_s-t(1))<1e-8,1)+(0:nt-1);wheel=interp1(z.r.logs.truth.t,z.r.logs.truth.values(:,7),t,'linear');
    info.self_peak_error_cm=100*max(abs(prior.ey_truth_m(ii)-ref(:,1)));
    info.self_peak_command_deg=max(abs(rad2deg(prior.delta_cmd_rad(ii)-cmd)));
    info.self_peak_wheel_deg=max(abs(rad2deg(wheel-truth(:,7))));
end
r=struct('logs',logs,'path',z.d.path,'refCfg',cp.reference_config);
save(fullfile(folder,'run.mat'),'r','info','elapsed','-v7.3');writetable(trace,fullfile(folder,'series.csv'));
tmp=fullfile(folder,'result.tmp');f=fopen(tmp,'w');assert(f>=0);fwrite(f,jsonencode(info,'PrettyPrint',true));fclose(f);
movefile(tmp,fullfile(folder,'result.json'));fprintf('DONE %s -> %s\n',c.name,arm);
end

function addSfun(m,name,fn,params)
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[m '/' name],'FunctionName',fn,'Parameters',params);
end
