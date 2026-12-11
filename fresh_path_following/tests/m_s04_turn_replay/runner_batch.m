function runner_batch(spec)
% Restore the full vehicle state and recorded applied command, without a policy block.
j=jsondecode(fileread(spec)); root=char(j.root); study=char(j.out);
addpath(root,fullfile(root,'src'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
record(fullfile(pwd,'entered.json'),struct('entered',true));
old=fullfile(root,'results','headland_90_20261127','runs');
left=load(fullfile(old,'away_L_RL','run.mat'),'r','d','decl');
right=load(fullfile(old,'away_R_RL','run.mat'),'r','d','decl');
assert(left.decl.force_n==0 && right.decl.force_n==0 && left.decl.payload_kg==0 && left.decl.rhoCalpha==1.1);
assert(left.r.refCfg.Ts==.2 && right.r.refCfg.Ts==.2);
for k=1:numel(j.cases)
    c=j.cases(k); side=string(c.side); stateDonor=left; cmdDonor=left; target=left;
    if c.state_right, stateDonor=right; end
    if c.command_right, cmdDonor=right; end
    if side=="R", target=right; end
    runOne(c,stateDonor,cmdDonor,target,study);
end
end

function runOne(c,stateDonor,cmdDonor,target,study)
dest=fullfile(study,'runs',c.id); assert(~isfolder(dest));mkdir(dest);
t0=c.start; tf=35.2;
truthSource=stateDonor.r.logs.truth;
ix=find(abs(truthSource.t-t0)<1e-10,1,'last'); assert(~isempty(ix));
v0=truthSource.values(ix,:);
assert(all(truthSource.values(truthSource.t<=t0+1e-10,31)==1));
xSource=v0([1:6 9:16 7:8 34:35]).'; x0=xSource;
if c.reflect_state
    x0([2 3 5 6 15 16 17])=-xSource([2 3 5 6 15 16 17]);
    x0(7:10)=xSource([8 7 10 9]); x0(11:14)=-xSource([12 11 14 13]);
end
appliedSource=cmdDonor.r.logs.applied; tickTimes=(round(t0/.2):round(tf/.2)).'*.2;
appliedSourceCmd=readTicks(appliedSource,tickTimes);
commands=[tickTimes,appliedSourceCmd*c.cmd_sign];
previousCmd=readTicks(stateDonor.r.logs.applied,t0-.2);
if c.reflect_state, previousCmd=-previousCmd; end
commandChanges=diff([previousCmd;commands(:,2)]);
assert(max(abs(rad2deg(commandChanges)))<=3.2+1e-7);
env=stateDonor.r.logs.environment;
environmentVector=env.values(ix,:);
assert(all(max(abs(env.values-environmentVector),[],1)<1e-10));
decl=target.decl; b=init_pfcs18_params(); b.plant.Calpha0=b.plant.Calpha0*decl.rhoCalpha;
variant=pfcs_mismatch_plant("constant_load_force_test",b,0,0,decl.forcing);
[plant,~,~]=pfcs_mismatch_plant_bind(variant,decl.requested_duration_s);
props=pfcs_mass_properties(plant.massModel,t0);
plant.x0=x0; plant.m=props.m;plant.lf=props.lf;plant.lr=props.lr;plant.hG=props.hG;plant.Iz=props.Iz;
info=c; info.termination_s=tf;info.x0=x0;info.source_x=xSource;info.source_truth_t_s=truthSource.t(ix);
info.previous_command_deg=rad2deg(previousCmd);info.first_command_deg=rad2deg(commands(1,2));info.first_delta_deg=rad2deg(commandChanges(1));
info.max_cmd_deg=max(abs(rad2deg(commands(:,2))));info.max_cmd_rate_deg_s=max(abs(rad2deg(commandChanges)))/.2;
info.state_donor=stateDonor.decl.id;info.command_donor=cmdDonor.decl.id;info.route=decl.path_id;
info.force_N=environmentVector(3);info.mass_kg=props.m;info.latch_valid_before_start=true;
record(fullfile(dest,'declaration.json'),info);
[~,id]=fileparts(tempname);model=['Mirror_' regexprep(id,'[^a-zA-Z0-9_]','_')];
new_system(model);cleanup=onCleanup(@()close_system(model,0));
mw=get_param(model,'ModelWorkspace');
assignin(mw,'vehicle',plant);assignin(mw,'commandTable',commands);assignin(mw,'environmentVector',environmentVector(:));
set_param(model,'SolverType','Variable-step','Solver','ode15s','MaxStep',num2str(c.step),'RelTol','1e-6','AbsTol','1e-8', ...
    'StartTime',num2str(t0),'StopTime',num2str(tf),'ReturnWorkspaceOutputs','on','SignalLogging','off','SimulationMode','normal');
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[model '/Plant'], ...
    'FunctionName','plant_known_18state_sfun','Parameters','vehicle');
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[model '/Commands'], ...
    'FunctionName','runner_command','Parameters','commandTable');
add_block('simulink/Sources/Constant',[model '/Environment'],'Value','environmentVector','SampleTime','0');
sink(model,'truthLog');sink(model,'appliedLog');sink(model,'envLog');
add_line(model,'Commands/1','Plant/1');add_line(model,'Commands/1','appliedLog/1');
add_line(model,'Environment/1','Plant/2');add_line(model,'Environment/1','envLog/1');
add_line(model,'Plant/1','truthLog/1');
timer=tic;simOut=sim(model);elapsed=toc(timer);
truth=channel(simOut.get('truthLog'));applied=channel(simOut.get('appliedLog'));environment=channel(simOut.get('envLog'));
assert(all(truth.values(:,31)==1) && all(truth.values(:,43)==0) && all(environment.values(:,3)==0));
assert(max(abs(truth.values(1,[1:6 9:16 7:8 34:35]).'-x0))<1e-12);
assert(max(diff(truth.t))<=c.step+1e-9 && abs(truth.t(end)-tf)<1e-10);
assert(max(abs(applied.t-tickTimes))<1e-9 && isequal(applied.values,commands(:,2)));
r=struct('logs',struct('truth',truth,'applied',applied,'environment',environment),'path',target.d.path,'refCfg',target.r.refCfg);
save(fullfile(dest,'run.mat'),'truth','applied','environment','x0','xSource','commands','decl','info','r','elapsed','-v7.3');
raw=truth.values;vars=compose('truth_%02d',1:43);
writetable(array2table([truth.t raw],'VariableNames',cellstr(["t_s",vars])),fullfile(dest,'truth.csv'));
trace=score(r,tickTimes,commands(:,2));writetable(trace,fullfile(dest,'series.csv'));
arc=abs(trace.kappa_per_m)>1e-9;lastArc=max(trace.t_s(arc));
exitMask=~arc & trace.t_s>lastArc & trace.t_s<=lastArc+6+1e-9;bend=arc|exitMask;
info.max_act_angle_deg=max(abs(rad2deg(raw(:,7))));info.max_act_rate_deg_s=max(abs(rad2deg(raw(:,8))));
assert(info.max_act_angle_deg<=33+1e-8 && info.max_act_rate_deg_s<=16+1e-8);
info.max_logged_step_s=max(diff(truth.t));info.valid_all=true;info.scored_ticks=sum(bend);
info.arc_rms_cm=100*sqrt(mean(trace.ey_truth_m(arc).^2));info.exit_rms_cm=100*sqrt(mean(trace.ey_truth_m(exitMask).^2));
info.bend_rms_cm=100*sqrt(mean(trace.ey_truth_m(bend).^2));info.peak_bend_cm=100*max(abs(trace.ey_truth_m(bend)));
info.start_reconstruction_max_error=max(abs(raw(1,[1:6 9:16 7:8 34:35]).'-x0));info.elapsed_s=elapsed;
record(fullfile(dest,'summary.json'),info);fprintf('DONE %s %.9f cm, %.2fs\n',c.id,info.bend_rms_cm,elapsed);
end

function cmd=readTicks(src,t)
idx=round((t-src.t(1))/.2)+1;assert(all(abs(src.t(idx)-t)<1e-8));cmd=src.values(idx,1);
end

function v=channel(s)
v.t=s.time(:);x=squeeze(s.signals.values);
if size(x,1)~=numel(v.t),x=x.';end
v.values=x; assert(size(x,1)==numel(v.t));
end

function sink(model,n)
add_block('simulink/Sinks/To Workspace',[model '/' n],'VariableName',n,'SaveFormat','Structure With Time','Decimation','1','MaxDataPoints','inf');
end

function trace=score(r,t,commands)
v=interp1(r.logs.truth.t,r.logs.truth.values,t,'linear');
sideX=r.refCfg.controlPointX-v(:,40);
xc=v(:,1)+sideX.*cos(v(:,3));yc=v(:,2)+sideX.*sin(v(:,3));
state=[];ref=zeros(numel(t),7);
for i=1:numel(t)
    [e,state]=reference_error(r.path,[xc(i) yc(i) v(i,3)],v(i,4),state,r.refCfg);
    assert(e.refValid); q=reference_path_eval(r.path,e.sStar);
    ref(i,:)=[e.ey e.ePsi e.sStar q.kappa q.X q.Y q.psi];
end
trace=array2table([t ref(:,1:4) commands ref(:,5:7) v(:,[7 6 3 8 5 4]) xc yc], ...
'VariableNames',{'t_s','ey_truth_m','epsi_truth_rad','s_truth_m','kappa_per_m','delta_cmd_rad','ref_x_m','ref_y_m','ref_psi_rad','delta_rad','r_rad_s','psi_rad','delta_rate_rad_s','vy_m_s','vx_m_s','header_x_m','header_y_m'});
end

function record(name,value)
fid=fopen(name,'w','n','UTF-8');assert(fid>=0);c=onCleanup(@()fclose(fid));fprintf(fid,'%s\n',jsonencode(value,'PrettyPrint',true)); 
end
