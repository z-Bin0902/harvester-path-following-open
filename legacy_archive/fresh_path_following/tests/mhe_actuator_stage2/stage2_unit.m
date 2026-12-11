function summary=stage2_unit(root,out,res)
%STAGE2_UNIT P3 of docs/MHE_ACTUATOR_STAGE2_PROTOCOL.md (zero Plant).
%   U1 options-off bitwise equality of source_before and src for the
%      Fixed-MPC (controller_*) and fusion MPC (fusion_mpc_*) stacks;
%   U2 nine zero-Plant suites equal to the P1 baseline;
%   U3 second-order consistency across Fixed/ANMPC/fusion cores and Jacobians;
%   U4 runner option validation, every case stopping before any build.
root=char(root); out=char(out); res=char(res); here=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'));
assert(strcmp(which('controller_qp'),fullfile(root,'src','controller_qp.m')),'src must resolve first.');
p1=dir(fullfile(res,'peff_attempt_*','peff_summary.json'));
P=jsondecode(fileread(fullfile(p1(end).folder,p1(end).name))); assert(P.passed);
fx=fixtures(root,P.P_eff);
ids=["U1","U2","U3","U4"]; handles={@()u1(root,here,fx),@()u2(root,P),@()u3(fx),@()u4(root)};
results=cell(1,4);
for i=1:4
    watch=tic;
    try
        [passed,detail]=handles{i}(); rec=struct('id',ids(i),'passed',passed,'detail',detail,'error',"");
    catch ME
        rec=struct('id',ids(i),'passed',false,'detail',struct(),'error',string(getReport(ME,'extended','hyperlinks','off')));
    end
    rec.seconds=toc(watch); results{i}=rec;
    fprintf('%s passed=%d (%.1f s)\n',ids(i),rec.passed,rec.seconds);
    if strlength(rec.error)>0, fprintf(2,'%s\n',rec.error); end
end
gate=struct('U1',results{1}.passed,'U2',results{2}.passed,'U3',results{3}.passed,'U4',results{4}.passed);
summary=struct('gate',gate,'passed',all(cellfun(@(r)r.passed,results)),'results',{results}, ...
    'P_eff',P.P_eff,'vehicle_trajectories',0,'conclusion_allowed',false);
fid=fopen(fullfile(out,'unit_summary_stage2.json'),'w'); assert(fid>=0);
fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true)); fclose(fid);
fprintf('UNIT2 passed=%d\n',summary.passed);
end

function fx=fixtures(root,peff)
z=load(fullfile(root,'results','unified_four_algorithm_20261023','case_024','run.mat'),'r'); fx.D=z.r;
S=unified_scenes(root); fx.weights=S.weights;
p=init_pfcs18_params(); p.plant.Calpha0=1.1*p.plant.Calpha0; fx.nom=anmpc_nominal_model(p);
names=fieldnames(fx.weights);
fx.ccfg=controller_config(); fx.acfg=anmpc_config();
for j=1:numel(names), fx.ccfg.(names{j})=fx.weights.(names{j}); fx.acfg.(names{j})=fx.weights.(names{j}); end
[c,~,~]=fusion_shared_rl_scenario_runner('matrix_configuration',S.scenes{6},"FUSION",820);
fx.fcfg=c.mpc; fx.fnom=c.nom;
fx.actuator=struct('wn',peff.wn,'zeta',peff.zeta,'offset',deg2rad(peff.offset_deg),'rate',fx.acfg.rateMax);
d=fx.D.logs.controller.values; fx.kArc=find(abs(d(:,4))>1e-6,1);
end

function [fb,theta]=recordedFeedback(fx,k,Np)
r=fx.D; s=r.logs.sensor.values; d=r.logs.controller.values;
prev=reference_preview(r.path,d(k,3),s(k,5),Np,r.refCfg);
fb=struct('e_y',d(k,1),'e_psi',d(k,2),'vy',s(k,6),'r',s(k,7),'delta',s(k,8), ...
    'deltaDot',(s(k,8)-s(max(k-1,1),8))/.2,'vx',s(k,5),'kappaPrev',prev.kappa,'enable',true);
theta=fx.nom.modelGain(:);
e=r.logs.mhe.estimate.values(k,:).';
if e(2)>.5, fb.e_y=e(3); fb.e_psi=e(4); fb.vy=e(5); fb.r=e(6); theta=e(7:10); end
end

%% U1
function [passed,detail]=u1(root,here,fx)
before=fullfile(here,'source_before');
names={'controller_nl_dynamics','controller_prediction_step','controller_prediction_linearize', ...
    'controller_core_step','controller_qp','fusion_mpc_nl_dynamics','fusion_mpc_prediction_step', ...
    'fusion_mpc_prediction_linearize','fusion_mpc_core_step','fusion_mpc_qp','fixed_mpc_scenario_runner'};
addpath(before,'-begin'); clearFunctions(names);
restore=onCleanup(@()leave(before,names));
for j=1:numel(names), assert(strcmp(which(names{j}),fullfile(before,[names{j} '.m'])),'Snapshot does not shadow %s.',names{j}); end
old=struct('controller',sequence(fx,"controller",fx.ccfg,fx.nom),'fusion',sequence(fx,"fusion_mpc",fx.fcfg,fx.fnom));
rmpath(before); clearFunctions(names);
for j=1:numel(names), assert(strcmp(which(names{j}),fullfile(root,'src',[names{j} '.m'])),'src does not resolve %s.',names{j}); end
new=struct('controller',sequence(fx,"controller",fx.ccfg,fx.nom),'fusion',sequence(fx,"fusion_mpc",fx.fcfg,fx.fnom));
detail=struct(); passed=true;
for stack=["controller","fusion"]
    parts=fieldnames(new.(stack));
    for j=1:numel(parts)
        same=isequaln(old.(stack).(parts{j}),new.(stack).(parts{j}));
        detail.(stack+"_"+parts{j})=same; passed=passed && same;
    end
end
detail.excluded_fields="core: solveTime,timing; qp: qpAssemblyTime,quadprogTime,qpTotalTime,warmStartBuildTime,solverOutput.wallclocktime";
end

function leave(before,names)
if contains(path,before), rmpath(before); end
clearFunctions(names);
end

function clearFunctions(names)
for j=1:numel(names), clear(names{j}); end
clear controller_terminal_weight fusion_mpc_terminal_weight
rehash path
end

function o=sequence(fx,prefix,cfg,nom)
f=@(name)str2func(char(prefix+"_"+name));
tw=f("terminal_weight"); tw("reset");
rng(20261024,'twister'); n=12;
X=[.3*randn(4,n);.2*randn(1,n)]; U=.3*randn(1,n); K=.15*randn(1,n); V=.5+2*rand(1,n);
TH=nom.modelGain(:).*(1+.3*randn(4,n)); X(:,1)=[0;0;0;0;cfg.deltaSoftMax]; U(1)=cfg.uMax;
dyn=f("nl_dynamics"); stp=f("prediction_step"); lin=f("prediction_linearize");
for i=1:n
    o.dynamics{i}=dyn(X(:,i),U(i),K(i),TH(:,i),V(i),nom,cfg);
    o.step{i}=stp(X(:,i),U(i),K(i),TH(:,i),V(i),nom,cfg);
    [a,b,w]=lin(X(:,i),U(i),K(i),TH(:,i),V(i),nom,cfg); o.linearize{i}={a,b,w};
end
core=f("core_step"); mem=[];
for k=max(2,fx.kArc-25):fx.kArc+34
    [fb,theta]=recordedFeedback(fx,k,cfg.Np);
    [u0,out,mem]=core(fb,theta,mem,nom,cfg);
    o.core{k}={u0,rmfield(out,{'solveTime','timing'}),mem};
end
[fb,theta]=recordedFeedback(fx,fx.kArc,cfg.Np); Np=cfg.Np;
x0=[fb.e_y;fb.e_psi;fb.vy;fb.r;fb.delta]; Ad=zeros(5,5,Np); Bd=zeros(5,Np); wd=zeros(5,Np);
for k=1:Np, [Ad(:,:,k),Bd(:,k),wd(:,k)]=lin(x0,0,fb.kappaPrev(k),theta,fb.vx,nom,cfg); end
xref=zeros(5,Np); xref(4,:)=fb.vx*fb.kappaPrev(1:Np);
[AdT,BdT]=lin(zeros(5,1),0,0,theta,fb.vx,nom,cfg);
P=tw(AdT,BdT,diag([cfg.qEy,cfg.qEpsi,cfg.qVy,cfg.qR,cfg.qDelta]),cfg.rTerminalInput);
qp=f("qp"); sol=qp(x0,Ad,Bd,wd,xref,P,.02,[linspace(.01,.05,cfg.Nc).';0;0;0],cfg);
sol=rmfield(sol,{'qpAssemblyTime','quadprogTime','qpTotalTime','warmStartBuildTime'});
if isfield(sol.solverOutput,'wallclocktime'), sol.solverOutput=rmfield(sol.solverOutput,'wallclocktime'); end
o.qp=sol;
end

%% U2
function [passed,detail]=u2(root,P)
suites=stage2_suites(); passed=true; detail=struct('suites',{cell(1,numel(suites))});
base=P.baseline_suites;
for i=1:numel(suites)
    res=run(matlab.unittest.TestSuite.fromFile(fullfile(root,'tests',suites(i)+".m")));
    failed=string({res(~[res.Passed]).Name});
    b=base(i); if iscell(b), b=b{1}; end
    baseFailed=string(b.failed); if isempty(baseFailed), baseFailed=strings(1,0); end
    same=numel(res)==b.tests && nnz([res.Passed])==b.passed && isequal(sort(failed(:)),sort(baseFailed(:)));
    detail.suites{i}=struct('suite',suites(i),'tests',numel(res),'passed',nnz([res.Passed]), ...
        'failed',failed,'baseline_passed',b.passed,'equal_to_baseline',same);
    passed=passed && same;
end
end

%% U3
function [passed,detail]=u3(fx)
c=fx.ccfg; c.actuatorModel="second"; a=fx.acfg; a.actuatorModel="second";
nom=fx.nom; nom.actuator=fx.actuator;
fc=fx.fcfg; fc.actuatorModel="second"; fnom=fx.fnom; fnom.actuator=fx.actuator;
fixed=[]; anm=[]; anmF=[]; fus=[]; ks=fx.kArc-5:fx.kArc+14; diffs=zeros(numel(ks),2); modes=zeros(numel(ks),1);
controller_terminal_weight("reset"); anmpc_terminal_weight("reset"); fusion_mpc_terminal_weight("reset");
for i=1:numel(ks)
    [fb,theta]=recordedFeedback(fx,ks(i),c.Np);
    [u1,~,fixed]=controller_core_step(fb,theta,fixed,nom,c);
    [u2,o2,anm]=anmpc_core_step(fb,theta,anm,nom,a);
    [u3,~,anmF]=anmpc_core_step(fb,theta,anmF,fnom,fc);
    [u4,~,fus]=fusion_mpc_core_step(fb,theta,fus,fnom,fc);
    diffs(i,:)=[abs(u1-u2),abs(u3-u4)]; modes(i)=o2.nlMode;
end
detail.fixed_vs_anmpc_max_abs=max(diffs(:,1)); detail.fusion_vs_anmpc_max_abs=max(diffs(:,2));
detail.rti_ticks=nnz(modes); detail.ticks=numel(ks);
worst=0; rng(9,'twister');
for prefix=["controller","fusion_mpc"]
    lin=str2func(char(prefix+"_prediction_linearize")); stp=str2func(char(prefix+"_prediction_step"));
    cfg=c; nm=nom; if prefix=="fusion_mpc", cfg=fc; nm=fnom; end
    for i=1:10
        x=[.2*randn;.05*randn;.05*randn;.1*randn;.1*randn;.1*(2*rand-1)];
        u=x(5)+.03*(2*rand-1); kap=.1*randn; vx=.8+1.2*rand; th=nm.modelGain(:);
        [Ad,Bd]=lin(x,u,kap,th,vx,nm,cfg); h=1e-5; J=zeros(6,7);
        for j=1:6, e=zeros(6,1); e(j)=h; J(:,j)=(stp(x+e,u,kap,th,vx,nm,cfg)-stp(x-e,u,kap,th,vx,nm,cfg))/(2*h); end
        J(:,7)=(stp(x,u+h,kap,th,vx,nm,cfg)-stp(x,u-h,kap,th,vx,nm,cfg))/(2*h);
        worst=max(worst,max(abs([Ad Bd]-J),[],'all')/max(1,max(abs(J),[],'all')));
    end
end
detail.jacobian_max_relative=worst;
passed=detail.fixed_vs_anmpc_max_abs<=1e-12 && detail.fusion_vs_anmpc_max_abs<=1e-12 && worst<=1e-4;
end

%% U4
function [passed,detail]=u4(root)
S=unified_scenes(root); d=S.scenes{6}; a=d.row;
ctx=struct('tuning_set_id',"UNIFIED_FOUR_ALGORITHM_TEST_20261023",'candidate_id',"gentle_tracking", ...
    'phase',"NOMINAL_CANDIDATE",'weights',S.weights);
D=struct('enabled',true,'mode',"M4",'controller_authority',"MHE_MPC",'estimator_profile',"JOINT_PAPER", ...
    'arrival_penalty_mode',"joint",'stop_at_path_end',true,'input_reconstruction',"linear_measured", ...
    'curvature_reconstruction',"path_station",'published_state',"estimate");
F=struct('enabled',false,'mode',"M0");
good=struct('wn',2.217,'zeta',.565,'offset_deg',0);
ok='PFCS:FixedMpcRunner:PositiveScalar'; bad='PFCS:FixedMpcRunner:ActuatorParameters'; scope='PFCS:FixedMpcRunner:ActuatorScope';
c={};
s=F; s.mpc_actuator_model="second"; s.mpc_actuator_parameters=good;            c(end+1,:)={"fixed_second_with_parameters",s,ok};
s=F; s.mpc_actuator_model="second";                                            c(end+1,:)={"fixed_second_plant_nominal",s,ok};
s=F; s.mpc_actuator_model="second"; s.mpc_actuator_source="nominal";           c(end+1,:)={"fixed_source_rejected",s,scope};
s=F; s.actuator_identification=true;                                           c(end+1,:)={"fixed_identification_rejected",s,scope};
s=F; s.mpc_actuator_parameters=good;                                           c(end+1,:)={"fixed_parameters_without_model",s,bad};
s=D; s.mpc_actuator_model="first"; s.mpc_actuator_parameters=good;             c(end+1,:)={"joint_first_order",s,bad};
s=D; s.mpc_actuator_model="second"; s.mpc_actuator_parameters=rmfield(good,'zeta'); c(end+1,:)={"joint_missing_field",s,bad};
s=D; s.mpc_actuator_model="second"; q=good; q.extra=1; s.mpc_actuator_parameters=q;   c(end+1,:)={"joint_extra_field",s,bad};
s=D; s.mpc_actuator_model="second"; q=good; q.wn=5; s.mpc_actuator_parameters=q;      c(end+1,:)={"joint_wn_out_of_bounds",s,bad};
s=D; s.mpc_actuator_model="second"; q=good; q.offset_deg=4; s.mpc_actuator_parameters=q; c(end+1,:)={"joint_offset_out_of_bounds",s,bad};
s=D; s.mpc_actuator_model="second"; q=good; q.zeta=NaN; s.mpc_actuator_parameters=q;  c(end+1,:)={"joint_non_finite",s,bad};
s=D; s.mpc_actuator_model="second"; s.mpc_actuator_source="nominal"; s.mpc_actuator_parameters=good; c(end+1,:)={"joint_valid",s,ok};
% rhoCalpha=-1 is rejected right after option parsing and before any build,
% so a case that slipped through validation still cannot reach a simulation.
detail.cases={}; passed=true;
for i=1:size(c,1)
    try
        fixed_mpc_scenario_runner(d.path,a.speed_mps,"empty",a.sensor_profile_id,a.random_seed, ...
            struct('s',2,'ey',.4,'ePsi',0),struct('rhoCalpha',-1),a.requested_duration_s,ctx,c{i,2},[]);
        id="NO_ERROR";
    catch ME
        id=string(ME.identifier);
    end
    detail.cases{end+1}=struct('name',c{i,1},'expected',string(c{i,3}),'observed',id,'passed',id==string(c{i,3}));
    passed=passed && id==string(c{i,3});
end
fixed_mpc_scenario_runner("reset");
end
