function summary=stage3_unit(root,out)
%STAGE3_UNIT Zero-Plant tests of docs/MHE_ACTUATOR_STAGE3_PROTOCOL.md.
%   U1 options-off bitwise equality of the four modified files (snapshots)
%   U2 nine zero-Plant suites equal to the stage-2 baseline
%   U3 steady-state reference: residual, Fixed/ANMPC core equality
%   U4 identifier with the rate_rms gate replayed on 183 unified records
%   U5 runner option validation, stopping before any build
root=char(root); out=char(out); here=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','mhe_actuator_stage2'));
assert(strcmp(which('anmpc_core_step'),fullfile(root,'src','anmpc_core_step.m')));
P=jsondecode(fileread(fullfile(root,'results','mhe_actuator_stage2_20261024','peff_attempt_01','peff_summary.json')));
fx=fixtures(root,P.P_eff);
ids=["U1","U2","U3","U4","U5"];
handles={@()u1(root,here,fx),@()u2(root,P),@()u3(fx),@()u4(root,fx),@()u5(root)};
results=cell(1,5);
for i=1:5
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
summary=struct('passed',all(cellfun(@(r)r.passed,results)),'results',{results},'vehicle_trajectories',0, ...
    'conclusion_allowed',false);
fid=fopen(fullfile(out,'unit_summary_stage3.json'),'w'); assert(fid>=0);
fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true)); fclose(fid);
fprintf('UNIT3 passed=%d\n',summary.passed);
end

function fx=fixtures(root,pe)
z=load(fullfile(root,'results','unified_four_algorithm_20261023','case_024','run.mat'),'r'); fx.D=z.r;
z=load(fullfile(root,'results','unified_four_algorithm_20261023','case_023','run.mat'),'r'); fx.A=z.r;
S=unified_scenes(root); names=fieldnames(S.weights);
p=init_pfcs18_params(); p.plant.Calpha0=1.1*p.plant.Calpha0; fx.nom=anmpc_nominal_model(p);
fx.ccfg=controller_config(); fx.acfg=anmpc_config();
for j=1:numel(names), fx.ccfg.(names{j})=S.weights.(names{j}); fx.acfg.(names{j})=S.weights.(names{j}); end
fx.actuator=struct('wn',pe.wn,'zeta',pe.zeta,'offset',0,'rate',fx.acfg.rateMax);
d=fx.D.logs.controller.values; fx.kArc=find(abs(d(:,4))>1e-6,1);
fx.idcfg=struct('Ts',.2,'wn',fx.nom.steerWn,'zeta',fx.nom.steerZeta,'rate',fx.acfg.rateMax,'angleMax',fx.acfg.deltaSoftMax);
end

function [fb,theta]=feedback(fx,k,Np)
r=fx.D; s=r.logs.sensor.values; d=r.logs.controller.values;
prev=reference_preview(r.path,d(k,3),s(k,5),Np,r.refCfg);
fb=struct('e_y',d(k,1),'e_psi',d(k,2),'vy',s(k,6),'r',s(k,7),'delta',s(k,8), ...
    'deltaDot',(s(k,8)-s(max(k-1,1),8))/.2,'vx',s(k,5),'kappaPrev',prev.kappa,'enable',true);
theta=fx.nom.modelGain(:); e=r.logs.mhe.estimate.values(k,:).';
if e(2)>.5, fb.e_y=e(3); fb.e_psi=e(4); fb.vy=e(5); fb.r=e(6); theta=e(7:10); end
end

%% U1
function [passed,detail]=u1(root,here,fx)
before=fullfile(here,'source_before');
names={'controller_core_step','anmpc_core_step','mhe_actuator_identify','fixed_mpc_scenario_runner'};
addpath(before,'-begin'); clearAll(names); restore=onCleanup(@()leave(before,names));
for j=1:numel(names), assert(strcmp(which(names{j}),fullfile(before,[names{j} '.m']))); end
old=sequence(fx);
rmpath(before); clearAll(names);
for j=1:numel(names), assert(strcmp(which(names{j}),fullfile(root,'src',[names{j} '.m']))); end
new=sequence(fx);
detail=struct(); passed=true; f=fieldnames(new);
for j=1:numel(f), same=isequaln(old.(f{j}),new.(f{j})); detail.(f{j})=same; passed=passed && same; end
end

function leave(before,names)
if contains(path,before), rmpath(before); end
clearAll(names);
end

function clearAll(names)
for j=1:numel(names), clear(names{j}); end
clear controller_terminal_weight anmpc_terminal_weight
rehash path
end

function o=sequence(fx)
controller_terminal_weight("reset"); anmpc_terminal_weight("reset");
nom2=fx.nom; nom2.actuator=fx.actuator;
c2=fx.ccfg; c2.actuatorModel="second"; a2=fx.acfg; a2.actuatorModel="second";
cases={'controller_first',@controller_core_step,fx.ccfg,fx.nom; 'controller_second',@controller_core_step,c2,nom2; ...
    'anmpc_first',@anmpc_core_step,fx.acfg,fx.nom; 'anmpc_second',@anmpc_core_step,a2,nom2};
for i=1:size(cases,1)
    mem=[]; seq={};
    for k=max(2,fx.kArc-25):fx.kArc+34
        [fb,theta]=feedback(fx,k,cases{i,3}.Np);
        [u0,out,mem]=cases{i,2}(fb,theta,mem,cases{i,4},cases{i,3});
        seq{end+1}={u0,rmfield(out,{'solveTime','timing'}),mem}; %#ok<AGROW>
    end
    o.(cases{i,1})=seq;
end
cfg=mhe_actuator_identify("config",fx.idcfg); o.identifier_config=cfg;
for rec={fx.D,fx.A}
    r=rec{1}; u=r.logs.applied.values(:,1); uPrev=[0;u(1:end-1)]; s=mhe_actuator_identify("init",cfg); seq={};
    for k=1:numel(uPrev), [s,e]=mhe_actuator_identify("step",cfg,s,uPrev(k),r.logs.sensor.values(k,8)); seq{end+1}={s,e}; end %#ok<AGROW>
    o.(sprintf('identifier_%d',numel(uPrev)))=seq;
end
end

%% U2
function [passed,detail]=u2(root,P)
suites=stage2_suites(); passed=true; detail=struct('suites',{cell(1,numel(suites))});
for i=1:numel(suites)
    res=run(matlab.unittest.TestSuite.fromFile(fullfile(root,'tests',suites(i)+".m")));
    failed=string({res(~[res.Passed]).Name}); b=P.baseline_suites(i); if iscell(b), b=b{1}; end
    baseFailed=string(b.failed); if isempty(baseFailed), baseFailed=strings(1,0); end
    same=numel(res)==b.tests && nnz([res.Passed])==b.passed && isequal(sort(failed(:)),sort(baseFailed(:)));
    detail.suites{i}=struct('suite',suites(i),'tests',numel(res),'passed',nnz([res.Passed]),'equal_to_baseline',same);
    passed=passed && same;
end
end

%% U3
function [passed,detail]=u3(fx)
worst=0; failures=0; nom2=fx.nom; nom2.actuator=fx.actuator; a2=fx.acfg; a2.actuatorModel="second";
for second=[false true]
    for scale=[1 .6]
        for vx=[.8 1.25 2]
            for kap=[-1/5.2 -.1 0 .05 .1 1/5.2]
                th=scale*fx.nom.modelGain(:);
                if second, nm=nom2; cfg=a2; n=6; else, nm=fx.nom; cfg=fx.acfg; n=5; end
                [xs,ok]=anmpc_steady_reference(kap,th,vx,nm,cfg,n);
                if ~ok, failures=failures+1; continue; end
                x=xs; d=anmpc_nl_dynamics(x,xs(5),kap,th,vx,nm,cfg); worst=max(worst,max(abs(d(1:4))));
            end
        end
    end
end
[xs,~]=anmpc_steady_reference(1/5.2,fx.nom.modelGain(:),.8,fx.nom,fx.acfg,5);
detail.residual_max=worst; detail.unsolved=failures;
detail.heading_ref_R52_0p8_deg=rad2deg(xs(2));
detail.geometric_heading_deg=-rad2deg(atan((fx.nom.lc-fx.nom.lf)/5.2));
c=fx.ccfg; c.actuatorModel="second"; c.referenceModel="steady_state";
a=fx.acfg; a.actuatorModel="second"; a.referenceModel="steady_state";
m1=[]; m2=[]; diffs=zeros(20,1); refShift=zeros(20,1);
controller_terminal_weight("reset"); anmpc_terminal_weight("reset");
for i=1:20
    k=fx.kArc-5+i;
    [fb,theta]=feedback(fx,k,c.Np);
    [u1,~,m1]=controller_core_step(fb,theta,m1,nom2,c);
    [u2,~,m2]=anmpc_core_step(fb,theta,m2,nom2,a);
    diffs(i)=abs(u1-u2);
    a0=a; a0.referenceModel="rate"; [u3,~,~]=anmpc_core_step(fb,theta,m2,nom2,a0); refShift(i)=abs(u2-u3);
end
detail.fixed_vs_anmpc_max_abs=max(diffs); detail.reference_changes_command_max_deg=rad2deg(max(refShift));
passed=worst<=1e-10 && failures==0 && detail.fixed_vs_anmpc_max_abs<=1e-12 && detail.reference_changes_command_max_deg>0;
end

%% U4
function [passed,detail]=u4(root,fx)
unified=fullfile(root,'results','unified_four_algorithm_20261023');
manifest=jsondecode(fileread(fullfile(unified,'manifest.json')));
cfgIn=fx.idcfg; cfgIn.gateMetric="rate_rms"; cfg=mhe_actuator_identify("config",cfgIn);
full=zeros(0,3); offsetOnly=zeros(0,1); times=zeros(0,1);
for i=1:numel(manifest)
    z=load(fullfile(unified,sprintf('case_%03d',manifest(i).case_id),'run.mat'),'r'); r=z.r;
    u=r.logs.applied.values(:,1); uPrev=[0;u(1:end-1)]; d=r.logs.sensor.values(:,8);
    s=mhe_actuator_identify("init",cfg); last=s.params;
    for k=1:numel(d)
        watch=tic; [s,e]=mhe_actuator_identify("step",cfg,s,uPrev(k),d(k)); t=toc(watch);
        if s.ticksSinceUpdate==0
            times(end+1,1)=t; %#ok<AGROW>
            if isequal(s.params(1:2),last(1:2)), offsetOnly(end+1,1)=rad2deg(e(6)); %#ok<AGROW>
            else, full(end+1,:)=[e(3),e(4),rad2deg(e(6))]; end %#ok<AGROW>
            last=s.params;
        end
    end
end
inB=full(:,1)>=2.0 & full(:,1)<=2.5 & full(:,2)>=.45 & full(:,2)<=.70 & abs(full(:,3))<=.3;
detail.full_updates=size(full,1); detail.full_in_band=mean(inB);
detail.offset_only_updates=numel(offsetOnly); detail.offset_only_within_half_deg=mean(abs(offsetOnly)<=.5);
detail.update_time_ms=struct('median',1000*median(times),'p95',1000*prctile(times,95),'max',1000*max(times));
% K4 start values on the D record must end inside band B.
cfgK=fx.idcfg; cfgK.wn=1.5; cfgK.zeta=.9; cfgK.offset=deg2rad(1.5); cfgK.gateMetric="rate_rms";
cfgK=mhe_actuator_identify("config",cfgK); r=fx.D; u=r.logs.applied.values(:,1); uPrev=[0;u(1:end-1)];
s=mhe_actuator_identify("init",cfgK);
for k=1:numel(uPrev), [s,e]=mhe_actuator_identify("step",cfgK,s,uPrev(k),r.logs.sensor.values(k,8)); end
detail.k4_start_final=struct('wn',e(3),'zeta',e(4),'offset_deg',rad2deg(e(6)),'updates',e(10));
k4ok=e(3)>=2.0 && e(3)<=2.5 && e(4)>=.45 && e(4)<=.70 && abs(rad2deg(e(6)))<=.3;
passed=detail.full_in_band>=.99 && detail.offset_only_within_half_deg>=.95 && k4ok;
end

%% U5
function [passed,detail]=u5(root)
S=unified_scenes(root); d=S.scenes{6}; a=d.row;
ctx=struct('tuning_set_id',"UNIFIED_FOUR_ALGORITHM_TEST_20261023",'candidate_id',"gentle_tracking", ...
    'phase',"NOMINAL_CANDIDATE",'weights',S.weights);
D=struct('enabled',true,'mode',"M4",'controller_authority',"MHE_MPC",'estimator_profile',"JOINT_PAPER", ...
    'arrival_penalty_mode',"joint",'stop_at_path_end',true,'input_reconstruction',"linear_measured", ...
    'curvature_reconstruction',"path_station",'published_state',"estimate");
F=struct('enabled',false,'mode',"M0");
ok='PFCS:FixedMpcRunner:PositiveScalar';
c={};
s=F; s.mpc_reference_model="steady_state";                     c(end+1,:)={"fixed_steady_state",s,ok};
s=F; s.controller_calpha_scale=.6;                              c(end+1,:)={"fixed_calpha",s,ok};
s=D; s.controller_calpha_scale=.6; s.mpc_reference_model="steady_state"; c(end+1,:)={"joint_valid",s,ok};
s=D; s.actuator_identification=true; s.mpc_actuator_model="second"; s.mpc_actuator_source="mhe"; ...
    s.actuator_identification_gate="rate_rms";                  c(end+1,:)={"joint_gate_valid",s,ok};
s=F; s.controller_calpha_scale=0;                               c(end+1,:)={"calpha_zero",s,'PFCS:FixedMpcRunner:CalphaScale'};
s=F; s.controller_calpha_scale=5;                               c(end+1,:)={"calpha_large",s,'PFCS:FixedMpcRunner:CalphaScale'};
s=F; s.controller_calpha_scale=NaN;                             c(end+1,:)={"calpha_nan",s,'PFCS:FixedMpcRunner:CalphaScale'};
s=F; s.mpc_reference_model="foo";                               c(end+1,:)={"reference_invalid",s,'PFCS:FixedMpcRunner:ReferenceModel'};
s=D; s.actuator_identification_gate="rate_rms";                 c(end+1,:)={"gate_without_identification",s,'PFCS:FixedMpcRunner:IdentificationGate'};
s=D; s.actuator_identification=true; s.actuator_identification_gate="foo"; c(end+1,:)={"gate_invalid",s,'PFCS:FixedMpcRunner:IdentificationGate'};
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
