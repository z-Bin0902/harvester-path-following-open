function summary=stage4_unit(root,out)
%STAGE4_UNIT Zero-Plant tests of docs/MHE_ACTUATOR_STAGE4_PROTOCOL.md.
%   U1 previous options bitwise equal to the snapshots (incl. stage-3 options)
%   U2 nine zero-Plant suites equal to the baseline
%   U3 steady_state_blend: limits equal steady_state / rate, stacks agree
%   U4 rate_rms_static identifier replay (183 records, K2/K4 starts)
%   U5 runner option validation for the new values (stops before any build)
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
summary=struct('passed',all(cellfun(@(r)r.passed,results)),'results',{results},'vehicle_trajectories',0,'conclusion_allowed',false);
fid=fopen(fullfile(out,'unit_summary_stage4.json'),'w'); assert(fid>=0);
fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true)); fclose(fid);
fprintf('UNIT4 passed=%d\n',summary.passed);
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
fx.pe=pe;
end

function [fb,theta]=feedback(fx,k,Np,vxOverride)
r=fx.D; s=r.logs.sensor.values; d=r.logs.controller.values;
prev=reference_preview(r.path,d(k,3),s(k,5),Np,r.refCfg);
fb=struct('e_y',d(k,1),'e_psi',d(k,2),'vy',s(k,6),'r',s(k,7),'delta',s(k,8), ...
    'deltaDot',(s(k,8)-s(max(k-1,1),8))/.2,'vx',s(k,5),'kappaPrev',prev.kappa,'enable',true);
theta=fx.nom.modelGain(:); e=r.logs.mhe.estimate.values(k,:).';
if e(2)>.5, fb.e_y=e(3); fb.e_psi=e(4); fb.vy=e(5); fb.r=e(6); theta=e(7:10); end
if nargin>3, fb.vx=vxOverride; end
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
c3=c2; c3.referenceModel="steady_state"; a3=a2; a3.referenceModel="steady_state";
cases={'controller_first',@controller_core_step,fx.ccfg,fx.nom; 'controller_second',@controller_core_step,c2,nom2; ...
    'controller_steady',@controller_core_step,c3,nom2; 'anmpc_first',@anmpc_core_step,fx.acfg,fx.nom; ...
    'anmpc_second',@anmpc_core_step,a2,nom2; 'anmpc_steady',@anmpc_core_step,a3,nom2};
for i=1:size(cases,1)
    mem=[]; seq={};
    for k=max(2,fx.kArc-25):fx.kArc+34
        [fb,theta]=feedback(fx,k,cases{i,3}.Np);
        [u0,out,mem]=cases{i,2}(fb,theta,mem,cases{i,4},cases{i,3});
        seq{end+1}={u0,rmfield(out,{'solveTime','timing'}),mem}; %#ok<AGROW>
    end
    o.(cases{i,1})=seq;
end
for gate=["range","rate_rms"]
    in=fx.idcfg; if gate=="rate_rms", in.gateMetric="rate_rms"; end
    cfg=mhe_actuator_identify("config",in); o.(sprintf('identifier_config_%s',gate))=cfg;
    for rec={fx.D,fx.A}
        r=rec{1}; u=r.logs.applied.values(:,1); uPrev=[0;u(1:end-1)]; s=mhe_actuator_identify("init",cfg); seq={};
        for k=1:numel(uPrev), [s,e]=mhe_actuator_identify("step",cfg,s,uPrev(k),r.logs.sensor.values(k,8)); seq{end+1}={s,e}; end %#ok<AGROW>
        o.(sprintf('identifier_%s_%d',gate,numel(uPrev)))=seq;
    end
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
nom2=fx.nom; nom2.actuator=fx.actuator;
make=@(base,ref)setfield(setfield(setfield(base,'actuatorModel',"second"),'referenceModel',ref),'referenceBlendSpeeds',[.8 2]); %#ok<SFLD>
cb=make(fx.ccfg,"steady_state_blend"); ab=make(fx.acfg,"steady_state_blend");
as=make(fx.acfg,"steady_state"); ar=make(fx.acfg,"rate");
k=fx.kArc+3; low=0; high=0; stacks=0;
for v=[.6 .8]
    [fb,theta]=feedback(fx,k,ab.Np,v); anmpc_terminal_weight("reset");
    u1=anmpc_core_step(fb,theta,[],nom2,ab); anmpc_terminal_weight("reset"); u2=anmpc_core_step(fb,theta,[],nom2,as);
    low=max(low,abs(u1-u2));
end
for v=[2 2.3]
    [fb,theta]=feedback(fx,k,ab.Np,v); anmpc_terminal_weight("reset");
    u1=anmpc_core_step(fb,theta,[],nom2,ab); anmpc_terminal_weight("reset"); u2=anmpc_core_step(fb,theta,[],nom2,ar);
    high=max(high,abs(u1-u2));
end
m1=[]; m2=[]; controller_terminal_weight("reset"); anmpc_terminal_weight("reset");
for i=1:20
    [fb,theta]=feedback(fx,fx.kArc-5+i,ab.Np,1.25);
    [u1,~,m1]=controller_core_step(fb,theta,m1,nom2,cb); [u2,~,m2]=anmpc_core_step(fb,theta,m2,nom2,ab);
    stacks=max(stacks,abs(u1-u2));
end
[fb,theta]=feedback(fx,k,ab.Np,1.25); anmpc_terminal_weight("reset");
mid=[anmpc_core_step(fb,theta,[],nom2,ar),anmpc_core_step(fb,theta,[],nom2,ab),anmpc_core_step(fb,theta,[],nom2,as)];
detail=struct('low_speed_vs_steady',low,'high_speed_vs_rate',high,'fixed_vs_anmpc',stacks, ...
    'command_at_1p25_rate_blend_steady_deg',rad2deg(mid));
passed=low<=1e-12 && high<=1e-12 && stacks<=1e-12;
end

%% U4
function [passed,detail]=u4(root,fx)
unified=fullfile(root,'results','unified_four_algorithm_20261023');
manifest=jsondecode(fileread(fullfile(unified,'manifest.json')));
in=fx.idcfg; in.gateMetric="rate_rms_static"; cfg=mhe_actuator_identify("config",in);
full=zeros(0,3); static=zeros(0,1);
for i=1:numel(manifest)
    z=load(fullfile(unified,sprintf('case_%03d',manifest(i).case_id),'run.mat'),'r'); r=z.r;
    [f,st]=replay(cfg,r); full=[full;f]; static=[static;st]; %#ok<AGROW>
end
inB=full(:,1)>=2.0 & full(:,1)<=2.5 & full(:,2)>=.45 & full(:,2)<=.70 & abs(full(:,3))<=.3;
detail.full_updates=size(full,1); detail.full_in_band=mean(inB);
detail.static_updates=numel(static); detail.static_within_half_deg=mean(abs(static)<=.5);
ok=detail.full_in_band>=.99 && detail.static_within_half_deg>=.95;
starts=struct('K2',[1.5 .9 0],'K4',[1.5 .9 1.5]); detail.starts={};
for name=["K2","K4"]
    v=starts.(name); c=fx.idcfg; c.wn=v(1); c.zeta=v(2); c.offset=deg2rad(v(3)); c.gateMetric="rate_rms_static";
    c=mhe_actuator_identify("config",c);
    for rec={fx.D,fx.A}
        [~,st,e]=replay(c,rec{1});
        item=struct('start',name,'ticks',size(rec{1}.logs.applied.values,1),'static_max_abs_deg',max([0;abs(st)]), ...
            'final_offset_deg',rad2deg(e(6)),'final_wn',e(3),'final_zeta',e(4));
        detail.starts{end+1}=item;
        ok=ok && item.static_max_abs_deg<=.5 && abs(item.final_offset_deg)<=.3;
    end
end
passed=ok;
end

function [full,static,e]=replay(cfg,r)
u=r.logs.applied.values(:,1); uPrev=[0;u(1:end-1)]; d=r.logs.sensor.values(:,8);
s=mhe_actuator_identify("init",cfg); last=s.params; full=zeros(0,3); static=zeros(0,1);
for k=1:numel(d)
    [s,e]=mhe_actuator_identify("step",cfg,s,uPrev(k),d(k));
    if s.ticksSinceUpdate==0
        if isequal(s.params(1:2),last(1:2)), static(end+1,1)=rad2deg(e(6)); %#ok<AGROW>
        else, full(end+1,:)=[e(3),e(4),rad2deg(e(6))]; end %#ok<AGROW>
        last=s.params;
    end
end
end

%% U5
function [passed,detail]=u5(root)
S=unified_scenes(root); d=S.scenes{6}; a=d.row;
ctx=struct('tuning_set_id',"UNIFIED_FOUR_ALGORITHM_TEST_20261023",'candidate_id',"gentle_tracking", ...
    'phase',"NOMINAL_CANDIDATE",'weights',S.weights);
D=struct('enabled',true,'mode',"M4",'controller_authority',"MHE_MPC",'estimator_profile',"JOINT_PAPER", ...
    'arrival_penalty_mode',"joint",'stop_at_path_end',true,'input_reconstruction',"linear_measured", ...
    'curvature_reconstruction',"path_station",'published_state',"estimate");
F=struct('enabled',false,'mode',"M0"); ok='PFCS:FixedMpcRunner:PositiveScalar';
c={};
s=F; s.mpc_reference_model="steady_state_blend";               c(end+1,:)={"fixed_blend",s,ok};
s=D; s.mpc_reference_model="steady_state_blend";               c(end+1,:)={"joint_blend",s,ok};
s=D; s.actuator_identification=true; s.mpc_actuator_model="second"; s.mpc_actuator_source="mhe"; ...
    s.actuator_identification_gate="rate_rms_static";          c(end+1,:)={"joint_static_gate",s,ok};
s=F; s.mpc_reference_model="blend";                            c(end+1,:)={"reference_invalid",s,'PFCS:FixedMpcRunner:ReferenceModel'};
s=D; s.actuator_identification=true; s.actuator_identification_gate="static"; c(end+1,:)={"gate_invalid",s,'PFCS:FixedMpcRunner:IdentificationGate'};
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
