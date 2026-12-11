function report=stage1_unit_tests(root,out)
%STAGE1_UNIT_TESTS Zero-Plant checks U1-U4 and U6 of the stage-1 protocol.
% docs/MHE_ACTUATOR_IDENTIFICATION_PROTOCOL.md. No vehicle simulation:
%   U1 options-off bitwise equality of source_before and src on identical
%      deterministic inputs (ANMPC model/QP/core sequence, MHE runtime replay);
%   U2 existing zero-Plant suites;
%   U3 actuator identification on recorded commands (U6 timing collected here);
%   U4 opt-in second-order ANMPC: Jacobian, prediction replay, linear
%      closed-loop damping from the actual QP, QP feasibility on records.
% Inputs are the sealed unified-test records (cases 23 A, 24 D), read only.
root=char(root); out=char(out); here=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'src'));
assert(strcmp(which('anmpc_qp'),fullfile(root,'src','anmpc_qp.m')),'src must resolve first.');
if ~isfolder(out), mkdir(out); end
fx=fixtures(root);
ids=["U1","U2","U3","U4"]; handles={@u1,@u2,@u3,@u4}; results=cell(1,5);
for i=1:4
    watch=tic;
    try
        [passed,detail]=handles{i}(root,here,fx);
        rec=struct('id',ids(i),'passed',passed,'detail',detail,'error',"");
    catch ME
        rec=struct('id',ids(i),'passed',false,'detail',struct(), ...
            'error',string(getReport(ME,'extended','hyperlinks','off')));
    end
    rec.seconds=toc(watch); results{i}=rec;
    fprintf('%s passed=%d (%.1f s)\n',ids(i),rec.passed,rec.seconds);
    if strlength(rec.error)>0, fprintf(2,'%s\n',rec.error); end
end
timing=struct();
if isfield(results{3}.detail,'timing'), timing=results{3}.detail.timing; end
results{5}=struct('id',"U6",'passed',true,'detail',timing,'error',"",'seconds',0);
report=struct('protocol',"docs/MHE_ACTUATOR_IDENTIFICATION_PROTOCOL.md", ...
    'all_passed',all(cellfun(@(r)r.passed,results(1:4))),'vehicle_trajectories',0, ...
    'results',{results},'conclusion_allowed',false);
fid=fopen(fullfile(out,'unit_summary.json'),'w'); assert(fid>=0);
cleanup=onCleanup(@()fclose(fid));
fprintf(fid,'%s\n',jsonencode(report,PrettyPrint=true));
fprintf('UNIT all_passed=%d\n',report.all_passed);
end

%% Fixtures
function fx=fixtures(root)
base=fullfile(root,'results','unified_four_algorithm_20261023');
z=load(fullfile(base,'case_024','run.mat'),'r'); fx.D=z.r;
z=load(fullfile(base,'case_023','run.mat'),'r'); fx.A=z.r;
z=load(fullfile(root,'results','frozen_fusion_mhe_evidence_20261021','prepared.mat'),'declarations');
fx.weights=z.declarations{2}.weights;
p=init_pfcs18_params(); p.plant.Calpha0=1.1*p.plant.Calpha0;   % matrix platform
fx.plant=p.plant; fx.nom=anmpc_nominal_model(p);
c=anmpc_config(); names=fieldnames(fx.weights);
for j=1:numel(names), c.(names{j})=fx.weights.(names{j}); end
fx.ccfg=c;
fx.second=c; fx.second.actuatorModel="second";
fx.actuator=struct('wn',fx.nom.steerWn,'zeta',fx.nom.steerZeta,'offset',0,'rate',c.rateMax);
fx.scfg=sensor_config("SENS-IDEAL-SYNC");
assert(max(abs(fx.D.meta.mhe_joint_config.theta0(:)-fx.nom.modelGain(:)))<1e-12, ...
    'Matrix-platform theta0 differs from the D record.');
d=fx.D.logs.controller.values; fx.kArc=find(abs(d(:,4))>1e-6,1);
assert(~isempty(fx.kArc),'No bend in the D record.');
end

function [fb,theta]=recordedFeedback(fx,r,k,useEstimate)
% Controller inputs at tick k rebuilt from a record (no Plant).
s=r.logs.sensor.values; d=r.logs.controller.values;
prev=reference_preview(r.path,d(k,3),s(k,5),fx.ccfg.Np,r.refCfg);
fb=struct('e_y',d(k,1),'e_psi',d(k,2),'vy',s(k,6),'r',s(k,7),'delta',s(k,8), ...
    'deltaDot',(s(k,8)-s(max(k-1,1),8))/fx.ccfg.Ts,'vx',s(k,5), ...
    'kappaPrev',prev.kappa,'enable',true);
theta=fx.nom.modelGain(:);
if useEstimate && isfield(r.logs,'mhe')
    e=r.logs.mhe.estimate.values(k,:).';
    if e(2)>.5
        fb.e_y=e(3); fb.e_psi=e(4); fb.vy=e(5); fb.r=e(6); theta=e(7:10);
    end
end
end

%% U1 options-off bitwise equality
function [passed,detail]=u1(root,here,fx)
before=fullfile(here,'source_before');
names={'anmpc_core_step','anmpc_nl_dynamics','anmpc_prediction_linearize', ...
    'anmpc_prediction_step','anmpc_qp','anmpc_sfun','fixed_mpc_scenario_runner', ...
    'mhe_joint_runtime','mhe_joint_sfun'};
addpath(before,'-begin'); clearFunctions(names);
restore=onCleanup(@()leaveBefore(before,names));
for j=1:numel(names)
    assert(strcmp(which(names{j}),fullfile(before,[names{j} '.m'])),'Snapshot does not shadow %s.',names{j});
end
old=u1Sequence(fx);
rmpath(before); clearFunctions(names);
for j=1:numel(names)
    assert(strcmp(which(names{j}),fullfile(root,'src',[names{j} '.m'])),'src does not resolve %s.',names{j});
end
new=u1Sequence(fx);
parts=fieldnames(new); detail=struct(); passed=true;
for j=1:numel(parts)
    same=isequaln(old.(parts{j}),new.(parts{j}));
    detail.(parts{j})=struct('bitwise_equal',same,'max_abs_difference',maxDifference(old.(parts{j}),new.(parts{j})));
    passed=passed && same;
end
detail.core_modes=new.coreModes; detail.mhe_replay_vs_record_max_abs=new.mheRecordDifference;
detail.excluded_fields="core: solveTime,timing; qp: qpAssemblyTime,quadprogTime,qpTotalTime,warmStartBuildTime,solverOutput.wallclocktime; mhe diagnostic: solveTimeMs(7),deadlineExceeded(8)";
end

function leaveBefore(before,names)
if contains(path,before), rmpath(before); end
clearFunctions(names);
end

function clearFunctions(names)
for j=1:numel(names), clear(names{j}); end
clear anmpc_terminal_weight
rehash path
end

function o=u1Sequence(fx)
anmpc_terminal_weight("reset");
rng(20261023,'twister'); n=12; c=fx.ccfg;
X=[.3*randn(4,n);.2*randn(1,n)]; U=.3*randn(1,n); K=.15*randn(1,n); V=.5+2*rand(1,n);
TH=fx.nom.modelGain(:).*(1+.3*randn(4,n));
X(:,1)=[0;0;0;0;c.deltaSoftMax]; U(1)=c.uMax;             % saturation kinks included
for i=1:n
    o.dynamics{i}=anmpc_nl_dynamics(X(:,i),U(i),K(i),TH(:,i),V(i),fx.nom,c);
    o.step{i}=anmpc_prediction_step(X(:,i),U(i),K(i),TH(:,i),V(i),fx.nom,c);
    [a,b,w]=anmpc_prediction_linearize(X(:,i),U(i),K(i),TH(:,i),V(i),fx.nom,c);
    o.linearize{i}={a,b,w};
end
% Core-step sequence over straight and bend ticks of the D record (LTV and RTI).
mem=[]; ks=max(2,fx.kArc-25):fx.kArc+34; o.coreModes=zeros(1,numel(ks));
for i=1:numel(ks)
    [fb,theta]=recordedFeedback(fx,fx.D,ks(i),true);
    [u0,out,mem]=anmpc_core_step(fb,theta,mem,fx.nom,c);
    o.core{i}={u0,rmfield(out,{'solveTime','timing'}),mem};
    o.coreModes(i)=out.nlMode;
end
% Direct QP call with a warm start.
[fb,theta]=recordedFeedback(fx,fx.D,fx.kArc,true);
x0=[fb.e_y;fb.e_psi;fb.vy;fb.r;fb.delta]; Np=c.Np;
Ad=zeros(5,5,Np); Bd=zeros(5,Np); wd=zeros(5,Np);
for k=1:Np
    [Ad(:,:,k),Bd(:,k),wd(:,k)]=anmpc_prediction_linearize(x0,0,fb.kappaPrev(k),theta,fb.vx,fx.nom,c);
end
xref=zeros(5,Np); xref(4,:)=fb.vx*fb.kappaPrev(1:Np);
[AdT,BdT]=anmpc_prediction_linearize(zeros(5,1),0,0,theta,fb.vx,fx.nom,c);
P=anmpc_terminal_weight(AdT,BdT,diag([c.qEy,c.qEpsi,c.qVy,c.qR,c.qDelta]),c.rTerminalInput);
z0=[linspace(.01,.05,c.Nc).';0;0;0];
sol=anmpc_qp(x0,Ad,Bd,wd,xref,P,.02,z0,c);
o.qp=rmfield(sol,{'qpAssemblyTime','quadprogTime','qpTotalTime','warmStartBuildTime'});
if isfield(o.qp.solverOutput,'wallclocktime')     % quadprog timing (attempt-1 test fix)
    o.qp.solverOutput=rmfield(o.qp.solverOutput,'wallclocktime');
end
% MHE runtime replay of 40 recorded ticks (D options), timing fields zeroed.
r=fx.D; cfg=r.meta.mhe_joint_config; m=mhe_joint_runtime("init",cfg);
o.mheRecordDifference=0;
for k=1:40
    t=r.logs.sensor.t(k);
    assert(abs(r.logs.mhe.arrivals.t(k)-t)<1e-9,'Arrival log misaligned.');
    [m,e,d]=mhe_joint_runtime("step",cfg,m,t,r.logs.sensor.values(k,:).', ...
        r.logs.mhe.arrivals.values(k,:).',r.path,r.refCfg,fx.scfg);
    d(7:8)=0;
    o.mhe{k}={mhe_joint_runtime("pack",cfg,m),e,d};
    o.mheRecordDifference=max(o.mheRecordDifference,max(abs(e.'-r.logs.mhe.estimate.values(k,:))));
end
end

function d=maxDifference(a,b)
% Largest absolute numeric difference over matching leaves (NaN if shapes differ).
d=0;
if iscell(a) && iscell(b) && isequal(size(a),size(b))
    for i=1:numel(a), d=max(d,maxDifference(a{i},b{i})); end
elseif isstruct(a) && isstruct(b) && isequal(size(a),size(b)) && isequal(sort(fieldnames(a)),sort(fieldnames(b)))
    f=fieldnames(a);
    for i=1:numel(a), for j=1:numel(f), d=max(d,maxDifference(a(i).(f{j}),b(i).(f{j}))); end, end
elseif (isnumeric(a) || islogical(a)) && (isnumeric(b) || islogical(b)) && isequal(size(a),size(b))
    x=double(a(:))-double(b(:)); x=x(~(isnan(double(a(:))) & isnan(double(b(:)))));
    if ~isempty(x), d=max(d,max(abs(x))); end
elseif ~isequaln(a,b)
    d=NaN;
end
end

%% U2 existing zero-Plant suites
function [passed,detail]=u2(root,~,~)
suites=["mheJointEstimatorTest","mheRuntimeContractTest","mheSensitiveJacobianTest", ...
    "anmpcIndependentControllerTest","fusionSharedRlInterfaceTest"];
passed=true; detail=struct('suites',{cell(1,numel(suites))});
for i=1:numel(suites)
    suite=matlab.unittest.TestSuite.fromFile(fullfile(root,'tests',suites(i)+".m"));
    res=run(suite);
    failed=string({res(~[res.Passed]).Name});
    detail.suites{i}=struct('suite',suites(i),'tests',numel(res),'passed',nnz([res.Passed]), ...
        'failed',failed);
    passed=passed && all([res.Passed]);
end
end

%% U3 actuator identification (and U6 timing)
function [passed,detail]=u3(~,~,fx)
cfg=mhe_actuator_identify("config",struct('Ts',fx.ccfg.Ts,'wn',fx.nom.steerWn, ...
    'zeta',fx.nom.steerZeta,'rate',fx.ccfg.rateMax,'angleMax',fx.ccfg.deltaSoftMax));
s0=mhe_actuator_identify("init",cfg);
assert(isequaln(mhe_actuator_identify("unpack",cfg,mhe_actuator_identify("pack",cfg,s0)),s0),'Pack round trip.');
records=struct('name',{"D_case24","A_case23"},'r',{fx.D,fx.A});
truthA=[2.2;.6;deg2rad(.8)]; times=zeros(0,1); cases={}; passed=true;
for q=1:2
    r=records(q).r; uApplied=r.logs.applied.values(:,1); measured=r.logs.sensor.values(:,8);
    assert(numel(uApplied)==numel(measured),'Applied and sensor logs differ in length.');
    uPrev=[0;uApplied(1:end-1)];                      % unit delay, IC 0
    % (a) MPC structure, non-nominal parameters
    delta=[measured(1);mhe_actuator_identify("simulate",cfg,truthA,uPrev(2:end),measured(1),0)];
    [est,t]=identify(cfg,uPrev,delta); times=[times;t]; %#ok<AGROW>
    ok=est.valid && abs(est.wn/truthA(1)-1)<=.05 && abs(est.zeta-truthA(2))<=.05 && ...
        abs(est.offsetDeg-rad2deg(truthA(3)))<=.1;
    cases{end+1}=caseRecord(records(q).name+"_a_mpc_structure",truthA,est,ok); passed=passed&&ok; %#ok<AGROW>
    % (b) Plant structure: nominal, wn 1.6, offset 1.5 deg
    variants={fx.nom.steerWn,0,[2.2 3.0],"b_plant_nominal"; 1.6,0,[1.3 1.9],"b_plant_wn_1p6"; ...
        fx.nom.steerWn,deg2rad(1.5),[2.2 3.0],"b_plant_offset_1p5deg"};
    for v=1:size(variants,1)
        delta=plantChain(fx.plant,variants{v,1},variants{v,2},uPrev,measured(1),cfg.Ts);
        [est,t]=identify(cfg,uPrev,delta); times=[times;t]; %#ok<AGROW>
        band=variants{v,3};
        ok=est.valid && est.wn>=band(1) && est.wn<=band(2) && abs(est.offsetDeg-rad2deg(variants{v,2}))<=.2;
        cases{end+1}=caseRecord(records(q).name+"_"+variants{v,4}, ...
            [variants{v,1};fx.nom.steerZeta;variants{v,2}],est,ok); passed=passed&&ok; %#ok<AGROW>
    end
    % (c) recorded steering angle of the Plant
    [est,t]=identify(cfg,uPrev,measured); times=[times;t]; %#ok<AGROW>
    ok=est.valid && est.wn>=2.2 && est.wn<=3.0 && abs(est.offsetDeg)<=.2;
    cases{end+1}=caseRecord(records(q).name+"_c_recorded_angle",[NaN;NaN;0],est,ok); passed=passed&&ok; %#ok<AGROW>
end
% (d) flat command: no update
uFlat=deg2rad(.5)*ones(100,1);
delta=[0;mhe_actuator_identify("simulate",cfg,[fx.nom.steerWn;fx.nom.steerZeta;0],uFlat(2:end),0,0)];
[est,t]=identify(cfg,uFlat,delta); times=[times;t];
ok=~est.valid && est.updates==0;
cases{end+1}=caseRecord("d_flat_command",[NaN;NaN;NaN],est,ok); passed=passed&&ok;
detail.cases=cases;
detail.timing=struct('attempts',numel(times),'median_ms',1000*median(times), ...
    'p95_ms',1000*prctile(times,95),'max_ms',1000*max(times));
end

function [est,attempts]=identify(cfg,uPrev,delta)
s=mhe_actuator_identify("init",cfg); attempts=zeros(0,1); history=zeros(0,6);
for k=1:numel(delta)
    % Same gate as the identifier: after this step count-1 equals s.count.
    attempt=min(s.count,cfg.windowTicks)>=cfg.minTicks && mod(s.count,cfg.updateEvery)==0;
    watch=tic;
    [s,e]=mhe_actuator_identify("step",cfg,s,uPrev(k),delta(k));
    if attempt && s.excitation>=cfg.minCommandRange, attempts(end+1,1)=toc(watch); end %#ok<AGROW>
    if s.ticksSinceUpdate==0   % report-only update history: tick, wn, zeta, offset, excitation, fit
        history(end+1,:)=[k,e(3),e(4),rad2deg(e(6)),e(8),e(7)]; %#ok<AGROW>
    end
end
names=mhe_actuator_output_schema().estimateNames;
for j=1:numel(names), est.(names{j})=e(j); end
est.valid=e(2)>.5; est.offsetDeg=rad2deg(e(6)); est.history=history;
end

function c=caseRecord(name,truth,est,ok)
c=struct('name',name,'truth_wn',truth(1),'truth_zeta',truth(2),'truth_offset_deg',rad2deg(truth(3)), ...
    'valid',est.valid,'wn',est.wn,'zeta',est.zeta,'offset_deg',est.offsetDeg, ...
    'fit_rms_deg',est.fitRmsDeg,'updates',est.updates,'passed',ok, ...
    'history_tick_wn_zeta_offsetdeg_excitationdeg_fitdeg',est.history);
end

function delta=plantChain(p,wn,offset,uPrev,delta0,Ts)
% Plant steering chain (play-like lag, second order, slew/angle limits),
% 1 ms explicit Euler; sampled at tick ends. Test generator only.
h=1e-3; steps=round(Ts/h); z=delta0; d=delta0; w=0;
delta=zeros(numel(uPrev),1); delta(1)=delta0;
for k=2:numel(uPrev)
    u=min(max(uPrev(k)+offset,-p.deltaMax),p.deltaMax);
    for j=1:steps
        e=u-z; z=z+h*p.hysteresisRate*sign(e)*max(abs(e)-p.hysteresisHalfWidth,0);
        acc=wn^2*(z-d)-2*p.steerZeta*wn*w;
        if (w>=p.deltaRateMax && acc>0) || (w<=-p.deltaRateMax && acc<0), acc=0; end
        w=min(max(w+h*acc,-p.deltaRateMax),p.deltaRateMax); d=d+h*w;
        if abs(d)>p.deltaMax, d=sign(d)*p.deltaMax; w=0; end
    end
    delta(k)=d;
end
end

%% U4 second-order ANMPC
function [passed,detail]=u4(~,~,fx)
c=fx.second; nom=fx.nom; nom.actuator=fx.actuator; nom.actuator.offset=deg2rad(.5);
% (1) Jacobian against independent one-sided-step differences
rng(7,'twister'); worst=0;
for i=1:10
    x=[.2*randn;.05*randn;.05*randn;.1*randn;.1*randn;.1*(2*rand-1)];
    u=x(5)+.03*(2*rand-1); kap=.1*randn; vx=.8+1.2*rand; th=nom.modelGain(:);
    [Ad,Bd,wd]=anmpc_prediction_linearize(x,u,kap,th,vx,nom,c);
    assert(isequal(size(Ad),[6 6]) && isequal(size(Bd),[6 1]) && isequal(size(wd),[6 1]));
    h=1e-5; J=zeros(6,7); f=@(xx,uu)anmpc_prediction_step(xx,uu,kap,th,vx,nom,c);
    for j=1:6, e=zeros(6,1); e(j)=h; J(:,j)=(f(x+e,u)-f(x-e,u))/(2*h); end
    J(:,7)=(f(x,u+h)-f(x,u-h))/(2*h);
    worst=max(worst,max(abs([Ad Bd]-J),[],'all')/max(1,max(abs(J),[],'all')));
end
detail.jacobian=struct('max_relative_difference',worst,'passed',worst<=1e-4);
% (2) 2.6 s lateral prediction replay on the 2.0 m/s bend
detail.prediction=predictionReplay(fx);
% (3) linear closed-loop damping from the actual QP gains
detail.damping=dampingStudy(fx);
% (4) QP feasibility on 50 recorded ticks
detail.feasibility=feasibility(fx);
passed=detail.jacobian.passed && detail.prediction.passed && detail.damping.passed && detail.feasibility.passed;
end

function o=predictionReplay(fx)
r=fx.D; N=size(r.logs.controller.values,1); H=fx.ccfg.Np; u=r.logs.applied.values(:,1);
kap=r.logs.controller.values(:,4); ey=r.logs.controller.values(:,1);
first=nan(N,2); second=nan(N,2); third=nan(N,2); inArc=false(N,1);
nom2=fx.nom; nom2.actuator=fx.actuator;
% Report only (in-sample): effective parameters identified on this record's angle.
cfgId=mhe_actuator_identify("config",struct('Ts',fx.ccfg.Ts,'wn',fx.nom.steerWn, ...
    'zeta',fx.nom.steerZeta,'rate',fx.ccfg.rateMax,'angleMax',fx.ccfg.deltaSoftMax));
est=identify(cfgId,[0;u(1:end-1)],r.logs.sensor.values(:,8));
nom3=fx.nom; nom3.actuator=struct('wn',est.wn,'zeta',est.zeta,'offset',deg2rad(est.offsetDeg),'rate',fx.ccfg.rateMax);
for k=2:N-H
    [fb,theta]=recordedFeedback(fx,r,k,true);
    x1=[fb.e_y;fb.e_psi;fb.vy;fb.r;fb.delta]; x2=[x1;fb.deltaDot]; x3=x2;
    for j=1:H
        x1=anmpc_prediction_step(x1,u(k+j-1),fb.kappaPrev(j),theta,fb.vx,fx.nom,fx.ccfg);
        x2=anmpc_prediction_step(x2,u(k+j-1),fb.kappaPrev(j),theta,fb.vx,nom2,fx.second);
        x3=anmpc_prediction_step(x3,u(k+j-1),fb.kappaPrev(j),theta,fb.vx,nom3,fx.second);
    end
    measuredDelta=r.logs.sensor.values(k+H,8);
    first(k,:)=[x1(1)-ey(k+H),x1(5)-measuredDelta]; second(k,:)=[x2(1)-ey(k+H),x2(5)-measuredDelta];
    third(k,:)=[x3(1)-ey(k+H),x3(5)-measuredDelta];
    inArc(k)=any(abs(kap(k:k+H))>1e-6);
end
rms=@(v)sqrt(mean(v.^2));
o.identified_parameters=nom3.actuator; o.identified_ey_rmse_m=rms(third(inArc,1));
o.identified_delta_rmse_deg=rad2deg(rms(third(inArc,2)));
o.arc_ticks=nnz(inArc);
o.first_ey_rmse_m=rms(first(inArc,1)); o.second_ey_rmse_m=rms(second(inArc,1));
o.first_delta_rmse_deg=rad2deg(rms(first(inArc,2))); o.second_delta_rmse_deg=rad2deg(rms(second(inArc,2)));
all_=~isnan(first(:,1));
o.all_first_ey_rmse_m=rms(first(all_,1)); o.all_second_ey_rmse_m=rms(second(all_,1));
o.ratio=o.second_ey_rmse_m/o.first_ey_rmse_m; o.passed=o.ratio<=.8;
end

function o=dampingStudy(fx)
speeds=[.8 1.25 2]; plantWn=[fx.nom.steerWn 1.6]; rows={};
for v=speeds
    [k1,ku1]=gains(fx,v,false); [k2,ku2]=gains(fx,v,true);
    for w=plantWn
        [z1,r1]=closedLoop(fx,v,w,k1,ku1,false); [z2,r2]=closedLoop(fx,v,w,k2,ku2,true);
        rows{end+1}=struct('speed_mps',v,'plant_wn',w,'first_damping',z1,'first_radius',r1, ...
            'second_damping',z2,'second_radius',r2,'first_gain',k1,'first_lastU_gain',ku1, ...
            'second_gain',k2,'second_lastU_gain',ku2); %#ok<AGROW>
    end
end
o.rows=rows;
nominal2=rows{5}; assert(nominal2.speed_mps==2 && nominal2.plant_wn==fx.nom.steerWn);
o.first_2mps=nominal2.first_damping; o.second_2mps=nominal2.second_damping;
o.passed=abs(o.first_2mps-.229)<=.05 && o.second_2mps>=.40;
end

function [K,Ku]=gains(fx,v,second)
% Finite-difference gains of the actual core step about the straight-line origin.
c=fx.ccfg; nom=fx.nom;
if second, c=fx.second; nom.actuator=fx.actuator; end
names={'e_y','e_psi','vy','r','delta','deltaDot'}; n=5+double(second); h=1e-3;
base=struct('e_y',0,'e_psi',0,'vy',0,'r',0,'delta',0,'deltaDot',0,'vx',v, ...
    'kappaPrev',zeros(1,c.Np+1),'enable',true);
u=@(fb,lastU)anmpc_core_step(fb,nom.modelGain(:),struct('plan',zeros(c.Np,1),'lastU',lastU, ...
    'failCount',0,'z0',[],'fault',false),nom,c);
K=zeros(1,n);
for j=1:n
    p=base; p.(names{j})=h; m=base; m.(names{j})=-h;
    K(j)=(u(p,0)-u(m,0))/(2*h);
end
Ku=(u(base,h)-u(base,-h))/(2*h);
end

function [zmin,radius]=closedLoop(fx,v,wn,K,Ku,second)
% Linear plant on a straight line: vehicle block of the ANMPC model at the
% matrix theta, plus the Plant actuator chain (play lag, second order).
c=fx.ccfg; p=fx.plant; h=1e-7; x0=zeros(5,1); Av=zeros(4,5);
for j=1:5
    e=zeros(5,1); e(j)=h;
    df=anmpc_nl_dynamics(x0+e,0,0,fx.nom.modelGain(:),v,fx.nom,c)- ...
        anmpc_nl_dynamics(x0-e,0,0,fx.nom.modelGain(:),v,fx.nom,c);
    Av(:,j)=df(1:4)/(2*h);
end
A=zeros(7); B=zeros(7,1);                       % [ey epsi vy r z delta deltaDot]
A(1:4,1:4)=Av(:,1:4); A(1:4,6)=Av(:,5);
A(5,5)=-p.hysteresisRate; B(5)=p.hysteresisRate;
A(6,7)=1; A(7,5)=wn^2; A(7,6)=-wn^2; A(7,7)=-2*p.steerZeta*wn;
M=expm([A B;zeros(1,8)]*c.Ts); F=M(1:7,1:7); G=M(1:7,8);
measured=[1 2 3 4 6];
if second
    % u = K(1:5) x_meas + K(6) (delta-deltaPrev)/Ts + Ku uPrev; state [p; uPrev; deltaPrev]
    L=zeros(1,9); L(measured)=K(1:5); L(6)=L(6)+K(6)/c.Ts; L(9)=-K(6)/c.Ts; L(8)=Ku;
    Acl=zeros(9); Acl(1:7,1:7)=F; Acl(1:7,:)=Acl(1:7,:)+G*L; Acl(8,:)=L; Acl(9,6)=1;
else
    L=zeros(1,8); L(measured)=K; L(8)=Ku;
    Acl=zeros(8); Acl(1:7,1:7)=F; Acl(1:7,:)=Acl(1:7,:)+G*L; Acl(8,:)=L;
end
lambda=eig(Acl); radius=max(abs(lambda));
osc=lambda(abs(imag(lambda))>1e-6);
zmin=min(-log(abs(osc))./hypot(log(abs(osc)),angle(osc)));
end

function o=feasibility(fx)
r=fx.D; ks=max(2,fx.kArc-10):fx.kArc+39; N=size(r.logs.controller.values,1);
ks=ks(ks<=N); assert(numel(ks)==50,'Fewer than 50 ticks available.');
nom=fx.nom; nom.actuator=fx.actuator; c=fx.second; mem=[];
exitflags=zeros(1,50); modes=zeros(1,50); commands=zeros(1,50); steps=zeros(1,50); last=0;
for i=1:50
    [fb,theta]=recordedFeedback(fx,r,ks(i),true);
    [u0,out,mem]=anmpc_core_step(fb,theta,mem,nom,c);
    exitflags(i)=out.exitflag; modes(i)=out.nlMode; commands(i)=u0; steps(i)=abs(u0-last); last=u0;
end
o.ticks=[ks(1) ks(end)]; o.rti_ticks=nnz(modes); o.exitflag_one=nnz(exitflags==1);
o.max_abs_command_deg=rad2deg(max(abs(commands)));
o.max_step_deg=rad2deg(max(steps(2:end)));
o.passed=all(exitflags==1) && max(abs(commands))<=c.uMax+1e-12 && ...
    max(steps(2:end))<=c.rateMax*c.Ts+1e-9;
end
