function summary=residual_unit(root,out)
%RESIDUAL_UNIT Zero-Plant tests of the B1 platform (docs/RESIDUAL_FUSION_B1_PROTOCOL.md).
%   U1 fusion_mpc_core_step legacy options bitwise equal to the snapshot
%   U2 fusion vs ANMPC core with the blended reference agree
%   U3 runtime on recorded sensor/MHE data: zero actor = base, limits, packing
%   U4 TD3: weight extraction, zero actor, finite updates, critic fit
%   U5 three affected suites equal to the stage-2 baseline
root=char(root); out=char(out); here=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'src'),here,fullfile(root,'tests','unified_four_algorithm_20261023'));
assert(strcmp(which('fusion_mpc_core_step'),fullfile(root,'src','fusion_mpc_core_step.m')));
ids=["U1","U2","U3","U4","U5"]; f={@()u1(root,here),@()u2(root),@()u3(root),@()u4(),@()u5(root)};
results=cell(1,5);
for i=1:5
    w=tic;
    try, [p,d]=f{i}(); r=struct('id',ids(i),'passed',p,'detail',d,'error',"");
    catch ME, r=struct('id',ids(i),'passed',false,'detail',struct(),'error',string(getReport(ME,'extended','hyperlinks','off'))); end
    r.seconds=toc(w); results{i}=r; fprintf('%s passed=%d (%.1f s)\n',ids(i),r.passed,r.seconds);
    if strlength(r.error)>0, fprintf(2,'%s\n',r.error); end
end
summary=struct('passed',all(cellfun(@(r)r.passed,results)),'results',{results},'vehicle_trajectories',0);
fid=fopen(fullfile(out,'unit_summary_b1.json'),'w'); fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true)); fclose(fid);
fprintf('UNITB1 passed=%d\n',summary.passed);
end

function [fb,theta]=feedback(D,k,Np,nom,vx)
s=D.logs.sensor.values; d=D.logs.controller.values;
prev=reference_preview(D.path,d(k,3),s(k,5),Np,D.refCfg);
fb=struct('e_y',d(k,1),'e_psi',d(k,2),'vy',s(k,6),'r',s(k,7),'delta',s(k,8), ...
    'deltaDot',(s(k,8)-s(max(k-1,1),8))/.2,'vx',s(k,5),'kappaPrev',prev.kappa,'enable',true);
if nargin>4, fb.vx=vx; end
theta=nom.modelGain(:);
end

function [passed,detail]=u1(root,here)
z=load(fullfile(root,'results','unified_four_algorithm_20261023','case_024','run.mat'),'r'); D=z.r;
S=unified_scenes(root); [c0,~,~]=fusion_shared_rl_scenario_runner('matrix_configuration',S.scenes{6},"FUSION",900);
cfgs={c0.mpc}; c2=c0.mpc; c2.actuatorModel="second"; cfgs{2}=c2;
nom2=c0.nom; nom2.actuator=struct('wn',2.217,'zeta',.565,'offset',0,'rate',c0.mpc.rateMax); noms={c0.nom,nom2};
before=fullfile(here,'source_before'); addpath(before,'-begin'); clear fusion_mpc_core_step fusion_mpc_terminal_weight; rehash path
assert(strcmp(which('fusion_mpc_core_step'),fullfile(before,'fusion_mpc_core_step.m')));
old=seq(D,cfgs,noms); rmpath(before); clear fusion_mpc_core_step fusion_mpc_terminal_weight; rehash path
assert(strcmp(which('fusion_mpc_core_step'),fullfile(root,'src','fusion_mpc_core_step.m')));
new=seq(D,cfgs,noms); passed=isequaln(old,new); detail=struct('bitwise_equal',passed);
end

function o=seq(D,cfgs,noms)
fusion_mpc_terminal_weight("reset"); kArc=find(abs(D.logs.controller.values(:,4))>1e-6,1); o={};
for i=1:2
    mem=[];
    for k=kArc-25:kArc+34
        [fb,theta]=feedback(D,k,cfgs{i}.Np,noms{i});
        [u,out,mem]=fusion_mpc_core_step(fb,theta,mem,noms{i},cfgs{i}); o{end+1}={u,rmfield(out,{'solveTime','timing'}),mem}; %#ok<AGROW>
    end
end
end

function [passed,detail]=u2(root)
z=load(fullfile(root,'results','unified_four_algorithm_20261023','case_024','run.mat'),'r'); D=z.r;
[c,~]=residual_config(root,6,"K4"); kArc=find(abs(D.logs.controller.values(:,4))>1e-6,1);
m1=[]; m2=[]; dmax=0; fusion_mpc_terminal_weight("reset"); anmpc_terminal_weight("reset");
for k=kArc-5:kArc+14
    [fb,theta]=feedback(D,k,c.mpc.Np,c.nom,1.25);
    [u1,~,m1]=fusion_mpc_core_step(fb,theta,m1,c.nom,c.mpc); [u2,~,m2]=anmpc_core_step(fb,theta,m2,c.nom,c.mpc);
    dmax=max(dmax,abs(u1-u2));
end
detail=struct('fusion_vs_anmpc_max_abs',dmax); passed=dmax<=1e-12;
end

function [passed,detail]=u3(root)
z=load(fullfile(root,'results','unified_four_algorithm_20261023','case_025','run.mat'),'r'); R=z.r;
[c,~]=residual_config(root,6,"K3"); ix=residual_runtime("trace_index",c); m=residual_runtime("init",c);
v=residual_runtime("pack",c,m); roundTrip=isequaln(residual_runtime("unpack",c,v),m);
zeroOk=true; widthOk=true; previous=0;
for k=1:40
    [m,u,d,tr]=residual_runtime("step",c,m,R.logs.sensor.t(k),R.logs.sensor.values(k,:).',R.logs.mhe_estimate.values(k,:).');
    if tr(ix.active)>.5, zeroOk=zeroOk && tr(ix.weighted)==0 && u==tr(ix.base); widthOk=widthOk && all(isfinite(tr(ix.obs))); end
    v=residual_runtime("pack",c,m); roundTrip=roundTrip && isequaln(residual_runtime("unpack",c,v),m); previous=u;
end
s=residual_td3("init",7); W=residual_td3("weights",s); W.W3=randn(size(W.W3)); W.b3=.5;
[c2,~]=residual_config(root,6,"K3",W,"explore",.3*randn(1,1000)); m=residual_runtime("init",c2); limits=true; previous=0;
for k=1:40
    [m,u,~,tr]=residual_runtime("step",c2,m,R.logs.sensor.t(k),R.logs.sensor.values(k,:).',R.logs.mhe_estimate.values(k,:).');
    limits=limits && abs(u)<=c2.fusion.command_max_rad+1e-12 && abs(u-previous)<=c2.fusion.command_increment_max_rad+1e-12;
    previous=u;
end
detail=struct('zero_actor_equals_base',zeroOk,'obs_finite',widthOk,'pack_round_trip',roundTrip,'limits',limits);
passed=zeroOk && widthOk && roundTrip && limits;
end

function [passed,detail]=u4()
s=residual_td3("init",11); x=randn(17,50);
W=residual_td3("weights",s); h=max(W.W1*x+W.b1,0); h=max(W.W2*h+W.b2,0); a=tanh(W.W3*h+W.b3);
zeroOut=max(abs(a))==0;
rng(3); B=128; obs=randn(17,B); b=struct('obs',obs,'act',2*rand(1,B)-1,'rew',-obs(1,:).^2,'next',randn(17,B),'done',ones(1,B));
first=NaN; last=NaN;
for k=1:200
    [s,info]=residual_td3("update",s,b,k>50); if k==1, first=info.critic1; end; last=info.critic1;
end
W=residual_td3("weights",s); h=max(W.W1*x+W.b1,0); h=max(W.W2*h+W.b2,0); a=tanh(W.W3*h+W.b3);
ref=double(extractdata(predict(s.actor,dlarray(x,'CB'))));
detail=struct('zero_initial_output',zeroOut,'critic_loss_first',first,'critic_loss_last',last, ...
    'actor_updates',s.actorUpdates,'weights_vs_predict_max_abs',max(abs(a-ref)),'finite',all(isfinite(a)));
passed=zeroOut && last<first && s.actorUpdates>0 && detail.weights_vs_predict_max_abs<=1e-12 && detail.finite;
end

function [passed,detail]=u5(root)
P=jsondecode(fileread(fullfile(root,'results','mhe_actuator_stage2_20261024','peff_attempt_01','peff_summary.json')));
names=["anmpcIndependentControllerTest","fusionSharedRlInterfaceTest","fusionInterfaceTest"]; passed=true; items={};
for n=names
    res=run(matlab.unittest.TestSuite.fromFile(fullfile(root,'tests',n+".m")));
    b=[];
    for j=1:numel(P.baseline_suites)
        x=P.baseline_suites(j); if iscell(x), x=x{1}; end
        if string(x.suite)==n, b=x; end
    end
    same=numel(res)==b.tests && nnz([res.Passed])==b.passed; passed=passed && same;
    items{end+1}=struct('suite',n,'passed',nnz([res.Passed]),'tests',numel(res),'equal_to_baseline',same); %#ok<AGROW>
end
detail=struct('suites',{items});
end
