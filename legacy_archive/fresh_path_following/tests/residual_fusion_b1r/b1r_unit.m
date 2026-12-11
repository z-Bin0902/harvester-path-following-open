function summary=b1r_unit(root,out)
%B1R_UNIT Zero-Plant tests of the B1R platform (docs/RESIDUAL_FUSION_B1R_PROTOCOL.md).
%   U1 runtime on a recorded stage-4 MP run: zero actor returns the base bit for bit; packing
%   U2 limits with a saturating actor and exploration noise; inactive ramp; MHE fallback
%   U3 runner rejects invalid residual options before any simulation
%   U4 TD3+BC: zero actor, no actor update before warm-up, loss formula, finite updates
%   U5 reward and transitions from a synthetic trace
root=char(root); out=char(out); here=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'src'),here,fullfile(root,'tests','unified_four_algorithm_20261023'));
assert(strcmp(which('residual_command_runtime'),fullfile(root,'src','residual_command_runtime.m')));
ids=["U1","U2","U3","U4","U5"]; f={@()u1(root),@()u2(root),@()u3(root),@()u4(),@()u5()};
results=cell(1,5);
for i=1:5
    w=tic;
    try, [p,d]=f{i}(); r=struct('id',ids(i),'passed',p,'detail',d,'error',"");
    catch ME, r=struct('id',ids(i),'passed',false,'detail',struct(),'error',string(getReport(ME,'extended','hyperlinks','off'))); end
    r.seconds=toc(w); results{i}=r; fprintf('%s passed=%d (%.1f s)\n',ids(i),r.passed,r.seconds);
    if strlength(r.error)>0, fprintf(2,'%s\n',r.error); end
end
summary=struct('passed',all(cellfun(@(r)r.passed,results)),'results',{results},'vehicle_trajectories',0);
fid=fopen(fullfile(out,'unit_summary_b1r.json'),'w'); fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true)); fclose(fid);
fprintf('UNITB1R passed=%d\n',summary.passed);
end

function [c,D]=recorded(root,W,mode,noise)
% Bundle as built by the runner for the stage-4 MP K3 scene-9 record.
z=load(fullfile(root,'results','mhe_actuator_stage4_20261025','matrix','mp_k3_s09','run.mat'),'r'); D=z.r;
acfg=anmpc_config(); gain=D.meta.stage3_options.controllerModelGain(:);
c=struct('Ts',acfg.Ts,'Np',acfg.Np,'path',D.path,'refCfg',D.refCfg,'uMax',acfg.uMax, ...
    'incMax',acfg.rateMax*acfg.Ts,'angleMax',acfg.deltaSoftMax,'rateMax',acfg.rateMax, ...
    'residualMax',deg2rad(1),'residualRate',deg2rad(2),'thetaCenter',gain,'thetaScale',abs(gain), ...
    'thetaBeta',-expm1(-acfg.Ts/(0.2/log(2))),'stateScale',[2;.5;3;1],'actor',W,'mode',string(mode), ...
    'noise',noise,'traceWidth',36);
end

function [S,E,U,C,t]=aligned(D)
t=D.logs.controller.t; n=numel(t);
S=zeros(n,12); E=zeros(n,15); U=zeros(n,1); C=D.logs.controller.values;
for k=1:n
    S(k,:)=D.logs.sensor.values(find(abs(D.logs.sensor.t-t(k))<1e-9,1,'last'),:);
    E(k,:)=D.logs.mhe.estimate.values(find(abs(D.logs.mhe.estimate.t-t(k))<1e-9,1,'last'),:);
    U(k)=D.logs.applied.values(find(abs(D.logs.applied.t-t(k))<1e-9,1,'last'));
end
end

function [passed,detail]=u1(root)
[c,D]=recorded(root,b1r_td3("zero_actor"),"eval",zeros(1,0)); [S,E,U,C,t]=aligned(D);
m=residual_command_runtime("init",c); same=true; rz=true; packOk=true; active=0;
for k=1:numel(t)
    [m,u,tr]=residual_command_runtime("step",c,m,t(k),S(k,:).',E(k,:).',U(k),C(k,:).');
    same=same && isequal(u,U(k)); rz=rz && tr(23)==0; active=active+tr(34);
    v=residual_command_runtime("pack",c,m); packOk=packOk && isequaln(residual_command_runtime("unpack",c,v),m);
end
passed=same && rz && packOk && active>100;
detail=struct('ticks',numel(t),'active_ticks',active,'command_bitwise_equal_base',same,'residual_zero',rz,'pack_roundtrip',packOk);
end

function [passed,detail]=u2(root)
g=RandStream('mt19937ar','Seed',7);
W=struct('W1',3*randn(g,64,17),'b1',randn(g,64,1),'W2',randn(g,64,64)/4,'b2',randn(g,64,1),'W3',5*randn(g,1,64),'b3',0);
noise=b1r_common("ou",11,3000);
[c,D]=recorded(root,W,"explore",noise); [S,E,U,C,t]=aligned(D);
inactive=false(numel(t),1); inactive(150:160)=true; E(60:70,2)=0;     % sensor off for 11 ticks; MHE invalid for 11 ticks
m=residual_command_runtime("init",c); prevR=0; prevU=0; ok=struct('amp',true,'slew',true,'inc',true,'lim',true,'ramp',true,'obs',true,'fallback',true);
rmax=0; tol=1e-12;
for k=1:numel(t)
    s=S(k,:).'; if inactive(k), s(1)=0; end
    [m,u,tr]=residual_command_runtime("step",c,m,t(k),s,E(k,:).',U(k),C(k,:).');
    r=tr(23); base=U(k); rmax=max(rmax,abs(r));
    ok.amp=ok.amp && abs(r)<=c.residualMax+tol;
    ok.slew=ok.slew && abs(tr(22)-prevR)<=c.residualRate*c.Ts+tol && abs(r)<=abs(tr(22))+tol;
    ok.inc=ok.inc && abs(u-prevU)<=max(c.incMax,abs(base-prevU))+tol;
    ok.lim=ok.lim && abs(u)<=max(c.uMax,abs(base))+tol;
    if inactive(k), ok.ramp=ok.ramp && tr(34)==0 && abs(r)<=max(abs(prevR)-c.residualRate*c.Ts,0)+tol; end
    if tr(34)>.5, ok.obs=ok.obs && all(isfinite(tr(3:19))); end
    if k>=60 && k<=70 && tr(34)>.5, ok.fallback=ok.fallback && tr(35)==0 && abs(tr(3)-C(k,1)/2)<=tol; end
    prevR=r; prevU=u;
end
passed=all(cell2mat(struct2cell(ok))) && rmax>.9*c.residualMax;
detail=ok; detail.max_abs_residual_deg=rad2deg(rmax);
end

function [passed,detail]=u3(root)
base=b1r_common("residual",b1r_td3("zero_actor"),"eval",zeros(1,0));
bad=struct('name',{},'q',{},'id',{},'fixed',{});
q=base; bad(end+1)=struct('name',"fixed_scope",'q',q,'id',"PFCS:FixedMpcRunner:ResidualScope",'fixed',true);
q=base; q.actor.W1=zeros(64,16); bad(end+1)=struct('name',"actor_size",'q',q,'id',"PFCS:FixedMpcRunner:ResidualActor",'fixed',false);
q=base; q.actor.b3=NaN; bad(end+1)=struct('name',"actor_nan",'q',q,'id',"PFCS:FixedMpcRunner:ResidualActor",'fixed',false);
q=base; q.mode="train"; bad(end+1)=struct('name',"mode",'q',q,'id',"PFCS:FixedMpcRunner:ResidualMode",'fixed',false);
q=base; q.max_deg=3; bad(end+1)=struct('name',"max_deg",'q',q,'id',"PFCS:FixedMpcRunner:ResidualLimit",'fixed',false);
q=base; q.rate_deg_s=0; bad(end+1)=struct('name',"rate",'q',q,'id',"PFCS:FixedMpcRunner:ResidualLimit",'fixed',false);
q=base; q.extra=1; bad(end+1)=struct('name',"extra_field",'q',q,'id',"PFCS:FixedMpcRunner:Residual",'fixed',false);
got=strings(1,numel(bad)); passed=true; w=tic;
for i=1:numel(bad)
    args=b1r_args(root,9,"K3",bad(i).q);
    if bad(i).fixed, args{10}=struct('enabled',false,'mode',"M0",'residual',bad(i).q); end
    try
        fixed_mpc_scenario_runner(args{:}); got(i)="NO_ERROR";
    catch ME
        got(i)=string(ME.identifier);
    end
    passed=passed && got(i)==bad(i).id;
end
passed=passed && toc(w)<60;
detail=struct('cases',[bad.name],'identifiers',got,'seconds',toc(w));
end

function [passed,detail]=u4()
s=b1r_td3("init",5); W=b1r_td3("weights",s); x=randn(17,5);
h=max(W.W1*x+W.b1,0); h=max(W.W2*h+W.b2,0); zeroOut=all(tanh(W.W3*h+W.b3)==0);
g=RandStream('mt19937ar','Seed',3);
b=struct('obs',randn(g,17,128),'act',2*rand(g,1,128)-1,'rew',-rand(g,1,128),'next',randn(g,17,128),'done',double(rand(g,1,128)<.05));
a0=s.actor; s1=s;
for i=1:3, [s1,~]=b1r_td3("update",s1,b,false); end
noActor=isequal(extractdata(a0.Learnables.Value{5}),extractdata(s1.actor.Learnables.Value{5})) && s1.actorUpdates==0;
% Loss formula on the next (4th) update, the first with an actor step: actor before its Adam step.
[s3,info]=b1r_td3("update",s1,b,true);
crit=s3.critic1;                           % actor loss is evaluated with the freshly updated critic1
a=predict(s1.actor,dlarray(b.obs,'CB')); q=double(extractdata(predict(crit,dlarray([b.obs;double(extractdata(a))],'CB'))));
ad=double(extractdata(a)); manual=-2.5/mean(abs(q))*mean(q)+mean(ad.^2);
lossOk=abs(info.actor-manual)<=1e-9*max(1,abs(manual));
for i=1:20, [s3,~]=b1r_td3("update",s3,b,true); end
W3=b1r_td3("weights",s3);
finite=all(isfinite([W3.W1(:);W3.W2(:);W3.W3(:);W3.b1;W3.b2;W3.b3])) && s3.actorUpdates>0;
moved=any(W3.W3(:)~=0);
p=b1r_td3("params");
passed=zeroOut && noActor && lossOk && finite && moved && p.actorRate==3e-5;
detail=struct('zero_actor_output',zeroOut,'no_actor_update_before_warmup',noActor,'loss_formula',lossOk, ...
    'loss',info.actor,'manual',manual,'finite',finite,'actor_moved',moved,'actor_updates',s3.actorUpdates);
end

function [passed,detail]=u5()
ix=residual_command_runtime("trace_index",[]); T=zeros(5,ix.width);
T(:,ix.tick)=(0:4).'; T(1:3,ix.active)=1; T(5,ix.active)=1;
T(:,ix.ey)=[.1;.2;.3;.4;.5]; T(:,ix.epsi)=[.01;.02;.03;.04;.05]; T(:,ix.yaw)=.1; T(:,ix.vx)=1; T(:,ix.kappa)=.05;
T(:,ix.r)=deg2rad([.5;-1;.25;0;.75]); T(:,ix.near)=[0;0;1;0;0]; T(:,ix.obs)=repmat((1:5).',1,17);
T=[T;T(5,:)];                                    % duplicated last tick is collapsed
[tr,ret]=b1r_common("transitions",T);
expect=@(k2,a)b1r_common("reward",T(k2,ix.ey),T(k2,ix.epsi),.1,1,.05,a,T(k2,ix.near)>.5);
e=[expect(2,.5),expect(3,-1),expect(4,.25),expect(5,.75)];
[r0,terms]=b1r_common("reward",.1,0,0,1,0,1,true);
passed=isequal(size(tr.obs),[17 4]) && max(abs(tr.rew-e))<1e-15 && isequal(tr.done,[0 0 1 1]) && ...
    max(abs(tr.act-[.5 -1 .25 .75]))<1e-12 && abs(ret-sum(e))<1e-12 && abs(r0-(-.02-.5-11))<1e-12 && terms.magnitude==-.5;
detail=struct('rewards',tr.rew,'expected',e,'done',tr.done,'actions',tr.act);
end
