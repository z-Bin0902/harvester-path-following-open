function summary=stage5r_unit(root,out)
%STAGE5R_UNIT Zero-Plant tests of docs/MHE_ACTUATOR_STAGE5R_PROTOCOL.md.
%   U1 existing gates (range, rate_rms, rate_rms_static, burst_info) bitwise equal to the snapshot
%   U2 burst_robust recovers (2.217, 0.565) from (1.5, 0.9) on a low-speed bend command; no publication on a constant command
%   U3 pool: isolated outlier not published, <3 candidates not published, spacing, near-bound rejection
%   U4 burst_robust pack/unpack round trip; old gates' state vector length unchanged
%   U5 runner accepts burst_robust and rejects an unknown gate before any simulation
root=char(root); out=char(out); here=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'));
assert(strcmp(which('mhe_actuator_identify'),fullfile(root,'src','mhe_actuator_identify.m')));
acfg=anmpc_config(); base=struct('Ts',acfg.Ts,'wn',1.5,'zeta',.9,'rate',acfg.rateMax,'angleMax',acfg.deltaSoftMax,'offset',0);
ids=["U1","U2","U3","U4","U5"];
handles={@()u1(root,here,base),@()u2(base),@()u3(base),@()u4(base),@()u5(root)};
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
fid=fopen(fullfile(out,'unit_summary_stage5r.json'),'w'); fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true)); fclose(fid);
fprintf('UNIT5R passed=%d\n',summary.passed);
end

function [u,truth]=bendCommand(base,seed)
% Low-speed bend shape: 7 deg/s ramps to 10 deg, holds, back to 0; then -8 deg at 6 deg/s.
Ts=base.Ts; seg=@(v0,v1,rate)linspace(v0,v1,max(2,round(abs(v1-v0)/rate/Ts)+1));
deg=[zeros(1,50),seg(0,10,7),10*ones(1,40),seg(10,0,7),zeros(1,50),seg(0,-8,6),-8*ones(1,40),seg(-8,0,6),zeros(1,50)];
u=deg2rad(deg(:)); c=mhe_actuator_identify("config",base);
truth=mhe_actuator_identify("simulate",c,[2.217;.565;0],[0;u(1:end-1)],0,0);
g=RandStream('mt19937ar','Seed',seed); truth=truth+deg2rad(.02)*randn(g,size(truth));
end

function [s,pub]=drive(cfg,u,delta)
s=mhe_actuator_identify("init",cfg); pub=zeros(0,3); prev=0;
for k=1:numel(u)
    [s,~,info]=mhe_actuator_identify("step",cfg,s,prev,delta(k)); prev=u(k);
    if isfield(info,'published') && info.published, pub(end+1,:)=s.params(1:3).'; end %#ok<AGROW>
end
end

%% U1
function [passed,detail]=u1(root,here,base)
before=fullfile(here,'source_before'); names={'mhe_actuator_identify','fixed_mpc_scenario_runner'};
addpath(before,'-begin'); clearAll(names); restore=onCleanup(@()leave(before,names));
for j=1:numel(names), assert(strcmp(which(names{j}),fullfile(before,[names{j} '.m']))); end
old=sequence(root,base);
rmpath(before); clearAll(names);
for j=1:numel(names), assert(strcmp(which(names{j}),fullfile(root,'src',[names{j} '.m']))); end
new=sequence(root,base);
detail=struct(); passed=true; f=fieldnames(new);
for j=1:numel(f), same=isequaln(old.(f{j}),new.(f{j})); detail.(f{j})=same; passed=passed && same; end
end

function leave(before,names)
if contains(path,before), rmpath(before); end
clearAll(names);
end

function clearAll(names)
for j=1:numel(names), clear(names{j}); end
rehash path
end

function o=sequence(root,base)
z=load(fullfile(root,'results','mhe_actuator_stage4_20261025','matrix','mp_k2_s05','run.mat'),'r'); r=z.r;
y=load(fullfile(root,'results','mhe_actuator_stage4_20261025','matrix','mp_k4_s15','run.mat'),'r'); q=y.r;
for gate=["range","rate_rms","rate_rms_static","burst_info"]
    in=base; if gate~="range", in.gateMetric=gate; end
    cfg=mhe_actuator_identify("config",in); o.(sprintf('config_%s',gate))=cfg;
    o.(sprintf('pack_%s',gate))=mhe_actuator_identify("pack",cfg,mhe_actuator_identify("init",cfg));
    for rec={r,q}
        R=rec{1}; u=R.logs.applied.values(:,1); uPrev=[0;u(1:end-1)]; s=mhe_actuator_identify("init",cfg); seq={};
        for k=1:numel(uPrev)
            [s,e]=mhe_actuator_identify("step",cfg,s,uPrev(k),R.logs.sensor.values(k,8));
            seq{end+1}={s,e,mhe_actuator_identify("pack",cfg,s)}; %#ok<AGROW>
        end
        o.(sprintf('seq_%s_%d',gate,numel(uPrev)))=seq;
    end
end
end

%% U2
function [passed,detail]=u2(base)
in=base; in.gateMetric="burst_robust"; cfg=mhe_actuator_identify("config",in);
[u,delta]=bendCommand(base,1); [s,pub]=drive(cfg,u,delta);
okFinal=abs(s.params(1)-2.217)<=.2 && abs(s.params(2)-.565)<=.08;
uc=deg2rad(5)*ones(300,1); dc=mhe_actuator_identify("simulate",cfg,[2.217;.565;0],[0;uc(1:end-1)],deg2rad(5),0);
[~,pubC]=drive(cfg,uc,dc);
passed=okFinal && size(pub,1)>0 && isempty(pubC);
detail=struct('final_wn',s.params(1),'final_zeta',s.params(2),'final_offset_deg',rad2deg(s.params(3)), ...
    'published',size(pub,1),'constant_published',size(pubC,1));
end

%% U3
function [passed,detail]=u3(base)
in=base; in.gateMetric="burst_robust"; cfg=mhe_actuator_identify("config",in);
good1=[2.2;.56;0]; good2=[2.25;.58;deg2rad(.1)]; bad=[2.9;.83;0]; atBound=[1.0;.46;0];
s=mhe_actuator_identify("init",cfg); start=s.params;
s.count=10; [s,o1]=mhe_actuator_identify("robust_pool",cfg,s,good1,.001);
s.count=12; [s,o2]=mhe_actuator_identify("robust_pool",cfg,s,good2,.001);           % 2 ticks later: spacing
spacing=o1.pooled && ~o2.pooled && ~o1.published;
s.count=25; [s,o3]=mhe_actuator_identify("robust_pool",cfg,s,bad,.001);
two=o3.pooled && ~o3.published && isequal(s.params,start);
s.count=40; [s,o4]=mhe_actuator_identify("robust_pool",cfg,s,atBound,.001);
boundRejected=o4.nearBound && ~o4.pooled;
s.count=55; [s,o5]=mhe_actuator_identify("robust_pool",cfg,s,good2,.001);
median3=o5.published && max(abs(s.params(1:3)-[2.25;.58;0]))<=1e-15;   % component-wise median of (good1, bad, good2)
passed=spacing && two && boundRejected && median3;
detail=struct('spacing',spacing,'two_not_published',two,'bound_rejected',boundRejected,'median_of_three',median3, ...
    'published_wn',s.params(1),'published_zeta',s.params(2));
end

%% U4
function [passed,detail]=u4(base)
in=base; in.gateMetric="burst_robust"; cfg=mhe_actuator_identify("config",in);
[u,delta]=bendCommand(base,3); s=mhe_actuator_identify("init",cfg); prev=0; same=true;
for k=1:numel(u)
    [s,~]=mhe_actuator_identify("step",cfg,s,prev,delta(k)); prev=u(k);
    v=mhe_actuator_identify("pack",cfg,s); same=same && isequaln(mhe_actuator_identify("unpack",cfg,v),s);
end
in2=base; in2.gateMetric="rate_rms_static"; c2=mhe_actuator_identify("config",in2);
lenOld=numel(mhe_actuator_identify("pack",c2,mhe_actuator_identify("init",c2)));
lenNew=numel(mhe_actuator_identify("pack",cfg,mhe_actuator_identify("init",cfg)));
passed=same && lenOld==11+2*cfg.windowTicks && lenNew==lenOld+11 && s.poolCount>0;
detail=struct('round_trip',same,'old_length',lenOld,'robust_length',lenNew,'pool_count',s.poolCount);
end

%% U5
function [passed,detail]=u5(root)
S=unified_scenes(root); d=S.scenes{6}; a=d.row;
ctx=struct('tuning_set_id',"UNIFIED_FOUR_ALGORITHM_TEST_20261023",'candidate_id',"gentle_tracking", ...
    'phase',"NOMINAL_CANDIDATE",'weights',S.weights);
D=struct('enabled',true,'mode',"M4",'controller_authority',"MHE_MPC",'estimator_profile',"JOINT_PAPER", ...
    'arrival_penalty_mode',"joint",'stop_at_path_end',true,'input_reconstruction',"linear_measured", ...
    'curvature_reconstruction',"path_station",'published_state',"estimate", ...
    'actuator_identification',true,'mpc_actuator_model',"second",'mpc_actuator_source',"mhe");
c={}; s=D; s.actuator_identification_gate="burst_robust"; c(end+1,:)={"burst_robust",s,'PFCS:FixedMpcRunner:PositiveScalar'};
s=D; s.actuator_identification_gate="robust"; c(end+1,:)={"unknown",s,'PFCS:FixedMpcRunner:IdentificationGate'};
detail.cases={}; passed=true; w=tic;
for i=1:size(c,1)
    try
        fixed_mpc_scenario_runner(d.path,a.speed_mps,"empty",a.sensor_profile_id,a.random_seed, ...
            struct('s',2,'ey',.4,'ePsi',0),struct('rhoCalpha',-1),a.requested_duration_s,ctx,c{i,2},[]);
        id="NO_ERROR";
    catch ME
        id=string(ME.identifier);
    end
    detail.cases{end+1}=struct('name',c{i,1},'expected',string(c{i,3}),'observed',id);
    passed=passed && id==string(c{i,3});
end
fixed_mpc_scenario_runner("reset"); passed=passed && toc(w)<60; detail.seconds=toc(w);
end
