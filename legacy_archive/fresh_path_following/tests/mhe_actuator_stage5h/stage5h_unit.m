function summary=stage5h_unit(root,out)
%STAGE5H_UNIT Zero-Plant tests of docs/MHE_ACTUATOR_STAGE5H_PROTOCOL.md.
%   U1 existing gates (range, rate_rms, rate_rms_static, burst_info, burst_robust) bitwise equal to the snapshot
%   U2 high-excitation command: burst_hybrid parameters/estimates equal rate_rms_static bit for bit
%   U3 low-excitation bend command: burst_hybrid equals burst_robust bit for bit
%   U4 a high-excitation full-fit update empties the pool; pack/unpack round trip
%   U5 runner accepts burst_hybrid and rejects an unknown gate before any simulation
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
fid=fopen(fullfile(out,'unit_summary_stage5h.json'),'w'); fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true)); fclose(fid);
fprintf('UNIT5H passed=%d\n',summary.passed);
end

function [u,truth]=bendCommand(base,seed)
% Low-speed bend shape (15 s command-rate RMS < 6 deg/s, 3 s bursts >= 4 deg/s).
Ts=base.Ts; seg=@(v0,v1,rate)linspace(v0,v1,max(2,round(abs(v1-v0)/rate/Ts)+1));
deg=[zeros(1,50),seg(0,10,7),10*ones(1,40),seg(10,0,7),zeros(1,50),seg(0,-8,6),-8*ones(1,40),seg(-8,0,6),zeros(1,50)];
u=deg2rad(deg(:)); truth=simulateNoisy(base,u,seed);
end

function [u,truth]=fastCommand(base,seed,n)
% High excitation: 10 deg sine with a 4 s period (rate RMS about 11 deg/s in every window).
t=(0:n-1).'*base.Ts; u=deg2rad(10*sin(2*pi*t/4)); truth=simulateNoisy(base,u,seed);
end

function truth=simulateNoisy(base,u,seed)
c=mhe_actuator_identify("config",base);
truth=mhe_actuator_identify("simulate",c,[2.217;.565;0],[0;u(1:end-1)],0,0);
g=RandStream('mt19937ar','Seed',seed); truth=truth+deg2rad(.02)*randn(g,size(truth));
end

function seq=run(cfg,u,delta)
s=mhe_actuator_identify("init",cfg); prev=0; seq=cell(numel(u),1);
for k=1:numel(u)
    [s,e]=mhe_actuator_identify("step",cfg,s,prev,delta(k)); prev=u(k);
    seq{k}={s.params,s.updates,s.valid,s.fitRms,e};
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
for gate=["range","rate_rms","rate_rms_static","burst_info","burst_robust"]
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
[u,delta]=fastCommand(base,4,300);
a=base; a.gateMetric="rate_rms_static"; b=base; b.gateMetric="burst_hybrid";
sa=run(mhe_actuator_identify("config",a),u,delta); sb=run(mhe_actuator_identify("config",b),u,delta);
same=isequaln(sa,sb); fin=sb{end}{1};
passed=same && sb{end}{2}>0 && abs(fin(1)-2.217)<=.2;
detail=struct('identical',same,'updates',sb{end}{2},'final_wn',fin(1),'final_zeta',fin(2));
end

%% U3
function [passed,detail]=u3(base)
[u,delta]=bendCommand(base,5);
a=base; a.gateMetric="burst_robust"; b=base; b.gateMetric="burst_hybrid";
ca=mhe_actuator_identify("config",a); cb=mhe_actuator_identify("config",b);
sa=run(ca,u,delta); sb=run(cb,u,delta); same=isequaln(sa,sb); fin=sb{end}{1};
% every 15 s window of this command stays below the 6 deg/s full-fit threshold
r=diff(u)/base.Ts; worst=0; for k=1:numel(r)-74, worst=max(worst,sqrt(mean(r(k:k+74).^2))); end
passed=same && rad2deg(worst)<6 && abs(fin(1)-2.217)<=.2 && abs(fin(2)-.565)<=.08;
detail=struct('identical',same,'max_15s_rate_rms_deg_s',rad2deg(worst),'final_wn',fin(1),'final_zeta',fin(2));
end

%% U4
function [passed,detail]=u4(base)
b=base; b.gateMetric="burst_hybrid"; cfg=mhe_actuator_identify("config",b);
[u1,d1]=bendCommand(base,6); [u2,~]=fastCommand(base,7,150);
u=[u1;u2]; c=mhe_actuator_identify("config",base);
delta=mhe_actuator_identify("simulate",c,[2.217;.565;0],[0;u(1:end-1)],0,0);
s=mhe_actuator_identify("init",cfg); prev=0; poolBefore=0; cleared=false; roundTrip=true; fullAccepted=0;
for k=1:numel(u)
    pc=s.poolCount;
    [s,~,info]=mhe_actuator_identify("step",cfg,s,prev,delta(k)); prev=u(k);
    if isfield(info,'branch') && info.branch=="full" && info.accepted
        fullAccepted=fullAccepted+1; poolBefore=max(poolBefore,pc); cleared=cleared || (pc>0 && s.poolCount==0);
        cleared=cleared && s.lastPoolCount==-1e9 && all(s.pool(:)==0);
    end
    v=mhe_actuator_identify("pack",cfg,s); roundTrip=roundTrip && isequaln(mhe_actuator_identify("unpack",cfg,v),s);
end
passed=cleared && roundTrip && fullAccepted>0 && numel(d1)>0;
detail=struct('pool_before_full_update',poolBefore,'pool_cleared',cleared,'full_updates',fullAccepted,'round_trip',roundTrip);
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
c={}; s=D; s.actuator_identification_gate="burst_hybrid"; c(end+1,:)={"burst_hybrid",s,'PFCS:FixedMpcRunner:PositiveScalar'};
s=D; s.actuator_identification_gate="hybrid"; c(end+1,:)={"unknown",s,'PFCS:FixedMpcRunner:IdentificationGate'};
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
