function summary=replay_saved_logs(root,out,maxOptimizations,deadlineUnix)
%REPLAY_SAVED_LOGS Re-estimate saved closed-loop logs with the production MHE.
% No vehicle simulation. Inputs are the recorded Sensor Sync samples of
% results/mhe_prior_closed_loop_20261023; every window, arrival update, seed
% and parameter box follows mhe_joint_runtime. The legacy arm must reproduce
% the logged estimates before any closed-loop run (launcher gate).
root=char(root); out=char(out); dest=fullfile(out,'offline_replay');
if ~isfolder(dest), mkdir(dest); end
assert(~isfile(fullfile(dest,'summary.json')),'Replay cannot be repeated.');
addpath(root,fullfile(root,'src'));
assert(strcmp(which('mhe_joint_solve'),fullfile(root,'src','mhe_joint_solve.m')));
source=fullfile(root,'results','mhe_prior_closed_loop_20261023');
plan={2,"joint",["legacy","both"]; 8,"joint",["legacy","both"]; ...
      14,"joint",["legacy","linear_only","curvature_only","both"]; ...
      15,"state_marginal",["legacy","both"]; 17,"joint",["legacy","both"]};
calls=0; stopReason="ALL_DECLARED_REPLAYS_COMPLETED";
summary=struct('optimization_calls',0,'max_optimizations',maxOptimizations, ...
    'vehicle_trajectories',0,'stop_reason',"",'gate_passed',false,'cases',struct([]));
refCfg=reference_config();
try
for row=1:size(plan,1)
    caseId=plan{row,1}; mode=plan{row,2}; arms=plan{row,3};
    S=load(fullfile(source,sprintf('case_%02d',caseId),'run.mat'),'run','declaration');
    run=S.run; path=S.declaration.path;
    base=run.meta.mhe_joint_config;
    assert(string(base.arrivalPenaltyMode)==mode && ~isfield(base,'inputReconstruction') && ...
        ~isfield(base,'curvatureReconstruction'),'Unexpected recorded MHE configuration.');
    data=recordedInputs(run,path,refCfg,base);
    caseRecord=struct('case_id',caseId,'speed_mps',S.declaration.speed_mps, ...
        'payload_kg',S.declaration.payload_kg,'arrival_penalty_mode',mode,'arms',struct([]));
    for arm=arms
        if calls+data.n>maxOptimizations || posixtime(datetime('now','TimeZone','UTC'))>deadlineUnix-60
            stopReason="BUDGET_RESERVE_REACHED_BEFORE_"+string(caseId)+"_"+arm; error('PFCS:InputCurvature:Budget','%s',stopReason);
        end
        cfg=armConfig(base,arm);
        [rec,used]=replayArm(data,cfg,path);
        calls=calls+used;
        metrics=armMetrics(data,rec,cfg,base,path);
        reproduction=[];
        if arm=="legacy", reproduction=legacyReproduction(run,rec,base); end
        save(fullfile(dest,sprintf('case_%02d_%s.mat',caseId,arm)),'rec','metrics','reproduction','-v7');
        caseRecord.arms=[caseRecord.arms,struct('arm',arm,'optimizations',used, ...
            'metrics',metrics,'reproduction',reproduction)];
        fprintf('REPLAY case %02d %s: %d solves, bound-hit %.3f, 2.6s pred MHE %.4f / nominal %.4f m\n', ...
            caseId,arm,used,metrics.bound_hit_fraction,metrics.prediction.h13.mhe_ey_rmse_m, ...
            metrics.prediction.h13.nominal_ey_rmse_m);
    end
    summary.cases=[summary.cases,caseRecord];
end
catch ME
    if stopReason=="ALL_DECLARED_REPLAYS_COMPLETED"
        stopReason="EXCEPTION: "+string(ME.identifier)+": "+string(ME.message);
    end
    summary.exception=string(getReport(ME,'extended','hyperlinks','off'));
end
summary.optimization_calls=calls; summary.stop_reason=stopReason;
gate=stopReason=="ALL_DECLARED_REPLAYS_COMPLETED";
for c=1:numel(summary.cases)
    r=summary.cases(c).arms(1).reproduction; gate=gate && ~isempty(r) && r.passed;
end
summary.gate_passed=gate;
summary.gate_rule="legacy arm: >=99% of jointly usable ticks with max|rho_replay-rho_logged|<=1e-6 and median<=1e-9, per case";
fid=fopen(fullfile(dest,'summary.json'),'w'); assert(fid>=0);
fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true)); fclose(fid);
end

function cfg=armConfig(base,arm)
cfg=base;
switch arm
    case "legacy"
    case "linear_only", cfg.inputReconstruction="linear_measured";
    case "curvature_only", cfg.curvatureReconstruction="path_station";
    case "both"
        cfg.inputReconstruction="linear_measured"; cfg.curvatureReconstruction="path_station";
    otherwise, error('Unknown arm.');
end
end

function d=recordedInputs(run,path,refCfg,cfg)
% Reconstruct exactly what mhe_joint_runtime consumed at each logged tick.
e=run.logs.mhe.estimate; s=run.logs.sensor;
d.t=e.t(:); d.n=numel(d.t);
d.Y=zeros(4,d.n); d.U=zeros(4,d.n); d.active=false(1,d.n);
refState=[];
for k=1:d.n
    j=find(abs(s.t-d.t(k))<1e-9,1); assert(~isempty(j),'Missing sensor sample.');
    sync=s.values(j,:)';
    if sync(1)<.5, continue; end
    [ref,rs]=reference_error(path,sync(2:4),sync(5),refState,refCfg);
    refState=struct('initialized',rs.initialized,'sPrev',rs.sPrev, ...
        'suspectCount',rs.suspectCount,'latchedInvalid',rs.latchedInvalid);
    if ~ref.refValid, continue; end
    d.Y(:,k)=[ref.ey;ref.ePsi;sync(6)+cfg.velocityLever*sync(7);sync(7)];
    d.U(:,k)=[sync(8);sync(5);ref.kappaRef;ref.sStar];
    d.active(k)=true;
    assert(abs(e.values(k,12)-ref.sStar)<1e-9,'Recorded station differs from reconstruction.');
end
end

function [rec,used]=replayArm(d,cfg,path)
% Mirrors mhe_joint_runtime step (window, arrival shift, seeds, bounds, hold).
rows=3+double(mhe_joint_curvature_mode(cfg));
if mhe_joint_curvature_mode(cfg), cfg.curvaturePath=path; end
endpoint=(isfield(cfg,'inputReconstruction') && string(cfg.inputReconstruction)=="linear_measured") ...
    || mhe_joint_curvature_mode(cfg);
m.count=0; m.prior=mhe_joint_arrival("init",cfg);
m.Y=zeros(4,cfg.Ne+1); m.U=zeros(rows,cfg.Ne+1); m.X=zeros(4,cfg.Ne+1); m.W=zeros(2,cfg.Ne);
m.rho=zeros(4,1); last=-1; used=0;
n=d.n; rec.t=d.t; rec.solved=false(n,1); rec.usable=false(n,1);
rec.rho=nan(n,4); rec.published_rho=zeros(n,4); rec.x=nan(n,4); rec.cost=nan(n,1);
rec.costParts=nan(n,3); rec.exitflag=nan(n,1); rec.optimality=nan(n,1);
rec.iterations=nan(n,1); rec.solveTimeMs=nan(n,1); rec.wRms=nan(n,2); rec.wEnd=nan(n,2);
for k=1:n
    previous=last; last=d.t(k);
    if ~d.active(k), rec.published_rho(k,:)=m.rho'; continue; end
    shifted=m.count==cfg.Ne+1;
    if shifted
        m.prior=mhe_joint_arrival("shift",cfg,m.prior,m.Y(:,1),mhe_joint_interval_input(m.U,1,cfg));
        m.Y(:,1:end-1)=m.Y(:,2:end); m.U(:,1:end-1)=m.U(:,2:end); m.count=m.count-1;
    end
    m.count=m.count+1; K=m.count; N=K-1;
    m.Y(:,K)=d.Y(:,k); m.U(:,K)=d.U(1:rows,k);
    if N<1, rec.published_rho(k,:)=m.rho'; continue; end
    if shifted
        seed=[m.X(:,2);m.rho;reshape([m.W(:,2:end),zeros(2,1)],[],1)];
    else
        seed=[m.Y(:,1);m.rho;reshape(m.W(:,1:N),[],1)];
    end
    inputCount=N; if endpoint, inputCount=K; end
    solveCfg=cfg;
    [solveCfg.runtime.parameterLower,solveCfg.runtime.parameterUpper]= ...
        mhe_joint_parameter_bounds(cfg,m.rho,d.t(k)-previous);
    o=mhe_joint_solve(m.Y(:,1:K),m.U(:,1:inputCount),m.prior,solveCfg,seed); used=used+1;
    rec.solved(k)=true; rec.usable(k)=o.usable; rec.rho(k,:)=o.rho'; rec.x(k,:)=o.x';
    rec.cost(k)=o.cost; rec.costParts(k,:)=o.costParts'; rec.exitflag(k)=o.exitflag;
    rec.optimality(k)=o.optimality; rec.iterations(k)=o.iterations; rec.solveTimeMs(k)=o.solveTimeMs;
    rec.wRms(k,:)=sqrt(mean(o.w.^2,2))'; rec.wEnd(k,:)=o.w(:,end)';
    if o.usable
        W=zeros(2,cfg.Ne); W(:,1:N)=o.w; X=zeros(4,cfg.Ne+1); X(:,1:K)=o.X;
        m.rho=o.rho; m.X=X; m.W=W;
    end
    rec.published_rho(k,:)=m.rho';
end
end

function r=legacyReproduction(run,rec,cfg)
e=run.logs.mhe.estimate.values; dg=run.logs.mhe.diagnostic.values;
logged=(e(:,7:10)-cfg.theta0')./abs(cfg.theta0');
valid=e(:,2)>.5 & rec.usable;
dev=max(abs(rec.rho(valid,:)-logged(valid,:)),[],2);
costDev=abs(rec.cost(valid)-dg(valid,9))./max(1,abs(dg(valid,9)));
r=struct('compared_ticks',sum(valid),'usable_mismatch_ticks',sum((e(:,2)>.5)~=rec.usable(:)), ...
    'max_rho_abs_error',max([0;dev]),'median_rho_abs_error',median([0;dev]), ...
    'fraction_within_1e_6',mean(dev<=1e-6),'max_relative_cost_error',max([0;costDev]), ...
    'max_state_abs_error',max([0;reshape(abs(rec.x(valid,:)-e(valid,3:6)),[],1)]));
r.passed=r.compared_ticks>0 && r.fraction_within_1e_6>=.99 && r.median_rho_abs_error<=1e-9;
end

function mt=armMetrics(d,rec,cfg,base,path)
v=rec.usable(:) & d.active(:);
rho=rec.rho(v,:);
hit=any(abs(rho-cfg.runtime.parameterUpper')<=1e-6 | abs(rho-cfg.runtime.parameterLower')<=1e-6,2);
dev=rec.x(v,:)-d.Y(:,v)'; dev(:,2)=atan2(sin(dev(:,2)),cos(dev(:,2)));
mt=struct('usable_ticks',sum(v),'solved_ticks',sum(rec.solved), ...
    'nonpositive_exit',sum(rec.solved & rec.exitflag<=0), ...
    'optimality_above_tolerance',sum(rec.solved & rec.optimality>cfg.optimalityTolerance), ...
    'bound_hit_fraction',mean(hit),'rho_abs_max',max(abs(rho),[],1), ...
    'rho_norm_mean',mean(vecnorm(rho,2,2)),'cost_median',median(rec.cost(v)), ...
    'cost_max',max(rec.cost(v)),'w_rms',sqrt(mean(rec.wRms(v,:).^2,1)), ...
    'state_minus_measurement_rms',sqrt(mean(dev.^2,1)), ...
    'state_minus_measurement_max',max(abs(dev),[],1), ...
    'solve_time_ms_median',median(rec.solveTimeMs(rec.solved)), ...
    'solve_time_ms_max',max(rec.solveTimeMs(rec.solved)));
% Conditional prediction with ONE common evaluation model (linear measured
% delta/vx + path-station curvature, w=0) for every arm and for nominal.
ev=base; ev.inputReconstruction="linear_measured"; ev.curvatureReconstruction="path_station";
ev.curvaturePath=path;
n=d.n; KS=cell(1,n-1);
for i=1:n-1
    if d.active(i) && d.active(i+1), KS{i}=mhe_joint_kappa_stage(d.U(4,i),d.U(4,i+1),ev); end
end
H=[5,13]; P=struct();
for h=H
    E=struct('mhe',[],'nominal',[],'nominalFromState',[]);
    for k=find(v)'
        if k+h>n || ~all(d.active(k:k+h)), continue; end
        xm=d.Y(:,k); xn=d.Y(:,k); xs=rec.x(k,:)';
        for j=0:h-1
            in=struct('du',d.U(1:3,k+j:k+j+1),'kappaStage',KS{k+j});
            xm=mhe_joint_model(xm,rec.rho(k,:)',zeros(2,1),in,ev);
            xn=mhe_joint_model(xn,zeros(4,1),zeros(2,1),in,ev);
            xs=mhe_joint_model(xs,zeros(4,1),zeros(2,1),in,ev);
        end
        y=d.Y(:,k+h);
        E.mhe(end+1,:)=wrapErr(xm-y); E.nominal(end+1,:)=wrapErr(xn-y);
        E.nominalFromState(end+1,:)=wrapErr(xs-y);
    end
    r=@(A) sqrt(mean(A.^2,1));
    a=r(E.mhe); b=r(E.nominal); c=r(E.nominalFromState);
    P.(sprintf('h%d',h))=struct('samples',size(E.mhe,1),'mhe_ey_rmse_m',a(1), ...
        'nominal_ey_rmse_m',b(1),'nominal_from_mhe_state_ey_rmse_m',c(1), ...
        'mhe_rmse',a,'nominal_rmse',b,'nominal_from_mhe_state_rmse',c);
end
mt.prediction=P;
end

function e=wrapErr(e)
e=e(:)'; e(2)=atan2(sin(e(2)),cos(e(2)));
end
