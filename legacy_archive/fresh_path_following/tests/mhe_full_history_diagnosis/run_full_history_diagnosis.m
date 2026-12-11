function report=run_full_history_diagnosis(root)
% Approved finite diagnostic program. No added vehicle, training, or retry.
addpath(fullfile(root,'src'),fullfile(root,'tests','mhe_full_history_diagnosis'));
out=fullfile(root,'results','mhe_full_history_diagnosis_20261022');
base=fullfile(root,'results','mhe_input_prior_repair_20261021');
old=fullfile(root,'results','mhe_parameter_residual_ablation_20261022');
rel=fullfile(root,'results','mhe_arrival_relinearization_20261022');
global FULL_HISTORY_BUDGET
assert(~isfile(fullfile(out,'started.json')),'No second numerical run.');
FULL_HISTORY_BUDGET=struct('start_unix',utcnow(),'calls',0,'max_calls',1077, ...
    'max_seconds',7200,'prediction_calls',0,'max_prediction_calls',216,'out',out,'status','preflight');
jsonfile(fullfile(out,'started.json'),FULL_HISTORY_BUDGET);budgetSave();
rows=struct([]);decisions=struct([]);
try
    priorFile=load(fullfile(old,'common_priors.mat'),'priors');priors=priorFile.priors;
    [data,preflight]=prepare(base,priors,root);jsonfile(fullfile(out,'preflight.json'),preflight);
    FULL_HISTORY_BUDGET.status='running';budgetSave();
    for n=[1,5,9]
        q=data{n};s=q.s;
        ref=referenceResult(s,q.result,'rolling_baseline');rows=append(rows,ref);
        re=load(fullfile(rel,sprintf('synthetic_relinearized_%02d.mat',n)),'r');
        ref=referenceResult(s,re.r,'rolling_relinearized');rows=append(rows,ref);
        jsonfile(fullfile(out,'summary.json'),rows);
        ids=[11:5:71,76:101];
        [r,g]=runGroup(s,n,'basic',ids,[],out);rows=append(rows,g);jsonfile(fullfile(out,'summary.json'),rows);
        d=struct('sequence',n,'speed_mps',s.speed,'basic_reliable',g.attribution_eligible, ...
            'downstream_stopped',~g.attribution_eligible,'warm_started',false,'reason',g.stop_reason);
        if g.attribution_eligible
            for mode={'prior_only','process_only','full'}
                [r,g]=runGroup(s,n,mode{1},ids,[],out);rows=append(rows,g);jsonfile(fullfile(out,'summary.json'),rows);
                if ~g.complete
                    d.downstream_stopped=true;d.reason=g.stop_reason;break
                end
                if strcmp(mode{1},'full') && g.attribution_eligible
                    [~,warm]=runGroup(s,n,'rolling_warm',ids,struct('r',r,'priors',{priors{n}}),out);
                    rows=append(rows,warm);jsonfile(fullfile(out,'summary.json'),rows);
                    d.warm_started=true;
                end
            end
        end
        decisions=append(decisions,d);jsonfile(fullfile(out,'decisions.json'),decisions);
    end
    % Predeclared negative controls do not inherit parameter recovery gates.
    for n=[2,6,10]
        s=data{n}.s;
        for mode={'basic','prior_only','process_only','full'}
            [~,g]=runGroup(s,n,mode{1},101,[],out);rows=append(rows,g);
            jsonfile(fullfile(out,'summary.json'),rows);
        end
    end
    report=struct('execution_completed',true,'optimization_calls',FULL_HISTORY_BUDGET.calls, ...
        'prediction_calls',FULL_HISTORY_BUDGET.prediction_calls,'max_calls',1077,'max_seconds',7200, ...
        'elapsed_seconds',utcnow()-FULL_HISTORY_BUDGET.start_unix, ...
        'new_vehicle_trajectories',0,'training_updates',0,'critic_updates',0, ...
        'production_updates',0,'automatic_retries',0,'conclusion_allowed',false,'stop_gate_applied',true);
    budgetCheck();FULL_HISTORY_BUDGET.status='computations_complete_no_extension';budgetSave();
    jsonfile(fullfile(out,'execution_report.json'),report);
catch exception
    FULL_HISTORY_BUDGET.status='stopped_no_retry';budgetSave();
    jsonfile(fullfile(out,'failure.json'),struct('identifier',exception.identifier,'message',exception.message,'stack',{exception.stack}));
    rethrow(exception)
end
end

function [r,g]=runGroup(s,n,mode,ids,context,out)
nt=numel(s.t);r=struct('rho',nan(4,nt),'state',nan(4,nt),'cost',nan(1,nt), ...
    'cost_parts',nan(3,nt),'truth_cost_parts',nan(3,nt),'truth_violation',nan(1,nt), ...
    'exitflag',nan(1,nt),'optimality',nan(1,nt),'violation',nan(1,nt), ...
    'start_difference',nan(4,nt),'start_cost_difference',nan(1,nt), ...
    'selected_start',nan(1,nt),'call_ids',nan(2,nt),'truth_better',false(1,nt), ...
    'selected', {cell(1,nt)},'requested_indices',ids,'completed_indices',[], ...
    'information_singular',nan(4,nt),'data_singular',nan(4,nt), ...
    'warm_seed_cost',nan(1,nt),'old_solution_same_objective_cost',nan(1,nt), ...
    'prediction_errors',[],'prediction_indices',[],'stop_reason','');
warm=strcmp(mode,'rolling_warm');negative=~any(abs(s.U(1,:))>0);
for j=ids
    budgetCheck();cfg=s.cfg;
    if warm
        a=j-cfg.Ne;pr=context.priors{j};full=context.r.selected{j};
        seed=[full.X(:,a);full.rho;reshape(full.w(:,a:j-1),[],1)];
        p=struct('Y',s.Y(:,a:j),'U',s.U(:,a:j-1),'prior',pr,'cfg',cfg);
        ev=full_history_solve('evaluate',p,seed,'full');r.warm_seed_cost(j)=ev.cost;
        starts=1;solverMode='full';
    else
        a=1;cfg.Ne=j-1;pr=mhe_joint_arrival('init',cfg);
        p=struct('Y',s.Y(:,1:j),'U',s.U(:,1:j-1),'prior',pr,'cfg',cfg);
        starts=1:2;solverMode=mode;
    end
    candidates=cell(1,numel(starts));
    for k=starts
        if ~warm,seed=[s.Y(:,1);-.2*(k-1)*ones(4,1);zeros(2*(j-1),1)];end
        callId=reserveCall(sprintf('%s/%02d/t=%.1f/start=%d',mode,n,s.t(j),k));
        sol=full_history_solve(p,seed,solverMode);
        save(fullfile(out,'calls',sprintf('call_%04d.mat',callId)), ...
            'sol','seed','pr','j','a','n','mode','k','callId','-v7');
        assert(sol.usable,'Unusable numerical solution: stop without retry.');
        candidates{k}=sol;r.call_ids(k,j)=callId;budgetCheck();
    end
    % Choose without truth. Positive solver termination takes precedence.
    good=cellfun(@(x)x.converged,candidates);costs=cellfun(@(x)x.cost,candidates);
    pool=find(good);if isempty(pool),pool=1:numel(candidates);end
    [~,ii]=min(costs(pool));selected=pool(ii);sol=candidates{selected};
    r.selected{j}=sol;r.selected_start(j)=selected;r.completed_indices(end+1)=j;
    r.rho(:,j)=sol.rho;r.state(:,j)=sol.x;r.cost(j)=sol.cost;r.cost_parts(:,j)=sol.costParts;
    r.exitflag(j)=sol.exitflag;r.optimality(j)=sol.optimality;r.violation(j)=sol.violation;
    if ~warm
        r.start_difference(:,j)=abs(candidates{1}.rho-candidates{2}.rho);
        r.start_cost_difference(j)=abs(costs(1)-costs(2));
    end
    % Truth enters here only, after both predetermined solves and selection.
    truthZ=[s.Y(:,a);s.referenceRho(:,j);zeros(2*(j-a),1)];
    truth=full_history_solve('evaluate',p,truthZ,solverMode);
    r.truth_cost_parts(:,j)=truth.costParts;
    r.truth_violation(j)=max([0;truth.lower-truthZ;truthZ-truth.upper;truth.c]);
    assert(r.truth_violation(j)<=cfg.runtime.constraintTolerance,'Expected constant-data feasible candidate is invalid.');
    r.truth_better(j)=sol.cost>truth.cost+cfg.optimalityTolerance*max(1,abs(truth.cost));
    nuisance=1:4;if ismember(solverMode,{'process_only','full'}),nuisance=[nuisance,9:numel(sol.z)];end
    r.data_singular(:,j)=information(sol.jacobian(sol.measurementRows,:),nuisance);
    r.information_singular(:,j)=information(sol.jacobian,nuisance);
    if warm
        baseline=load(fullfile(fileparts(out),'mhe_input_prior_repair_20261021',sprintf('synthetic_combined_%02d.mat',n)),'result');
        r.old_solution_same_objective_cost(j)=baseline.result.cost(j);
    end
    save(fullfile(out,sprintf('partial_%s_%02d.mat',mode,n)),'r','s','mode','n','-v7');
    if ~any(good)
        r.stop_reason='Both prescribed starts (or the single warm start) lack positive solver termination.';break
    end
end
complete=isequal(r.completed_indices,ids);
if complete && ~negative && ~warm
    [r.prediction_errors,r.prediction_indices]=forecast(s,r);
elseif complete && warm
    % Warm runs count as original rolling diagnostics, not another forecast group.
    r.prediction_errors=[];r.prediction_indices=[];
end
g=metrics(s,r,mode,complete,negative,warm);
if warm && complete
    % Parameter gate is sufficient to separate warm recovery from the old trajectory.
    % No unbudgeted extra model forecasts are generated.
    g.attribution_eligible=g.parameter_pass && g.numerical_pass;
end
if strcmp(mode,'basic') && ~g.attribution_eligible && isempty(g.stop_reason)
    g.stop_reason='Basic identifiability/recovery gate failed: downstream attribution for this speed stopped.';
end
save(fullfile(out,sprintf('group_%s_%02d.mat',mode,n)),'r','s','g','mode','n','-v7');
jsonfile(fullfile(out,sprintf('group_%s_%02d.json',mode,n)),g);
fprintf('FULLHISTORY %s sequence=%02d completed=%d calls=%d rho=%.8g parameter=%d prediction=%d reliable=%d\n', ...
    mode,n,numel(r.completed_indices),sum(isfinite(r.call_ids),'all'),g.rho_rmse,g.parameter_pass,g.prediction_pass,g.attribution_eligible);
end

function g=metrics(s,r,mode,complete,negative,warm)
idx=r.completed_indices;mask=idx(s.t(idx)>=15);err=r.rho(:,mask)-s.referenceRho(:,mask);
prmse=sqrt(mean(err.^2,2));pred=NaN;nom=NaN;channel=nan(1,4);
if ~isempty(r.prediction_errors)
    scale=s.cfg.measurementStd;pred=sqrt(mean((r.prediction_errors./scale).^2,'all'));
    channel=sqrt(mean(r.prediction_errors.^2,2)).';
    q=load(fullfile(fileparts(fileparts(mfilename('fullpath'))),'..','results','mhe_input_prior_repair_20261021', ...
        sprintf('synthetic_combined_%02d.mat',s.id)),'result');
    ref=squeeze(q.result.common_prediction_errors(:,1,:)).';nom=sqrt(mean((ref./scale).^2,'all'));
    assert(isequal(r.prediction_indices,q.result.prediction_indices));
end
stable=warm || (complete && all(r.start_difference(:,mask)<=.002,'all'));
numerical=complete && all(r.exitflag(idx)>0) && all(r.violation(idx)<=1e-6);
parameter=~negative && complete && numel(mask)==26 && all(prmse<=.02);
prediction=~negative && ~warm && complete && pred<nom;
truthBetter=sum(r.truth_better(idx));truthGate=~strcmp(mode,'basic') || truthBetter==0;
g=struct('mode',mode,'sequence',s.id,'speed_mps',s.speed,'negative_control',negative,'reused',false, ...
    'complete',complete,'completed_times',numel(idx),'new_calls',sum(isfinite(r.call_ids),'all'), ...
    'rho_rmse',sqrt(mean(err.^2,'all')),'parameter_rmse',prmse.','parameters_passed',sum(prmse<=.02), ...
    'rho_final',r.rho(:,end).','parameter_pass',parameter,'prediction_rmse',pred,'nominal_prediction_rmse',nom, ...
    'prediction_channel_rmse',channel,'prediction_pass',prediction,'performance_pass',parameter && prediction, ...
    'numerical_pass',numerical,'stable_last5s',stable,'attribution_eligible',parameter && prediction && numerical && stable && truthGate, ...
    'nonpositive_selected',sum(r.exitflag(idx)<=0),'max_optimality',max(r.optimality(idx)), ...
    'max_start_difference',max(r.start_difference(:,idx),[],'all'), ...
    'max_start_difference_last5s',max(r.start_difference(:,mask),[],'all'), ...
    'truth_better_times',truthBetter,'mean_cost_parts_last5s',mean(r.cost_parts(:,mask),2).', ...
    'mean_truth_cost_parts_last5s',mean(r.truth_cost_parts(:,mask),2).', ...
    'data_min_singular_last5s',median(r.data_singular(4,mask)), ...
    'regularized_min_singular_last5s',median(r.information_singular(4,mask)), ...
    'stop_reason',r.stop_reason);
end

function g=referenceResult(s,old,mode)
ids=[11:5:71,76:101];mask=76:101;err=old.rho(:,mask)-s.referenceRho(:,mask);
prmse=sqrt(mean(err.^2,2));pred=sqrt(mean((old.common_prediction_errors./reshape(s.cfg.measurementStd,1,1,4)).^2,[1,3]));
g=struct('mode',mode,'sequence',s.id,'speed_mps',s.speed,'negative_control',false,'reused',true, ...
    'complete',true,'completed_times',39,'new_calls',0,'rho_rmse',sqrt(mean(err.^2,'all')), ...
    'parameter_rmse',prmse.','parameters_passed',sum(prmse<=.02),'rho_final',old.rho(:,end).', ...
    'parameter_pass',all(prmse<=.02),'prediction_rmse',pred(2),'nominal_prediction_rmse',pred(1), ...
    'prediction_channel_rmse',reshape(sqrt(mean(old.common_prediction_errors(:,2,:).^2,1)),1,4), ...
    'prediction_pass',pred(2)<pred(1),'performance_pass',all(prmse<=.02) && pred(2)<pred(1), ...
    'numerical_pass',all(old.exitflag(ids)>0),'stable_last5s',false,'attribution_eligible',false, ...
    'nonpositive_selected',sum(old.exitflag(ids)<=0),'max_optimality',NaN,'max_start_difference',NaN, ...
    'max_start_difference_last5s',NaN,'truth_better_times',NaN,'mean_cost_parts_last5s',mean(old.cost_parts(:,mask),2).', ...
    'mean_truth_cost_parts_last5s',nan(1,3),'data_min_singular_last5s',NaN,'regularized_min_singular_last5s',NaN,'stop_reason','Reused frozen result.');
end

function [errors,ids]=forecast(s,r)
global FULL_HISTORY_BUDGET
ids=11:5:96;errors=zeros(4,numel(ids));
for k=1:numel(ids)
    budgetCheck();assert(FULL_HISTORY_BUDGET.prediction_calls<FULL_HISTORY_BUDGET.max_prediction_calls);
    FULL_HISTORY_BUDGET.prediction_calls=FULL_HISTORY_BUDGET.prediction_calls+1;budgetSave();
    j=ids(k);x=s.Y(:,j);assert(all(isfinite(r.rho(:,j))));
    for h=j:j+4,x=mhe_joint_model(x,r.rho(:,j),zeros(2,1),s.U(:,h),s.cfg);end
    errors(:,k)=x-s.Y(:,j+5);
end
end

function [data,report]=prepare(base,priors,root)
report=struct('passed',false,'optimization_calls',0,'production_equivalence_error',0, ...
    'prior_equivalence_error',0,'saved_cost_relative_error',0,'derivative_relative_error',0);
data=cell(12,1);
for n=[1,2,5,6,9,10]
    budgetCheck();q=load(fullfile(base,sprintf('synthetic_combined_%02d.mat',n)));s=q.s;cfg=s.cfg;
    assert(s.id==n && numel(s.t)==101 && isequal(s.indices,2:101) && cfg.Ne==10);
    assert(string(cfg.inputReconstruction)=="zoh" && cfg.maxIterations==80);
    assert(all(abs(s.referenceRho-s.referenceRho(:,1))<=1e-12,'all'));
    pr=mhe_joint_arrival('init',cfg);
    for j=s.indices
        a=max(1,j-10);if a>1,pr=mhe_joint_arrival('shift',cfg,pr,s.Y(:,a-1),s.U(:,a-1));end
        oldpr=priors{n}{j};report.prior_equivalence_error=max([report.prior_equivalence_error; ...
            abs(pr.mean-oldpr.mean);abs(pr.covariance(:)-oldpr.covariance(:))]);
    end
    e=load(fullfile(base,sprintf('partial_combined_synthetic_%02d.mat',n)),'sol');
    p=struct('Y',s.Y(:,91:101),'U',s.U(:,91:100),'prior',pr,'cfg',cfg);
    ev=full_history_solve('evaluate',p,e.sol.z,'full');
    report.saved_cost_relative_error=max(report.saved_cost_relative_error,abs(ev.cost-e.sol.cost)/max(1,abs(e.sol.cost)));
    for N=[10,100]
        cfg.Ne=N;p=struct('Y',s.Y(:,1:N+1),'U',s.U(:,1:N),'prior',mhe_joint_arrival('init',cfg),'cfg',cfg);
        z=[s.Y(:,1)+.002*cos((1:4).');-.05*ones(4,1);zeros(2*N,1)];
        prod=mhe_joint_solve('evaluate',p,z);
        for mode={'basic','prior_only','process_only','full'}
            de=full_history_solve('evaluate',p,z,mode{1});
            keepPrior=ismember(mode{1},{'prior_only','full'});expected=prod.costParts;expected(1)=expected(1)*keepPrior;
            report.production_equivalence_error=max([report.production_equivalence_error; ...
                abs(de.X(:)-prod.X(:));abs(de.c-prod.c);abs(de.constraintGradient(:)-prod.constraintGradient(:));abs(de.cost-sum(expected))]);
            if ~keepPrior
                assert(isequal(de.residual,prod.residual(9:end)) && isequal(de.jacobian,prod.jacobian(9:end,:)));
            else,assert(isequal(de.gradient,prod.gradient));end
            if ismember(mode{1},{'basic','prior_only'}),assert(all(de.lower(9:end)==0) && all(de.upper(9:end)==0));end
            if n==9
                direction=cos((1:numel(z)).');direction=direction/norm(direction);h=1e-6;
                plus=full_history_solve('evaluate',p,z+h*direction,mode{1});minus=full_history_solve('evaluate',p,z-h*direction,mode{1});
                fd=(plus.residual-minus.residual)/(2*h);analytic=de.jacobian*direction;
                report.derivative_relative_error=max(report.derivative_relative_error,max(abs(fd-analytic))/max(1,max(abs(analytic))));
            end
        end
    end
    data{n}=q;
end
assert(strcmp(which('mhe_joint_solve'),fullfile(root,'src','mhe_joint_solve.m')));
assert(report.production_equivalence_error<=1e-10 && report.prior_equivalence_error<=1e-10);
assert(report.saved_cost_relative_error<=1e-4 && report.derivative_relative_error<=2e-5);
report.passed=true;
end

function sv=information(J,nuisance)
jp=J(:,5:8);jn=J(:,nuisance);jp=jp-jn*pinv(jn,1e-10)*jp;
sv=svd(jp,0);assert(numel(sv)==4);
end
function rows=append(rows,row),if isempty(rows),rows=row;else,rows(end+1)=row;end,end
function callId=reserveCall(tag)
global FULL_HISTORY_BUDGET
budgetCheck();assert(FULL_HISTORY_BUDGET.calls<FULL_HISTORY_BUDGET.max_calls,'Optimization budget exhausted.');
FULL_HISTORY_BUDGET.calls=FULL_HISTORY_BUDGET.calls+1;callId=FULL_HISTORY_BUDGET.calls;
fid=fopen(fullfile(FULL_HISTORY_BUDGET.out,'calls.csv'),'a');assert(fid>=0);
fprintf(fid,'%d,%.6f,%s\n',callId,utcnow(),tag);fclose(fid);budgetSave();
end
function budgetCheck()
global FULL_HISTORY_BUDGET
assert(utcnow()-FULL_HISTORY_BUDGET.start_unix<FULL_HISTORY_BUDGET.max_seconds,'Numerical time budget exhausted.');
end
function budgetSave()
global FULL_HISTORY_BUDGET
FULL_HISTORY_BUDGET.elapsed_seconds=utcnow()-FULL_HISTORY_BUDGET.start_unix;
jsonfile(fullfile(FULL_HISTORY_BUDGET.out,'budget.json'),FULL_HISTORY_BUDGET);
end
function t=utcnow(),t=posixtime(datetime('now','TimeZone','UTC'));end
function jsonfile(path,value)
fid=fopen(path,'w');assert(fid>=0);c=onCleanup(@()fclose(fid));fprintf(fid,'%s\n',jsonencode(value,PrettyPrint=true));
end
