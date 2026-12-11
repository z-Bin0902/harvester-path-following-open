function report=run_arrival_relinearization(root)
% One approved offline candidate. No retries, parameter tuning, or vehicle.
addpath(fullfile(root,'src'),fullfile(root,'tests','mhe_arrival_relinearization'));
out=fullfile(root,'results','mhe_arrival_relinearization_20261022');
base=fullfile(root,'results','mhe_input_prior_repair_20261021');
global MHE_ARRIVAL_BUDGET
assert(~isfile(fullfile(out,'started.json')),'No automatic second run.');
MHE_ARRIVAL_BUDGET=struct('start_unix',utcnow(),'calls',0,'max_calls',1200, ...
    'max_seconds',3600,'out',out,'status',"preflight");
jsonfile(fullfile(out,'started.json'),MHE_ARRIVAL_BUDGET);budgetSave();
try
    [data,preflight]=prepare(base,out);
    jsonfile(fullfile(out,'preflight.json'),preflight);
    summaries=table();components=table();
    for n=1:12
        q=data{n};[row,comp]=metrics(q.s,q.result,"baseline",false);
        summaries=[summaries;row];components=[components;comp]; %#ok<AGROW>
    end
    writetable(summaries,fullfile(out,'summary.csv'));
    writetable(components,fullfile(out,'components.csv'));
    MHE_ARRIVAL_BUDGET.status="running";budgetSave();
    for n=1:12
        q=data{n};s=q.s;cfg=s.cfg;previous=[];lastRho=zeros(4,1);
        previousJ=NaN;previousA=NaN;pr=mhe_joint_arrival('init',cfg);
        r=emptyResult(numel(s.t));windows=cell(1,numel(s.t));
        for j=s.indices
            budgetCheck();a=max(1,j-cfg.Ne);L=j-a;
            arrivalDiagnostic=[];
            if a>1
                assert(~isempty(previous) && previous.usable && previousJ==j-1 && previousA==a-1, ...
                    'Missing usable time-aligned previous solution.');
                anchor=struct('x',previous.X(:,1),'rho',previous.rho,'w',previous.w(:,1));
                [pr,arrivalDiagnostic]=mhe_relinearized_arrival(cfg,pr,s.Y(:,a-1),s.U(:,a-1),anchor);
            end
            assert(pr.measurementsAbsorbed==a-1,'Leaving observation count mismatch.');
            if isempty(previous),seed=[s.Y(:,a);lastRho;zeros(2*L,1)];
            elseif L<cfg.Ne || j<=cfg.Ne+1,seed=[s.Y(:,a);lastRho;reshape([previous.w,zeros(2,1)],[],1)];
            else,seed=[previous.X(:,2);lastRho;reshape([previous.w(:,2:end),zeros(2,1)],[],1)];end
            p=struct('Y',s.Y(:,a:j),'U',s.U(:,a:j-1),'prior',pr,'cfg',cfg);
            callId=reserveCall(sprintf('relinearized/%02d/t=%.1f',n,s.t(j)));
            sol=mhe_joint_solve(p.Y,p.U,pr,cfg,seed);
            % Persist every returned solution before any post-solve check.
            save(fullfile(out,'calls',sprintf('call_%04d.mat',callId)), ...
                'sol','pr','seed','j','a','n','callId','arrivalDiagnostic','-v7');
            assert(sol.usable,'Nonfinite or infeasible solution: stop without retry.');
            chol(pr.covariance);
            windows{j}=struct('sol',sol,'prior',pr,'seed',seed,'a',a,'j',j,'arrival',arrivalDiagnostic);
            lastRho=sol.rho;previous=sol;previousJ=j;previousA=a;
            r.rho(:,j)=sol.rho;r.state(:,j)=sol.x;r.w(:,j)=sol.w(:,end);
            r.cost(j)=sol.cost;r.cost_parts(:,j)=sol.costParts;r.usable(j)=sol.usable;
            r.exitflag(j)=sol.exitflag;r.iterations(j)=sol.iterations;r.optimality(j)=sol.optimality;
            r.function_count(j)=sol.functionCount;r.solve_ms(j)=sol.solveTimeMs;
            r.prior_rho(:,j)=pr.mean(5:8);r.prior_mean(:,j)=pr.mean;r.prior_covariance(:,:,j)=pr.covariance;
            r.prior_state_error(:,j)=pr.mean(1:4)-s.Y(:,a);
            r.prior_parameter_error(:,j)=pr.mean(5:8)-s.referenceRho(:,a);
            r.absorbed_count(j)=pr.measurementsAbsorbed;
            nuisance=[1:4,9:numel(sol.z)];measurementRows=9:8+4*(L+1);processRows=9+4*(L+1):size(sol.jacobian,1);
            [r.data_singular(:,j),r.data_weak_direction(:,j)]=information(sol.jacobian(measurementRows,:),nuisance);
            r.process_regularized_singular(:,j)=information(sol.jacobian([measurementRows,processRows],:),nuisance);
            r.total_singular(:,j)=information(sol.jacobian,nuisance);
            % Truth is used only for analysis after the estimator returns.
            truthZ=[s.Y(:,a);s.referenceRho(:,j);zeros(2*L,1)];
            truthEv=mhe_joint_solve('evaluate',p,truthZ);
            r.truth_cost_parts(:,j)=truthEv.costParts;
            r.truth_parameter_gradient(:,j)=truthEv.gradient(5:8);
            r.truth_measurement_error(j)=max(abs(truthEv.X-p.Y),[],'all');
            r.actual_gradient_inf(j)=norm(sol.gradient,Inf);
            budgetCheck();
        end
        [r.common_prediction_errors,r.prediction_indices]=forecast(s,r);
        [row,comp]=metrics(s,r,"relinearized",true);
        save(fullfile(out,sprintf('synthetic_relinearized_%02d.mat',n)),'r','s','windows','row','comp','-v7');
        summaries=[summaries;row];components=[components;comp]; %#ok<AGROW>
        writetable(summaries,fullfile(out,'summary.csv'));writetable(components,fullfile(out,'components.csv'));
        budgetSave();fprintf('ARRIVAL sequence=%02d calls=%d rho=%.8g prediction=%.8g gate=%d\n', ...
            n,MHE_ARRIVAL_BUDGET.calls,row.rho_rmse,row.mhe_prediction_rmse,row.constant_gate_pass);
    end
    assert(MHE_ARRIVAL_BUDGET.calls==1200 && height(summaries)==24);
    target=summaries(summaries.mode=="relinearized" & ~summaries.drifting & summaries.nonzero_input,:);
    report=struct('optimization_calls',MHE_ARRIVAL_BUDGET.calls,'completed_new_cases',12,'reused_baseline_cases',12, ...
        'elapsed_seconds',utcnow()-MHE_ARRIVAL_BUDGET.start_unix, ...
        'constant_pass_count',sum(target.constant_gate_pass),'constant_required',3, ...
        'performance_passed',all(target.constant_gate_pass),'vehicle_extension_stopped',true, ...
        'new_vehicle_trajectories',0,'training_updates',0,'critic_updates',0,'conclusion_allowed',false);
    budgetCheck();MHE_ARRIVAL_BUDGET.status="completed_no_extension";budgetSave();
    jsonfile(fullfile(out,'execution_report.json'),report);
catch exception
    MHE_ARRIVAL_BUDGET.status="stopped_no_retry";budgetSave();
    jsonfile(fullfile(out,'failure.json'),struct('identifier',exception.identifier,'message',exception.message,'stack',{exception.stack}));
    rethrow(exception)
end
end

function [data,report]=prepare(base,out)
data=cell(12,1);
report=struct('passed',false,'prior_max_error',0,'state_max_error',0,'cost_scaled_error',0, ...
    'baseline_forecast_error',0,'old_anchor_mean_error',0,'old_anchor_covariance_error',0, ...
    'affine_marginal_mean_error',0,'affine_profile_cost_error',0,'observation_count_error',0,'optimization_calls',0);
for n=1:12
    budgetCheck();q=load(fullfile(base,sprintf('synthetic_combined_%02d.mat',n)));
    e=load(fullfile(base,sprintf('partial_combined_synthetic_%02d.mat',n)));
    s=q.s;cfg=s.cfg;assert(string(cfg.inputReconstruction)=="zoh");
    assert(string(cfg.arrivalConstraint)=="box_mean_projection" && numel(s.indices)==100);
    assert(isequal(s.indices,2:101) && numel(s.t)==101 && cfg.Ne==10);
    pr=mhe_joint_arrival('init',cfg);
    for j=s.indices
        a=max(1,j-cfg.Ne);
        if a>1,pr=mhe_joint_arrival('shift',cfg,pr,s.Y(:,a-1),s.U(:,a-1));end
        report.prior_max_error=max(report.prior_max_error,max(abs(pr.mean(5:8)-q.result.prior_rho(:,j))));
        assert(pr.measurementsAbsorbed==a-1);
    end
    report.prior_max_error=max([report.prior_max_error;abs(pr.mean-e.pr.mean);abs(pr.covariance(:)-e.pr.covariance(:))]);
    p=struct('Y',s.Y(:,a:j),'U',s.U(:,a:j-1),'prior',pr,'cfg',cfg);
    ev=mhe_joint_solve('evaluate',p,e.sol.z);
    assert(max(abs(e.sol.rho-q.result.rho(:,j)))<=2e-5);
    assert(max(abs(e.sol.x-q.result.state(:,j)))<=2e-5);
    report.state_max_error=max(report.state_max_error,max(abs(ev.X-e.sol.X),[],'all'));
    report.cost_scaled_error=max(report.cost_scaled_error,abs(ev.cost-e.sol.cost)/max(1,abs(e.sol.cost)));
    [err,ids]=forecast(s,q.result);assert(isequal(ids,q.result.prediction_indices));
    report.baseline_forecast_error=max(report.baseline_forecast_error,max(abs(err-q.result.common_prediction_errors),[],'all'));
    % Use deterministic nontrivial anchors to test affine Gaussian elimination.
    p0=mhe_joint_arrival('init',cfg);y=[.04;-.015;.03;-.01];u=s.U(:,2);
    anchor=struct('x',[.03;-.02;.04;-.03],'rho',[.1;-.08;.06;-.04],'w',[.02;-.015]);
    [pn,d]=mhe_relinearized_arrival(cfg,p0,y,u,anchor);
    mp=d.posterior_mean;Pp=d.posterior_covariance;
    oldAnchor=struct('x',mp(1:4),'rho',mp(5:8),'w',zeros(2,1));
    pn0=mhe_relinearized_arrival(cfg,p0,y,u,oldAnchor);
    old=mhe_joint_arrival('shift',cfg,p0,y,u);
    report.old_anchor_mean_error=max(report.old_anchor_mean_error,max(abs(pn0.mean-old.mean)));
    report.old_anchor_covariance_error=max(report.old_anchor_covariance_error,max(abs(pn0.covariance-old.covariance),[],'all'));
    mu=[mp;zeros(2,1)];Sigma=blkdiag(Pp,diag(cfg.processStd.^2));T=[d.F,d.G];
    b=[d.fbar-d.J*[anchor.x;anchor.rho;anchor.w];zeros(4,1)];
    meanIndependent=b+T*mu;
    report.affine_marginal_mean_error=max(report.affine_marginal_mean_error,max(abs(meanIndependent-pn.mean)));
    delta=.01*cos((1:8).');precision=Sigma\eye(10);
    kkt=[precision,T';T,zeros(8)];solution=kkt\[zeros(10,1);delta];
    direct=solution(1:10)'*precision*solution(1:10);
    marginal=delta'*(pn.covariance\delta);
    report.affine_profile_cost_error=max(report.affine_profile_cost_error,abs(direct-marginal)/max(1,abs(direct)));
    assert(norm(T*solution(1:10)-delta,Inf)<=1e-10);
    report.observation_count_error=max(report.observation_count_error,abs(pn.measurementsAbsorbed-p0.measurementsAbsorbed-1));
    assert(d.measurement_factors_absorbed==1 && d.retained_measurements_absorbed==0);
    chol(pn.covariance);data{n}=q;
    jsonfile(fullfile(out,'preflight_progress.json'),report);
end
report.production_solver_path=which('mhe_joint_solve');
assert(strcmp(report.production_solver_path,fullfile(fileparts(fileparts(base)),'src','mhe_joint_solve.m')));
assert(report.prior_max_error<=1e-10 && report.state_max_error<=2e-5 && report.cost_scaled_error<=1e-4);
assert(report.baseline_forecast_error<=1e-7);
assert(report.old_anchor_mean_error<=1e-10 && report.old_anchor_covariance_error<=1e-10);
assert(report.affine_marginal_mean_error<=1e-10 && report.affine_profile_cost_error<=1e-9 && report.observation_count_error==0);
report.passed=true;
end

function r=emptyResult(nt)
r=struct('rho',nan(4,nt),'state',nan(4,nt),'w',nan(2,nt),'cost',nan(1,nt), ...
    'cost_parts',nan(3,nt),'usable',false(1,nt),'exitflag',nan(1,nt),'iterations',nan(1,nt), ...
    'optimality',nan(1,nt),'function_count',nan(1,nt),'solve_ms',nan(1,nt),'prior_rho',nan(4,nt), ...
    'prior_mean',nan(8,nt),'prior_covariance',nan(8,8,nt),'prior_state_error',nan(4,nt), ...
    'prior_parameter_error',nan(4,nt),'absorbed_count',nan(1,nt), ...
    'data_singular',nan(4,nt),'process_regularized_singular',nan(4,nt),'total_singular',nan(4,nt), ...
    'data_weak_direction',nan(4,nt),'truth_cost_parts',nan(3,nt), ...
    'truth_parameter_gradient',nan(4,nt),'truth_measurement_error',nan(1,nt),'actual_gradient_inf',nan(1,nt));
end
function [sv,weak]=information(J,nuisance)
jp=J(:,5:8);jn=J(:,nuisance);jp=jp-jn*pinv(jn,1e-10)*jp;
[~,ss,vv]=svd(jp,0);sv=diag(ss);weak=vv(:,end);
end
function [errors,ids]=forecast(s,r)
ids=11:5:size(s.U,2)-4;errors=zeros(numel(ids),2,4);
for i=1:numel(ids)
    j=ids(i);
    for mode=1:2
        rho=zeros(4,1);if mode==2,rho=r.rho(:,j);end
        x=s.Y(:,j);
        for h=j:j+4,x=mhe_joint_model(x,rho,zeros(2,1),s.U(:,h),s.cfg);end
        errors(i,mode,:)=x-s.Y(:,j+5);
    end
end
end
function [row,comp]=metrics(s,r,mode,isNew)
idx=s.indices;mask=idx(s.t(idx)>=15);rhoErr=r.rho(:,mask)-s.referenceRho(:,mask);
pred=r.common_prediction_errors;sc=s.cfg.measurementStd;
scaled=squeeze(sqrt(mean((pred./reshape(sc,1,1,4)).^2,[1,3])));
channel=squeeze(sqrt(mean(pred.^2,1)));
prmse=sqrt(mean(rhoErr.^2,2));drifting=any(abs(s.referenceRho(:,end)-s.referenceRho(:,1))>1e-12);
nonzero=any(abs(s.U(1,:))>0);gate=all(prmse<=.02) && scaled(2)<scaled(1);
if drifting || ~nonzero,gate=false;end
minInfo=NaN;truthArrival=NaN;optimalityMax=NaN;trueCandidateBetter=NaN;
if isNew
    minInfo=median(r.data_singular(4,mask));truthArrival=mean(r.truth_cost_parts(1,mask));
    optimalityMax=max(r.optimality(idx));trueCandidateBetter=mean(sum(r.truth_cost_parts(:,mask),1)<r.cost(mask)-1e-12);
end
row=table(string(mode),s.id,s.speed,drifting,nonzero,numel(idx)*double(isNew), ...
    sqrt(mean(rhoErr.^2,'all')),max(abs(rhoErr),[],'all'),sqrt(mean((r.state(:,mask)-s.Y(:,mask)).^2,'all')), ...
    scaled(1),scaled(2),sum(prmse<=.02),gate,mean(r.usable(idx)),sum(r.exitflag(idx)<=0), ...
    mean(r.cost_parts(1,mask)),mean(r.cost_parts(2,mask)),mean(r.cost_parts(3,mask)), ...
    max(r.solve_ms(idx)),minInfo,truthArrival,optimalityMax,trueCandidateBetter, ...
    'VariableNames',{'mode','sequence','speed_mps','drifting','nonzero_input','new_calls','rho_rmse','rho_max', ...
    'state_rmse','nominal_prediction_rmse','mhe_prediction_rmse','parameters_passed','constant_gate_pass', ...
    'usable_fraction','nonpositive_exit_count','mean_arrival_cost','mean_measurement_cost','mean_process_cost', ...
    'max_solve_ms','data_min_singular_median','truth_arrival_cost_mean','optimality_max','truth_candidate_better_fraction'});
comp=table();
for k=1:4
    rr=table(string(mode),s.id,s.speed,drifting,nonzero,k,prmse(k),mean(rhoErr(k,:)), ...
        r.rho(k,end),s.referenceRho(k,end),channel(1,k),channel(2,k), ...
        'VariableNames',{'mode','sequence','speed_mps','drifting','nonzero_input','component','rho_rmse','rho_bias', ...
        'rho_final','truth_final','nominal_prediction_rmse','mhe_prediction_rmse'});
    comp=[comp;rr]; %#ok<AGROW>
end
end
function callId=reserveCall(tag)
global MHE_ARRIVAL_BUDGET
budgetCheck();assert(MHE_ARRIVAL_BUDGET.calls<MHE_ARRIVAL_BUDGET.max_calls,'Optimization limit reached.');
MHE_ARRIVAL_BUDGET.calls=MHE_ARRIVAL_BUDGET.calls+1;callId=MHE_ARRIVAL_BUDGET.calls;
fid=fopen(fullfile(MHE_ARRIVAL_BUDGET.out,'calls.csv'),'a');assert(fid>=0);
fprintf(fid,'%d,%.6f,%s\n',callId,utcnow(),tag);fclose(fid);budgetSave();
end
function budgetCheck()
global MHE_ARRIVAL_BUDGET
assert(utcnow()-MHE_ARRIVAL_BUDGET.start_unix<MHE_ARRIVAL_BUDGET.max_seconds,'Time limit reached.');
end
function budgetSave()
global MHE_ARRIVAL_BUDGET
MHE_ARRIVAL_BUDGET.elapsed_seconds=utcnow()-MHE_ARRIVAL_BUDGET.start_unix;
jsonfile(fullfile(MHE_ARRIVAL_BUDGET.out,'budget.json'),MHE_ARRIVAL_BUDGET);
end
function t=utcnow(),t=posixtime(datetime('now','TimeZone','UTC'));end
function jsonfile(path,value)
fid=fopen(path,'w');assert(fid>=0);c=onCleanup(@()fclose(fid));fprintf(fid,'%s\n',jsonencode(value,PrettyPrint=true));
end
