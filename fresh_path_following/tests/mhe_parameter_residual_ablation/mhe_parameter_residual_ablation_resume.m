function report=mhe_parameter_residual_ablation_resume(root)
% Approved, bounded offline diagnostics. No vehicle, training, or retries.
addpath(fullfile(root,'src'),fullfile(root,'tests','mhe_parameter_residual_ablation'));
original=fullfile(root,'results','mhe_parameter_residual_ablation_20261022');
out=fullfile(original,'authorized_completion');
base=fullfile(root,'results','mhe_input_prior_repair_20261021');
global MHE_ABLATION_BUDGET
assert(~isfile(fullfile(out,'started.json')),'One authorized completion only.');
MHE_ABLATION_BUDGET=jsondecode(fileread(fullfile(original,'budget.json')));
assert(MHE_ABLATION_BUDGET.calls==429 && MHE_ABLATION_BUDGET.max_calls==3600);
assert(string(MHE_ABLATION_BUDGET.status)=="stopped_no_retry");
MHE_ABLATION_BUDGET.max_calls=3629;MHE_ABLATION_BUDGET.out=out;
MHE_ABLATION_BUDGET.status="authorized_completion_preflight";
budgetCheck();jsonfile(fullfile(out,'started.json'),MHE_ABLATION_BUDGET);budgetSave();
try
    [data,priors,preflight]=prepare(base,out);
    jsonfile(fullfile(out,'preflight.json'),preflight);
    modes=["no_process","no_parameter_prior","neither"];
    summaries=readtable(fullfile(original,'summary.csv'),'TextType','string');
    components=readtable(fullfile(original,'components.csv'),'TextType','string');
    assert(height(summaries)==16 && height(components)==64);
    assert(sum(summaries.mode=="baseline")==12 && sum(summaries.mode=="no_process")==4);
    writetable(summaries,fullfile(out,'summary.csv'));
    writetable(components,fullfile(out,'components.csv'));
    MHE_ABLATION_BUDGET.status="running";budgetSave();
    for mode=modes
        for n=1:12
            if mode=="no_process" && n<=4,continue;end
            q=data{n};s=q.s;cfg=s.cfg;previous=[];lastRho=zeros(4,1);
            r=emptyResult(numel(s.t));windows=cell(1,numel(s.t));
            for j=s.indices
                a=max(1,j-cfg.Ne);L=j-a;pr=priors{n}{j};
                if isempty(previous),seed=[s.Y(:,a);lastRho;zeros(2*L,1)];
                elseif L<cfg.Ne || j<=cfg.Ne+1,seed=[s.Y(:,a);lastRho;reshape([previous.w,zeros(2,1)],[],1)];
                else,seed=[previous.X(:,2);lastRho;reshape([previous.w(:,2:end),zeros(2,1)],[],1)];end
                p=struct('Y',s.Y(:,a:j),'U',s.U(:,a:j-1),'prior',pr,'cfg',cfg);
                reserveCall(sprintf('%s/%02d/t=%.1f',mode,n,s.t(j)));
                sol=mhe_ablation_solve(p,seed,mode);
                windows{j}=struct('sol',sol,'prior',pr,'seed',seed,'a',a,'j',j);
                save(fullfile(out,'calls',sprintf('call_%04d.mat',MHE_ABLATION_BUDGET.calls)),'sol','pr','seed','j','a','mode','n','-v7');
                assert(sol.usable,'Nonfinite or infeasible solution: stop without retry.');
                if mode=="no_process" || mode=="neither",assert(max(abs(sol.w),[],'all')<=cfg.runtime.constraintTolerance,'Fixed process residual exceeds original feasibility tolerance.');end
                lastRho=sol.rho;previous=sol;
                r.rho(:,j)=sol.rho;r.state(:,j)=sol.x;r.w(:,j)=sol.w(:,end);
                r.cost(j)=sol.cost;r.cost_parts(:,j)=sol.costParts;r.usable(j)=sol.usable;
                r.exitflag(j)=sol.exitflag;r.iterations(j)=sol.iterations;r.optimality(j)=sol.optimality;
                r.solve_ms(j)=sol.solveTimeMs;r.prior_rho(:,j)=pr.mean(5:8);
                nuisance=1:4;if mode=="no_parameter_prior",nuisance=[nuisance,9:numel(sol.z)];end
                jm=sol.jacobian(sol.measurementRows,:);
                [r.data_singular(:,j),r.data_weak_direction(:,j)]=information(jm,nuisance);
                jr=sol.jacobian([sol.measurementRows,sol.processRows],:);
                r.process_regularized_singular(:,j)=information(jr,nuisance);
                r.total_singular(:,j)=information(sol.jacobian,nuisance);
                truthZ=[s.Y(:,a);s.referenceRho(:,j);zeros(2*L,1)];
                truthEv=mhe_ablation_solve('evaluate',p,truthZ,mode);
                r.truth_cost_parts(:,j)=truthEv.costParts;r.truth_gradient_inf(j)=norm(truthEv.gradient([1:8,nuisance]),Inf);
                r.truth_parameter_gradient(:,j)=truthEv.gradient(5:8);
                r.truth_measurement_error(j)=max(abs(truthEv.X-p.Y),[],'all');
                r.truth_usable(j)=truthEv.usable;
                r.actual_gradient_inf(j)=norm(sol.gradient([1:8,nuisance]),Inf);
                save(fullfile(out,sprintf('partial_%s_%02d.mat',mode,n)),'r','sol','pr','seed','j','a','mode','-v7');
                budgetCheck();
            end
            [r.common_prediction_errors,r.prediction_indices]=forecast(s,r);
            [row,comp]=metrics(s,r,mode,true);
            save(fullfile(out,sprintf('synthetic_%s_%02d.mat',mode,n)),'r','s','windows','row','comp','-v7');
            summaries=[summaries;row];components=[components;comp]; %#ok<AGROW>
            writetable(summaries,fullfile(out,'summary.csv'));writetable(components,fullfile(out,'components.csv'));
            budgetSave();fprintf('ABLATION %s sequence=%02d calls=%d rho=%.7g prediction=%.7g gate=%d\n', ...
                mode,n,MHE_ABLATION_BUDGET.calls,row.rho_rmse,row.mhe_prediction_rmse,row.constant_gate_pass);
        end
    end
    assert(MHE_ABLATION_BUDGET.calls==3629 && height(summaries)==48);
    target=summaries(summaries.mode=="neither" & ~summaries.drifting & summaries.nonzero_input,:);
    report=struct('optimization_calls',MHE_ABLATION_BUDGET.calls,'completed_new_cases',36,'reused_baseline_cases',12,'prior_attempt_complete_cases',4,'completion_attempt_cases',32,'incomplete_attempt_calls',29, ...
        'elapsed_seconds',utcnow()-MHE_ABLATION_BUDGET.start_unix, ...
        'neither_constant_pass_count',sum(target.constant_gate_pass),'neither_constant_required',3, ...
        'performance_passed',all(target.constant_gate_pass),'vehicle_extension_stopped',true, ...
        'new_vehicle_trajectories',0,'training_updates',0,'critic_updates',0,'conclusion_allowed',false);
    budgetCheck();MHE_ABLATION_BUDGET.status="completed_no_extension";budgetSave();
    jsonfile(fullfile(out,'execution_report.json'),report);
catch exception
    MHE_ABLATION_BUDGET.status="stopped_no_retry";budgetSave();
    jsonfile(fullfile(out,'failure.json'),struct('identifier',exception.identifier,'message',exception.message,'stack',{exception.stack}));
    rethrow(exception)
end
end

function [data,priors,report]=prepare(base,out)
data=cell(12,1);priors=cell(12,1);
report=struct('passed',false,'prior_max_error',0,'state_max_error',0,'cost_scaled_error',0, ...
    'baseline_forecast_error',0,'objective_jacobian_error',0,'common_measurement_error',0,'optimization_calls',0);
for n=1:12
    budgetCheck();q=load(fullfile(base,sprintf('synthetic_combined_%02d.mat',n)));
    e=load(fullfile(base,sprintf('partial_combined_synthetic_%02d.mat',n)));
    s=q.s;cfg=s.cfg;assert(string(cfg.inputReconstruction)=="zoh");
    assert(string(cfg.arrivalConstraint)=="box_mean_projection" && numel(s.indices)==100);
    assert(isequal(s.indices,2:101) && numel(s.t)==101);
    pr=mhe_joint_arrival('init',cfg);h=cell(1,numel(s.t));
    for j=s.indices
        a=max(1,j-cfg.Ne);
        if a>1,pr=mhe_joint_arrival('shift',cfg,pr,s.Y(:,a-1),s.U(:,a-1));end
        h{j}=pr;report.prior_max_error=max(report.prior_max_error,max(abs(pr.mean(5:8)-q.result.prior_rho(:,j))));
    end
    report.prior_max_error=max([report.prior_max_error;abs(pr.mean-e.pr.mean);abs(pr.covariance(:)-e.pr.covariance(:))]);
    p=struct('Y',s.Y(:,a:j),'U',s.U(:,a:j-1),'prior',pr,'cfg',cfg);
    ev=mhe_ablation_solve('evaluate',p,e.sol.z,"baseline");
    assert(max(abs(e.sol.rho-q.result.rho(:,j)))<=2e-5);
    assert(max(abs(e.sol.x-q.result.state(:,j)))<=2e-5);
    report.state_max_error=max(report.state_max_error,max(abs(ev.X-e.sol.X),[],'all'));
    report.cost_scaled_error=max(report.cost_scaled_error,abs(ev.cost-e.sol.cost)/max(1,abs(e.sol.cost)));
    [err,ids]=forecast(s,q.result);assert(isequal(ids,q.result.prediction_indices));
    report.baseline_forecast_error=max(report.baseline_forecast_error,max(abs(err-q.result.common_prediction_errors),[],'all'));
    data{n}=q;priors{n}=h;
    if n==9
        for mode=["no_process","no_parameter_prior","neither"]
            z=e.sol.z;z(9:end)=0;
            de=mhe_ablation_solve('evaluate',p,z,mode);be=mhe_ablation_solve('evaluate',p,z,"baseline");
            fd=finiteJac(@(zz)residual(p,zz,mode),z);
            report.objective_jacobian_error=max(report.objective_jacobian_error,max(abs(fd-de.jacobian),[],'all'));
            report.common_measurement_error=max([report.common_measurement_error;abs(de.X(:)-be.X(:)); ...
                abs(de.residual(de.measurementRows)-be.residual(be.measurementRows));abs(de.c-be.c)]);
            if mode~="no_process"
                z2=z;z2(5:8)=z2(5:8)+.01;d2=mhe_ablation_solve('evaluate',p,z2,mode);
                assert(isequal(de.costParts(1),d2.costParts(1)),'State marginal depends on rho.');
            end
        end
    end
end
B=reshape(sin(1:64),8,8);P=B*B'+diag(.2:.1:.9);dx=[.1;-.04;.03;.08];
dr=P(5:8,1:4)*(P(1:4,1:4)\dx);dq=[dx;dr];
report.marginal_profile_error=abs(dq'*(P\dq)-dx'*(P(1:4,1:4)\dx));
report.production_solver_path=which('mhe_joint_solve');
assert(strcmp(report.production_solver_path,fullfile(fileparts(fileparts(base)),'src','mhe_joint_solve.m')));
assert(report.prior_max_error<=2e-5 && report.state_max_error<=2e-5 && report.cost_scaled_error<=1e-4);
assert(report.baseline_forecast_error<=1e-7 && report.objective_jacobian_error<=2e-5);
assert(report.common_measurement_error<=1e-12 && report.marginal_profile_error<=1e-10);
report.passed=true;save(fullfile(out,'common_priors.mat'),'priors','-v7');
end

function r=emptyResult(nt)
r=struct('rho',nan(4,nt),'state',nan(4,nt),'w',nan(2,nt),'cost',nan(1,nt), ...
    'cost_parts',nan(3,nt),'usable',false(1,nt),'exitflag',nan(1,nt),'iterations',nan(1,nt), ...
    'optimality',nan(1,nt),'solve_ms',nan(1,nt),'prior_rho',nan(4,nt), ...
    'data_singular',nan(4,nt),'process_regularized_singular',nan(4,nt),'total_singular',nan(4,nt), ...
    'data_weak_direction',nan(4,nt),'truth_cost_parts',nan(3,nt),'truth_gradient_inf',nan(1,nt), ...
    'truth_parameter_gradient',nan(4,nt),'truth_measurement_error',nan(1,nt),'truth_usable',false(1,nt), ...
    'actual_gradient_inf',nan(1,nt));
end
function [sv,weak]=information(J,nuisance)
jp=J(:,5:8);jn=J(:,nuisance);jp=jp-jn*pinv(jn,1e-10)*jp;
[~,ss,vv]=svd(jp,0);sv=diag(ss);weak=vv(:,end);
end
function y=residual(p,z,mode),e=mhe_ablation_solve('evaluate',p,z,mode);y=e.residual;end
function J=finiteJac(f,z)
h=1e-6;J=zeros(numel(f(z)),numel(z));
for i=1:numel(z),d=zeros(size(z));d(i)=h;J(:,i)=(f(z+d)-f(z-d))/(2*h);end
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
function reserveCall(tag)
global MHE_ABLATION_BUDGET
budgetCheck();assert(MHE_ABLATION_BUDGET.calls<MHE_ABLATION_BUDGET.max_calls,'Optimization limit reached.');
MHE_ABLATION_BUDGET.calls=MHE_ABLATION_BUDGET.calls+1;
fid=fopen(fullfile(MHE_ABLATION_BUDGET.out,'calls.csv'),'a');assert(fid>=0);
fprintf(fid,'%d,%.6f,%s\n',MHE_ABLATION_BUDGET.calls,utcnow(),tag);fclose(fid);budgetSave();
end
function budgetCheck()
global MHE_ABLATION_BUDGET
assert(utcnow()-MHE_ABLATION_BUDGET.start_unix<MHE_ABLATION_BUDGET.max_seconds,'Time limit reached.');
end
function budgetSave()
global MHE_ABLATION_BUDGET
MHE_ABLATION_BUDGET.elapsed_seconds=utcnow()-MHE_ABLATION_BUDGET.start_unix;
jsonfile(fullfile(MHE_ABLATION_BUDGET.out,'budget.json'),MHE_ABLATION_BUDGET);
end
function t=utcnow(),t=posixtime(datetime('now','TimeZone','UTC'));end
function jsonfile(path,value)
fid=fopen(path,'w');assert(fid>=0);c=onCleanup(@()fclose(fid));fprintf(fid,'%s\n',jsonencode(value,PrettyPrint=true));
end
