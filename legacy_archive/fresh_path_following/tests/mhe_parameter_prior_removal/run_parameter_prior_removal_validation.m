function report=run_parameter_prior_removal_validation(root,out)
%RUN_PARAMETER_PRIOR_REMOVAL_VALIDATION One approved engineering regression.
% root is fresh_path_following; out is a new, dedicated results directory.
% Reuses all 1200 sealed no_parameter_prior windows without optimizing them.
% Only 12 sequences x [.2,2.2,20] seconds may invoke the production solver.
% This is objective/implementation equivalence, never performance acceptance.
% The launch process must additionally enforce the 1800-second hard deadline:
% budget checks here cannot interrupt a synchronous fmincon invocation.
entryClock=tic;
entryUnix=utcnow();
assert(nargin==2,'PFCS:PriorRemoval:Arguments','Pass root and a dedicated out directory.');
root=char(java.io.File(char(root)).getCanonicalPath());
out=char(java.io.File(char(out)).getCanonicalPath());
resultRoot=fullfile(root,'results');
assert(startsWith(out,[resultRoot,filesep]),'PFCS:PriorRemoval:Output','Output must be inside root/results.');
source=fullfile(resultRoot,'mhe_parameter_residual_ablation_20261022','authorized_completion');
assert(~startsWith(out,[fileparts(source),filesep]) && ~strcmp(out,fileparts(source)), ...
    'PFCS:PriorRemoval:SealedOutput','Cannot write into the sealed ablation directory.');
assert(~isfile(fullfile(out,'started.json')),'PFCS:PriorRemoval:Restart','This output already started; no restart or retry.');
if ~isfolder(out),mkdir(out);end
assert(~isfolder(fullfile(out,'calls')),'PFCS:PriorRemoval:CallsExist','Existing calls directory is forbidden.');
mkdir(fullfile(out,'calls'));
originalPath=path;
cleanupPath=onCleanup(@()path(originalPath)); %#ok<NASGU>
addpath(fullfile(root,'src'),fullfile(root,'tests','mhe_parameter_residual_ablation'));
budget=struct('start_unix',entryUnix,'deadline_unix',entryUnix+1800, ...
    'max_seconds',1800,'max_calls',36,'calls_reserved',0,'calls_returned',0, ...
    'solver_exceptions',0,'failed_call_validations',0,'nonpositive_exit_count',0, ...
    'failed_preflight_checks',0,'status',"preflight",'out',out, ...
    'no_retry',true,'external_hard_deadline_required',true);
verification=struct('passed',false,'saved_windows_evaluated',0,'selected_windows',[], ...
    'window_checks',struct('sequence',{},'j',{},'errors',{}), ...
    'derivative_checks',struct('sequence',{},'j',{},'time_seconds',{}, ...
        'difference_step',{},'residual_max_error',{},'constraint_max_error',{}, ...
        'gradient_assembly_error',{},'max_error',{}), ...
    'unit_test_summary',struct('name',{},'passed',{},'failed',{}, ...
        'incomplete',{},'duration_seconds',{}), ...
    'source_fingerprints_before',struct('path',{},'sha256',{}), ...
    'source_fingerprints_after',struct('path',{},'sha256',{}), ...
    'max_errors',emptyErrors(),'thresholds',thresholds());
callSummary=repmat(emptyCall(0,0,0,0),0,1);
report=struct('passed',false,'purpose',"engineering_equivalence_only", ...
    'performance_acceptance',false,'conclusion_allowed',false, ...
    'new_vehicle_trajectories',0,'prediction_matrix_runs',0,'training_updates',0, ...
    'critic_updates',0,'old_1200_window_optimizations_repeated',false);
jsonfile(fullfile(out,'started.json'),budget);
writeCalls();
budgetSave();
try
    budgetCheck();
    assert(strcmp(which('mhe_joint_solve'),fullfile(root,'src','mhe_joint_solve.m')), ...
        'PFCS:PriorRemoval:SolverPath','Production solver resolves to a different file.');
    assert(strcmp(which('mhe_ablation_solve'),fullfile(root,'tests','mhe_parameter_residual_ablation','mhe_ablation_solve.m')), ...
        'PFCS:PriorRemoval:AblationPath','Sealed diagnostic evaluator resolves to a different file.');
    testFile=fullfile(root,'tests','mheParameterPriorRemovalTest.m');
    assert(isfile(testFile),'PFCS:PriorRemoval:TestFile','The dedicated zero-optimization test class is missing.');
    testResults=runtests(testFile);
    for i=1:numel(testResults)
        verification.unit_test_summary(i)=struct('name',string(testResults(i).Name), ...
            'passed',testResults(i).Passed,'failed',testResults(i).Failed, ...
            'incomplete',testResults(i).Incomplete,'duration_seconds',testResults(i).Duration);
    end
    save(fullfile(out,'unit_test_results.mat'),'testResults','-v7');
    jsonfile(fullfile(out,'unit_test_summary.json'),verification.unit_test_summary);
    assert(~isempty(testResults) && all([testResults.Passed]) && ~any([testResults.Incomplete]), ...
        'PFCS:PriorRemoval:UnitTests','Dedicated zero-optimization tests did not all pass.');
    budgetCheck();
    files=[{fullfile(root,'src','mhe_joint_solve.m')}; ...
        {fullfile(root,'src','mhe_joint_config.m')}; ...
        {fullfile(root,'tests','mhe_parameter_residual_ablation','mhe_ablation_solve.m')}];
    for n=1:12
        files{end+1,1}=fullfile(source,sprintf('synthetic_no_parameter_prior_%02d.mat',n)); %#ok<AGROW>
    end
    verification.source_fingerprints_before=fingerprints(files);
    data=cell(12,1);
    selected=zeros(36,3);
    nextSelected=0;
    for n=1:12
        budgetCheck();
        filename=files{n+3};
        q=load(filename,'s','windows');
        assert(isfield(q,'s') && isfield(q,'windows'),'PFCS:PriorRemoval:Schema','Missing saved sequence/windows.');
        assert(isequal(q.s.indices,2:101) && numel(q.s.t)==101 && numel(q.windows)==101, ...
            'PFCS:PriorRemoval:Schema','Expected 100 saved windows at t=.2:.2:20.');
        assertFrozenConfig(q.s.cfg);
        for j=q.s.indices
            budgetCheck();
            w=q.windows{j};
            assert(isstruct(w) && all(isfield(w,{'sol','prior','seed','a','j'})), ...
                'PFCS:PriorRemoval:Schema','Saved window is incomplete.');
            assert(w.j==j && w.a==max(1,j-q.s.cfg.Ne),'PFCS:PriorRemoval:Indices','Saved window indices changed.');
            [p,pOld]=problems(q.s,w);
            z=w.sol.z;
            ev=mhe_joint_solve('evaluate',p,z,[],[]);
            oldEv=mhe_ablation_solve('evaluate',pOld,z,'no_parameter_prior');
            jointEv=mhe_joint_solve('evaluate',pOld,z,[],[]);
            explicitJoint=pOld;explicitJoint.cfg.arrivalPenaltyMode="joint";
            jointExplicit=mhe_joint_solve('evaluate',explicitJoint,z,[],[]);
            checks=windowChecks(ev,oldEv,jointEv,jointExplicit,pOld,z,w.sol,n,j);
            verification.window_checks(end+1)=checks; %#ok<AGROW>
            verification.saved_windows_evaluated=verification.saved_windows_evaluated+1;
            verification.max_errors=mergeErrors(verification.max_errors,checks.errors);
            assertWindowChecks(checks.errors);
        end
        for target=[.2,2.2,20]
            j=find(abs(q.s.t-target)<1e-10);
            assert(isscalar(j) && ismember(j,q.s.indices),'PFCS:PriorRemoval:Selection','Missing exact approved sample time.');
            nextSelected=nextSelected+1;selected(nextSelected,:)=[n,j,target];
            w=q.windows{j};[p,~]=problems(q.s,w);
            independenceCheck(p,w.sol.z);
            if n==9
                dc=derivativeCheck(p,w.sol.z,n,j,target);
                verification.derivative_checks(end+1)=dc; %#ok<AGROW>
                verification.max_errors.derivative=max(verification.max_errors.derivative,dc.max_error);
                assert(dc.residual_max_error<=2e-5 && dc.constraint_max_error<=2e-7 && ...
                    dc.gradient_assembly_error<=2e-5, ...
                    'PFCS:PriorRemoval:Derivative','Analytic derivative check failed.');
            end
        end
        data{n}=q;
        budgetSave();
        save(fullfile(out,'verification.mat'),'verification','-v7');
    end
    assert(verification.saved_windows_evaluated==1200 && nextSelected==36, ...
        'PFCS:PriorRemoval:Count','Saved-data preflight count differs from the fixed protocol.');
    verification.selected_windows=selected;
    verification.passed=true;
    save(fullfile(out,'verification.mat'),'verification','-v7');
    budget.status="running_36_regressions";budgetSave();
    for k=1:36
        budgetCheck();
        n=selected(k,1);j=selected(k,2);q=data{n};w=q.windows{j};
        [p,pOld]=problems(q.s,w);
        oldSolution=w.sol;
        oldEvaluationAtOld=mhe_ablation_solve('evaluate',pOld,oldSolution.z,'no_parameter_prior');
        candidateEvaluationAtOld=mhe_joint_solve('evaluate',p,oldSolution.z,[],[]);
        evidence=struct('source_file',files{n+3},'sequence',n,'sample_index',j, ...
            'time_seconds',selected(k,3),'a',w.a,'originalY',pOld.Y,'originalU',pOld.U, ...
            'originalCfg',pOld.cfg,'candidateCfg',p.cfg,'originalPrior',w.prior, ...
            'originalSeed',w.seed,'oldZ',oldSolution.z,'oldSolution',oldSolution, ...
            'oldEvaluationAtOld',oldEvaluationAtOld,'candidateEvaluationAtOld',candidateEvaluationAtOld);
        % Reserve before invocation: a thrown or killed solver still consumes a call.
        assert(budget.calls_reserved<36,'PFCS:PriorRemoval:CallBudget','36-call ceiling reached.');
        budget.calls_reserved=budget.calls_reserved+1;
        callNumber=budget.calls_reserved;
        callFile=fullfile(out,'calls',sprintf('call_%02d.mat',callNumber));
        assert(~isfile(callFile),'PFCS:PriorRemoval:CallOverwrite','A call artifact already exists.');
        callStatus="reserved";
        save(callFile,'evidence','callNumber','callStatus','-v7');
        callSummary(end+1)=emptyCall(callNumber,n,j,selected(k,3)); %#ok<AGROW>
        callSummary(end).old_exitflag=oldSolution.exitflag;
        writeCalls();budgetSave();budgetCheck();
        try
            sol=mhe_joint_solve(p.Y,p.U,p.prior,p.cfg,w.seed);
        catch solverException
            budget.solver_exceptions=budget.solver_exceptions+1;
            callStatus="solver_exception";
            callFailure=exceptionRecord(solverException);
            save(callFile,'callStatus','callFailure','-append');
            callSummary(end).status=callStatus;writeCalls();budgetSave();
            rethrow(solverException)
        end
        budget.calls_returned=budget.calls_returned+1;
        callStatus="returned";
        comparison=compareSolution(sol,oldSolution,p.cfg);
        if sol.exitflag<=0,budget.nonpositive_exit_count=budget.nonpositive_exit_count+1;end
        callSummary(end)=summarizeCall(callSummary(end),sol,comparison);
        save(callFile,'sol','comparison','callStatus','-append');
        writeCalls();budgetSave();
        if ~comparison.passed
            budget.failed_call_validations=budget.failed_call_validations+1;
            callStatus="validation_failed";
            callSummary(end).status=callStatus;
            save(callFile,'callStatus','-append');
            writeCalls();budgetSave();
            error('PFCS:PriorRemoval:SolutionEquivalence','Call %d failed fixed numerical equivalence/feasibility thresholds.',callNumber);
        end
        budgetCheck();
    end
    budgetCheck();
    verification.source_fingerprints_after=fingerprints(files);
    assert(isequal(verification.source_fingerprints_before,verification.source_fingerprints_after), ...
        'PFCS:PriorRemoval:SourceMutation','Source or sealed evidence changed during the run.');
    assert(budget.calls_reserved==36 && budget.calls_returned==36,'PFCS:PriorRemoval:Count','Incomplete 36-call regression.');
    budget.status="completed_engineering_equivalence";
    report.passed=true;
    finishReport();
catch exception
    if budget.calls_reserved==0,budget.failed_preflight_checks=budget.failed_preflight_checks+1;end
    budget.status="stopped_no_retry";
    failure=exceptionRecord(exception);
    jsonfile(fullfile(out,'failure.json'),failure);
    save(fullfile(out,'failure.mat'),'failure','-v7');
    finishReport();
    rethrow(exception)
end

    function budgetCheck()
        assert(toc(entryClock)<1800 && utcnow()<budget.deadline_unix, ...
            'PFCS:PriorRemoval:TimeBudget','1800-second absolute budget exhausted; no continuation/retry.');
    end
    function budgetSave()
        budget.elapsed_seconds=toc(entryClock);
        budget.last_update_unix=utcnow();
        jsonfile(fullfile(out,'budget.json'),budget);
    end
    function writeCalls()
        fid=fopen(fullfile(out,'calls.csv'),'w');
        assert(fid>=0,'PFCS:PriorRemoval:Write','Cannot write calls.csv.');
        closeFile=onCleanup(@()fclose(fid)); %#ok<NASGU>
        fprintf(fid,'call,sequence,j,time_seconds,status,exitflag,old_exitflag,iterations,optimality,violation,rho_max_error,state_max_error,process_max_error,cost_relative_error,passed\n');
        for h=1:numel(callSummary)
            c=callSummary(h);
            fprintf(fid,'%d,%d,%d,%.17g,%s,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%d\n', ...
                c.call,c.sequence,c.j,c.time_seconds,c.status,c.exitflag,c.old_exitflag, ...
                c.iterations,c.optimality,c.violation,c.rho_max_error,c.state_max_error, ...
                c.process_max_error,c.cost_relative_error,c.passed);
        end
    end
    function finishReport()
        budgetSave();
        report.status=budget.status;
        report.budget=budget;
        report.saved_windows_evaluated=verification.saved_windows_evaluated;
        report.preflight_passed=verification.passed;
        report.max_preflight_errors=verification.max_errors;
        report.thresholds=verification.thresholds;
        report.optimization_calls=budget.calls_reserved;
        report.optimization_returns=budget.calls_returned;
        report.nonpositive_exit_count=budget.nonpositive_exit_count;
        report.call_summary=callSummary;
        report.max_regression_errors=struct('rho',NaN,'state',NaN,'process_diagnostic',NaN, ...
            'cost_relative',NaN,'violation',NaN);
        if budget.calls_returned>0
            returned=callSummary(isfinite([callSummary.violation]));
            report.max_regression_errors=struct('rho',max([returned.rho_max_error]), ...
                'state',max([returned.state_max_error]), ...
                'process_diagnostic',max([returned.process_max_error]), ...
                'cost_relative',max([returned.cost_relative_error]),'violation',max([returned.violation]));
        end
        report.source_evidence=source;
        report.scope_limit="36 saved-window equivalence solves; no new performance or closed-loop conclusion";
        report.numerical_termination_policy="Nonpositive exit flags are disclosed; only finiteness, fixed bounds/feasibility and equivalence are acceptance checks.";
        writeCalls();
        save(fullfile(out,'verification.mat'),'verification','callSummary','report','-v7');
        jsonfile(fullfile(out,'report.json'),report);
    end
end

function [p,pOld]=problems(s,w)
cfg=s.cfg;
if isfield(cfg,'arrivalPenaltyMode'),cfg=rmfield(cfg,'arrivalPenaltyMode');end
linearInput=isfield(cfg,'inputReconstruction') && string(cfg.inputReconstruction)=="linear_measured";
pOld=struct('Y',s.Y(:,w.a:w.j),'U',s.U(:,w.a:w.j-1+double(linearInput)), ...
    'prior',w.prior,'cfg',cfg);
p=pOld;p.cfg.arrivalPenaltyMode="state_marginal";
end

function assertFrozenConfig(cfg)
assert(isequal(cfg.runtime.parameterLower,-ones(4,1)) && isequal(cfg.runtime.parameterUpper,.8*ones(4,1)), ...
    'PFCS:PriorRemoval:Bounds','Saved parameter bounds differ from [-1,.8].');
assert(cfg.maxIterations==80 && cfg.optimalityTolerance==1e-5 && cfg.constraintTolerance==1e-7 && cfg.stepTolerance==1e-10, ...
    'PFCS:PriorRemoval:SolverConfig','Frozen SQP iteration/tolerance configuration differs.');
assert(cfg.Ne==10 && cfg.Tsync==.2,'PFCS:PriorRemoval:WindowConfig','Expected the frozen two-second window.');
end

function checks=windowChecks(ev,oldEv,jointEv,jointExplicit,p,z,saved,n,j)
nz=numel(z);
assert(all(isfinite([z;ev.X(:);ev.residual;ev.jacobian(:);ev.c;ev.gradient; ...
    oldEv.X(:);oldEv.residual;oldEv.jacobian(:);oldEv.gradient; ...
    jointEv.residual;jointEv.jacobian(:);jointEv.gradient;saved.X(:);saved.cost])), ...
    'PFCS:PriorRemoval:NonfiniteEvaluation','Nonfinite production/oracle/saved evaluation.');
paddedR=[oldEv.residual(1:4);zeros(4,1);oldEv.residual(5:end)];
paddedJ=[oldEv.jacobian(1:4,:);zeros(4,nz);oldEv.jacobian(5:end,:)];
L=chol(p.prior.covariance,'lower');
ra=L\(z(1:8)-p.prior.mean);
Ja=[L\eye(8),zeros(8,nz-8)];
jointGradient=ev.gradient-2*ev.jacobian(1:8,:)'*ev.residual(1:8)+2*Ja'*ra;
analyticJointCost=ra'*ra+sum(ev.costParts(2:3));
err=emptyErrors();
err.cost_relative=abs(ev.cost-oldEv.cost)/max(1,abs(oldEv.cost));
err.residual=maxabs(ev.residual-paddedR);
err.jacobian=maxabs(ev.jacobian-paddedJ);
err.gradient=maxabs(ev.gradient-oldEv.gradient);
err.trajectory=maxabs(ev.X-oldEv.X);
err.constraints=maxabs(ev.c-oldEv.c);
err.constraint_gradient=maxabs(ev.constraintGradient-oldEv.constraintGradient);
err.measurement_process=maxabs(ev.costParts(2:3)-oldEv.costParts(2:3));
err.joint_cost_relative=abs(jointEv.cost-analyticJointCost)/max(1,abs(analyticJointCost));
err.joint_residual=maxabs(jointEv.residual(1:8)-ra);
err.joint_jacobian=maxabs(jointEv.jacobian(1:8,:)-Ja);
err.joint_gradient=maxabs(jointEv.gradient-jointGradient);
err.default_joint=max([maxabs(jointEv.residual-jointExplicit.residual), ...
    maxabs(jointEv.jacobian-jointExplicit.jacobian), ...
    maxabs(jointEv.c-jointExplicit.c),maxabs(jointEv.gradient-jointExplicit.gradient)]);
err.saved_cost_relative=abs(oldEv.cost-saved.cost)/max(1,abs(saved.cost));
err.saved_trajectory=maxabs(oldEv.X-saved.X);
assert(all(isfinite(cell2mat(struct2cell(err)))),'PFCS:PriorRemoval:NonfiniteEvaluation','Nonfinite same-point comparison.');
checks=struct('sequence',n,'j',j,'errors',err);
end

function assertWindowChecks(e)
assert(max([e.cost_relative,e.joint_cost_relative,e.saved_cost_relative])<=1e-10, ...
    'PFCS:PriorRemoval:CostEquivalence','Same-point relative objective mismatch.');
assert(max([e.trajectory,e.constraints,e.constraint_gradient,e.measurement_process,e.saved_trajectory])<=1e-12, ...
    'PFCS:PriorRemoval:CommonTerms','Trajectory, constraints, measurement or process term changed.');
assert(max([e.residual,e.jacobian,e.joint_residual,e.joint_jacobian,e.default_joint])<=1e-12, ...
    'PFCS:PriorRemoval:ResidualLayout','Padded residual/Jacobian or joint default changed.');
assert(max(e.gradient,e.joint_gradient)<=2e-5, ...
    'PFCS:PriorRemoval:GradientEquivalence','Same-point objective gradient changed.');
end

function independenceCheck(p,z)
% Cross-covariance makes use of a conditional covariance detectable.
q=p;B=reshape(sin(1:64),8,8);
q.prior.covariance=B*B'+diag(.2:.1:.9);
q.prior.mean(1:4)=z(1:4)-[.1;-.04;.03;.08];
e=mhe_joint_solve('evaluate',q,z,[],[]);
z2=z;z2(5:8)=z2(5:8)+[.02;-.01;.015;-.005];
e2=mhe_joint_solve('evaluate',q,z2,[],[]);
q2=q;q2.prior.mean(5:8)=q2.prior.mean(5:8)+[.2;-.1;.3;-.4];
e3=mhe_joint_solve('evaluate',q2,z,[],[]);
dx=z(1:4)-q.prior.mean(1:4);
expected=dx'*(q.prior.covariance(1:4,1:4)\dx);
assert(abs(e.costParts(1)-expected)<=1e-10 && e.costParts(1)==e2.costParts(1) && e.costParts(1)==e3.costParts(1), ...
    'PFCS:PriorRemoval:ParameterPull','State-marginal arrival cost depends on parameters or uses the wrong covariance.');
assert(all(e.jacobian(1:8,5:end)==0,'all') && all(e.residual(5:8)==0), ...
    'PFCS:PriorRemoval:ParameterDerivative','Parameter arrival residual/derivative was not removed.');
end

function check=derivativeCheck(p,z,n,j,t)
e=mhe_joint_solve('evaluate',p,z,[],[]);
h=1e-6;J=zeros(numel(e.residual),numel(z));C=zeros(numel(e.c),numel(z));
for i=1:numel(z)
    d=zeros(size(z));d(i)=h;
    plus=mhe_joint_solve('evaluate',p,z+d,[],[]);
    minus=mhe_joint_solve('evaluate',p,z-d,[],[]);
    J(:,i)=(plus.residual-minus.residual)/(2*h);
    C(:,i)=(plus.c-minus.c)/(2*h);
end
check=struct('sequence',n,'j',j,'time_seconds',t,'difference_step',h, ...
    'residual_max_error',maxabs(J-e.jacobian), ...
    'constraint_max_error',maxabs(C-e.constraintGradient'), ...
    'gradient_assembly_error',maxabs(e.gradient-2*e.jacobian'*e.residual));
check.max_error=max([check.residual_max_error,check.constraint_max_error,check.gradient_assembly_error]);
assert(isfinite(check.max_error),'PFCS:PriorRemoval:NonfiniteDerivative','Derivative check was nonfinite.');
end

function c=compareSolution(sol,old,cfg)
c=struct('rho_max_error',maxabs(sol.rho-old.rho), ...
    'state_max_error',maxabs(sol.X-old.X),'process_max_error',maxabs(sol.w-old.w), ...
    'cost_relative_error',abs(sol.cost-old.cost)/max(1,abs(old.cost)), ...
    'violation',sol.violation,'finite',all(isfinite([sol.z;sol.X(:);sol.cost])), ...
    'parameter_bounds_preserved',all(sol.rho>=cfg.runtime.parameterLower-1e-6 & sol.rho<=cfg.runtime.parameterUpper+1e-6));
c.passed=c.finite && c.parameter_bounds_preserved && c.violation<=1e-6 && ...
    c.rho_max_error<=2e-5 && c.state_max_error<=2e-5 && c.cost_relative_error<=1e-4;
end

function c=emptyCall(k,n,j,t)
c=struct('call',k,'sequence',n,'j',j,'time_seconds',t,'status',"reserved", ...
    'exitflag',NaN,'old_exitflag',NaN,'iterations',NaN,'optimality',NaN,'violation',NaN, ...
    'rho_max_error',NaN,'state_max_error',NaN,'process_max_error',NaN,'cost_relative_error',NaN,'passed',false);
end

function c=summarizeCall(c,sol,comparison)
c.status="returned";c.exitflag=sol.exitflag;c.iterations=sol.iterations;c.optimality=sol.optimality;
c.violation=comparison.violation;c.rho_max_error=comparison.rho_max_error;
c.state_max_error=comparison.state_max_error;c.process_max_error=comparison.process_max_error;
c.cost_relative_error=comparison.cost_relative_error;c.passed=comparison.passed;
end

function e=emptyErrors()
names={'cost_relative','residual','jacobian','gradient','trajectory','constraints', ...
    'constraint_gradient','measurement_process','joint_cost_relative','joint_residual', ...
    'joint_jacobian','joint_gradient','default_joint','saved_cost_relative','saved_trajectory','derivative'};
e=cell2struct(num2cell(zeros(size(names))),names,2);
end
function out=mergeErrors(a,b)
out=a;names=fieldnames(a);
for i=1:numel(names),out.(names{i})=max(a.(names{i}),b.(names{i}));end
end
function t=thresholds()
t=struct('same_point_cost_relative',1e-10,'common_trajectory_constraint_measurement_process',1e-12, ...
    'padded_residual_jacobian',1e-12,'derivative',2e-5,'solve_parameter_state',2e-5, ...
    'solve_cost_relative',1e-4,'solve_violation',1e-6);
end
function value=maxabs(x)
if isempty(x),value=0;else,value=max(abs(x),[],'all');end
end
function records=fingerprints(files)
records=struct('path',{},'sha256',{});
for i=1:numel(files)
    fid=fopen(files{i},'rb');assert(fid>=0,'PFCS:PriorRemoval:Read','Cannot read fingerprint source.');
    closeFile=onCleanup(@()fclose(fid));
    bytes=fread(fid,Inf,'*uint8');
    md=java.security.MessageDigest.getInstance('SHA-256');md.update(typecast(bytes,'int8'));
    digest=typecast(md.digest(),'uint8');
    records(i)=struct('path',files{i},'sha256',lower(reshape(dec2hex(digest,2)',1,[]))); %#ok<AGROW>
    clear closeFile
end
end
function r=exceptionRecord(exception)
r=struct('identifier',exception.identifier,'message',exception.message,'stack',{exception.stack},'at_unix',utcnow());
end
function t=utcnow()
t=posixtime(datetime('now','TimeZone','UTC'));
end
function jsonfile(filename,value)
fid=fopen(filename,'w');assert(fid>=0,'PFCS:PriorRemoval:Write','Cannot write JSON artifact.');
closeFile=onCleanup(@()fclose(fid)); %#ok<NASGU>
fprintf(fid,'%s\n',jsonencode(value,PrettyPrint=true));
end
