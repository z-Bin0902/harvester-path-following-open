function report=mhe_input_prior_repair(action,root)
% Bounded, predeclared offline comparison. Never runs a vehicle or learning.
out=fullfile(root,'results','mhe_input_prior_repair_20261021');
old=fullfile(root,'results','frozen_fusion_mhe_evidence_20261021');
addpath(root,fullfile(root,'src'),fullfile(root,'tests'));
global MHE_REPAIR_BUDGET
switch string(action)
    case "diagnose_renewed_window"
        approval=jsondecode(fileread(fullfile(out,'renewal_authorization.json')));
        assert(approval.previous_calls==0 && approval.max_calls_total==6000);
        assert(~isfile(fullfile(out,'window2_started.json')),'Renewal may be used only once.');
        MHE_REPAIR_BUDGET=struct('start_unix',utcnow(),'calls',0,'max_calls',6000,'max_seconds',10800,'status',"diagnostic",'out',out);
        jsonfile(fullfile(out,'window2_started.json'),MHE_REPAIR_BUDGET);budgetSave();
        report=inputDiagnostics();jsonfile(fullfile(out,'input_diagnostic.json'),report);disp(report);budgetSave();
    case "diagnose"
        MHE_REPAIR_BUDGET=jsondecode(fileread(fullfile(out,'budget.json')));budgetCheck();
        assert(MHE_REPAIR_BUDGET.calls==0 && ~isfile(fullfile(out,'input_diagnostic.json')));
        report=inputDiagnostics();jsonfile(fullfile(out,'input_diagnostic.json'),report);disp(report);budgetSave();
    case "preflight"
        MHE_REPAIR_BUDGET=jsondecode(fileread(fullfile(out,'budget.json')));budgetCheck();
        assert(MHE_REPAIR_BUDGET.calls==0 && ~isfile(fullfile(out,'run_started.json')));
        try
            suite=matlab.unittest.TestSuite.fromFile(fullfile(root,'tests','mheJointEstimatorTest.m'));
            suite=suite(~contains(string({suite.Name}),'syntheticParameterRecovery'));
            results=run(suite);
            jsonfile(fullfile(out,'legacy_preflight.json'),struct('tests',numel(results),'passed',all([results.Passed])));
            assert(all([results.Passed]),'Legacy non-optimization tests failed.');
            report=repairChecks(out);report.legacy_tests=numel(results);report.passed=true;
            jsonfile(fullfile(out,'preflight.json'),report);budgetSave();
        catch exception
            MHE_REPAIR_BUDGET.status="preflight_failed";budgetSave();
            jsonfile(fullfile(out,'preflight_failure.json'),struct('identifier',exception.identifier,'message',exception.message,'stack',{exception.stack}));
            rethrow(exception)
        end
    case "run"
        p=jsondecode(fileread(fullfile(out,'preflight.json')));assert(p.passed);
        assert(~isfile(fullfile(out,'run_started.json')),'No automatic reruns.');
        MHE_REPAIR_BUDGET=jsondecode(fileread(fullfile(out,'budget.json')));
        jsonfile(fullfile(out,'run_started.json'),struct('utc_unix',utcnow()));
        try
            segments=replayAll(root,old,out);
            z=load(fullfile(old,'identification.mat'),'sequences','cfg');
            labels=["original","input_only","prior_only","combined"];
            summaries=table();details=table();
            for v=1:4
                for n=1:12
                    s=z.sequences{n};s.id=n;s.kind="synthetic";s.cfg=variant(z.cfg,v,false);
                    s.speed=s.U(2,1);s.referenceRho=s.rho_true;s.indices=2:numel(s.t);
                    s.initialSeed=[];s.initialPrior=[];s.priors=[];
                    [result,row,component]=fitSequence(s,labels(v),v,out);
                    save(fullfile(out,sprintf('synthetic_%s_%02d.mat',labels(v),n)),'result','s','row','component','-v7');
                    if v==1
                        assert(max(abs(result.rho(:,2:end)-s.rho_est(:,2:end)),[],'all')<=2e-5,'Synthetic parameter reproduction failed.');
                        assert(max(abs(result.state(:,2:end)-s.state_est(:,2:end)),[],'all')<=2e-5,'Synthetic state reproduction failed.');
                    end
                    save(fullfile(out,sprintf('synthetic_%s_%02d.mat',labels(v),n)),'result','s','row','component','-v7');
                    summaries=[summaries;row];details=[details;component]; %#ok<AGROW>
                    writetable(summaries,fullfile(out,'comparison_summary.csv'));writetable(details,fullfile(out,'component_errors.csv'));
                    fprintf('FIT %s synthetic %d/12 calls=%d rho=%.6g prediction=%.6g\n',labels(v),n,MHE_REPAIR_BUDGET.calls,row.rho_reference_rmse,row.common_mhe_scaled_rmse);budgetSave();
                end
                for n=1:3
                    s=segments{n};s.cfg=variant(s.cfg,v,true);s.kind="vehicle";s.id=9+n;
                    s.initialPrior=s.priors{v};s.priors=[];
                    [result,row,component]=fitSequence(s,labels(v),v,out);
                    save(fullfile(out,sprintf('vehicle_%s_%02d.mat',labels(v),s.id)),'result','s','row','component','-v7');
                    if v==1
                        er=max(abs(result.rho(:,s.indices)-s.loggedRho(:,s.indices)),[],'all');
                        ex=max(abs(result.state(:,s.indices)-s.E(s.indices,3:6).'),[],'all');
                        ec=max(abs(result.cost(s.indices)-s.D(s.indices,9).')./max(1,abs(s.D(s.indices,9).')));
                        jsonfile(fullfile(out,sprintf('reproduction_vehicle_%02d.json',s.id)),struct('rho_max',er,'state_max',ex,'relative_cost_max',ec));
                        assert(er<=2e-5 && ex<=2e-5 && ec<=1e-4,'Vehicle legacy reproduction failed.');
                    end
                    save(fullfile(out,sprintf('vehicle_%s_%02d.mat',labels(v),s.id)),'result','s','row','component','-v7');
                    summaries=[summaries;row];details=[details;component]; %#ok<AGROW>
                    writetable(summaries,fullfile(out,'comparison_summary.csv'));writetable(details,fullfile(out,'component_errors.csv'));
                    fprintf('FIT %s vehicle %.2f m/s calls=%d prediction=%.6g\n',labels(v),s.speed,MHE_REPAIR_BUDGET.calls,row.common_mhe_scaled_rmse);budgetSave();
                end
            end
            budgetCheck();MHE_REPAIR_BUDGET.status="completed";budgetSave();
            report=struct('completed_cases',height(summaries),'optimization_calls',MHE_REPAIR_BUDGET.calls, ...
                'wall_seconds',utcnow()-MHE_REPAIR_BUDGET.start_unix,'new_vehicle_trajectories',0,'training_updates',0,'critic_updates',0,'conclusion_allowed',false);
            assert(report.optimization_calls==5520 && report.completed_cases==60);
            jsonfile(fullfile(out,'execution_report.json'),report);
        catch exception
            MHE_REPAIR_BUDGET.status="stopped_no_retry";budgetSave();
            jsonfile(fullfile(out,'failure.json'),struct('identifier',exception.identifier,'message',exception.message,'stack',{exception.stack}));
            rethrow(exception)
        end
    otherwise,error('Unknown repair action.');
end
end

function cfg=variant(cfg,v,continuous)
cfg.inputReconstruction="zoh";cfg.arrivalConstraint="none";
if continuous && any(v==[2,4]),cfg.inputReconstruction="linear_measured";end
if any(v==[3,4]),cfg.arrivalConstraint="box_mean_projection";end
end

function r=repairChecks(out)
cfg=mhe_joint_config(anmpc_nominal_model(init_pfcs18_params()),anmpc_config(),sensor_config("SENS-IDEAL-SYNC"));
z=[.1;.05;.02;-.03;.1;-.1;.08;-.08;.04;-.02];U=[.08,-.11;1.25,1.4;.1,.1];
[x,J]=mhe_joint_model(z(1:4),z(5:8),z(9:10),U,cfg);
value=mhe_joint_model(z(1:4),z(5:8),z(9:10),U,cfg);
r.value_path_error=max(abs(x-value));jsonfile(fullfile(out,'preflight_partial.json'),r);assert(r.value_path_error<=1e-12);
reference=independentInputIntegration(z,U,cfg);r.independent_input_error=max(abs(x-reference));r.input_channel_errors=x-reference;jsonfile(fullfile(out,'preflight_partial.json'),r);assert(r.independent_input_error<=2e-7);
f=@(a)mhe_joint_model(a(1:4),a(5:8),a(9:10),U,cfg);
r.model_jacobian_error=max(abs(J-finiteJac(f,z)),[],'all');assert(r.model_jacobian_error<=2e-7);
sameGrid=cfg;sameGrid.substeps=2*cfg.substeps;
x0=mhe_joint_model(z(1:4),z(5:8),z(9:10),U(:,1),sameGrid);
xe=mhe_joint_model(z(1:4),z(5:8),z(9:10),[U(:,1),U(:,1)],cfg);
r.continuous_input_substeps=2*cfg.substeps;r.legacy_input_substeps=cfg.substeps;
r.equal_endpoint_error=max(abs(x0-xe));assert(r.equal_endpoint_error<=1e-12);
cp=variant(cfg,4,true);p=struct('Y',repmat(z(1:4),1,4),'U',[U,U(:,[1,2])],'prior',mhe_joint_arrival('init',cp),'cfg',cp);
zp=[z(1:8);.04;-.02;.02;.03;-.01;.02];ev=mhe_joint_solve('evaluate',p,zp);
r.window_jacobian_error=max(abs(ev.jacobian-finiteJac(@(a)residual(p,a),zp)),[],'all');assert(r.window_jacobian_error<=2e-5);
failedClosed=false;try,mhe_joint_interval_input(U,2,cp);catch e,failedClosed=strcmp(e.identifier,'PFCS:JointMHE:MissingEndpoint');end
assert(failedClosed);r.missing_endpoint_rejected=failedClosed;
B=reshape(sin(1:64),8,8);P=B*B'+diag(.2:.1:.9);m=[.1;-.03;.02;.04;1.3;-1.4;.2;.3];
[q,di]=mhe_joint_project_prior(m,P,-ones(4,1),.8*ones(4,1));
assert(all(q(5:8)>=-1 & q(5:8)<=.8));g=P\(q-m);kkt=abs(g(1:4));
for a=5:8
    if abs(q(a)+1)<1e-10,kkt(end+1)=max(0,-g(a));
    elseif abs(q(a)-.8)<1e-10,kkt(end+1)=max(0,g(a));
    else,kkt(end+1)=abs(g(a));end
end
r.projection_kkt=max(kkt);assert(r.projection_kkt<=1e-8);assert(di.active);
[q0,di0]=mhe_joint_project_prior(zeros(8,1),P,-ones(4,1),.8*ones(4,1));assert(isequal(q0,zeros(8,1)) && ~di0.active);
p0=struct('mean',m,'covariance',P,'measurementsAbsorbed',0);
p1=mhe_joint_arrival('shift',cp,p0,[.12;.01;.03;.02],U);chol(p1.covariance);
r.projected_prior_max=max(p1.mean(5:8));r.projected_prior_min=min(p1.mean(5:8));
jsonfile(fullfile(out,'preflight_partial.json'),r);
assert(r.projected_prior_max<=.8+1e-12 && r.projected_prior_min>=-1-1e-12);
end
function r=residual(p,z),e=mhe_joint_solve('evaluate',p,z);r=e.residual;end
function J=finiteJac(f,z)
h=1e-6;J=zeros(numel(f(z)),numel(z));for i=1:numel(z),e=zeros(size(z));e(i)=h;J(:,i)=(f(z+e)-f(z-e))/(2*h);end
end
function x=independentInputIntegration(z,U,cfg)
% Independent adaptive ODE integration of declared continuous input.
nom=anmpc_nominal_model(init_pfcs18_params());ac=anmpc_config();
[~,xx]=ode45(@rhs,[0,cfg.Tsync],z(1:4),odeset('RelTol',1e-11,'AbsTol',1e-13));x=xx(end,:).';
    function dx=rhs(t,q)
        u=U(:,1)+(t/cfg.Tsync)*(U(:,2)-U(:,1));u(3)=U(3,1);
        dx=anmpc_nl_dynamics([q;u(1)],u(1),u(3),cfg.theta0+abs(cfg.theta0).*z(5:8),u(2),nom,ac);
        dx=dx(1:4)+[0;0;z(9:10)];
    end
end

function r=inputDiagnostics()
cfg=mhe_joint_config(anmpc_nominal_model(init_pfcs18_params()),anmpc_config(),sensor_config("SENS-IDEAL-SYNC"));
z=[.1;.05;.02;-.03;.1;-.1;.08;-.08;.04;-.02];U=[.08,-.11;1.25,1.4;.1,.1];
r.input=U;r.state_parameter_residual=z;r.substeps=[10,20,40];r.reference=independentInputIntegration(z,U,cfg);
r.ode_error=zeros(4,3);r.independent_same_rk4_error=zeros(4,3);
for a=1:3
    cc=cfg;cc.substeps=r.substeps(a);
    x=mhe_joint_model(z(1:4),z(5:8),z(9:10),U,cc);
    r.ode_error(:,a)=x-r.reference;
    r.independent_same_rk4_error(:,a)=x-independentInputRk4(z,U,cc);
end
r.substeps_in_production_unchanged=cfg.substeps;r.threshold=2e-7;
end
function x=independentInputRk4(z,U,cfg)
nom=anmpc_nominal_model(init_pfcs18_params());ac=anmpc_config();x=z(1:4);dt=cfg.Tsync/cfg.substeps;
for a=0:cfg.substeps-1
    t=a*dt;k1=rhs(t,x);k2=rhs(t+dt/2,x+dt*k1/2);k3=rhs(t+dt/2,x+dt*k2/2);k4=rhs(t+dt,x+dt*k3);
    x=x+dt*(k1+2*k2+2*k3+k4)/6;
end
    function dx=rhs(t,q)
        u=U(:,1)+(t/cfg.Tsync)*(U(:,2)-U(:,1));
        dx=anmpc_nl_dynamics([q;u(1)],u(1),U(3,1),cfg.theta0+abs(cfg.theta0).*z(5:8),u(2),nom,ac);
        dx=dx(1:4)+[0;0;z(9:10)];
    end
end

function segments=replayAll(root,old,out)
sources=jsondecode(fileread(fullfile(old,'physical_audit_sources.json')));rows=table();segments=cell(3,1);
for n=1:48
    budgetCheck();q=load(sources(n).file);if isfield(q,'record'),run=q.record.run;else,run=q.run;end
    a=load(fullfile(old,sprintf('physical_audit_%02d.mat',n)),'record','row');r=a.record;cfg=run.meta.mhe_joint_config;
    t=r.t(:);E=run.logs.mhe.estimate.values;D=run.logs.mhe.diagnostic.values;
    sm=interp1(run.logs.sensor.t,run.logs.sensor.values,t,'nearest');
    ctrl=interp1(run.logs.controller.t,run.logs.controller.values,t,'nearest');
    Y=[ctrl(:,1:2),sm(:,6)+cfg.velocityLever*sm(:,7),sm(:,7)].';U=[sm(:,8),sm(:,5),E(:,13)].';
    rho=((r.theta-r.theta_nominal)./abs(r.theta_nominal)).'; valid=logical(r.valid(:));
    means=zeros(8,numel(t),4);priors=cell(4,1);bounds=zeros(4,1);covErr=0;costErr=0;windowErr=0;
    start=find(abs(t-30)<1e-8,1);selected=any(n==10:12);
    for v=1:4
        cv=variant(cfg,v,true);pr=mhe_joint_arrival('init',cv);good=[];
        for j=1:numel(t)
            if sm(j,1)<.5 || E(j,14)<.5,continue;end
            if numel(good)==cfg.Ne+1
                leaving=good(1);next=good(2);good(1)=[];
                ui=U(:,leaving);if any(v==[2,4]),ui=U(:,[leaving,next]);end
                pr=mhe_joint_arrival('shift',cv,pr,Y(:,leaving),ui);
            end
            good(end+1)=j;means(:,j,v)=pr.mean;chol(pr.covariance);
            if selected && j==start,priors{v}=pr;end
            if valid(j)
                bounds(v)=bounds(v)+any(pr.mean(5:8)<-1-1e-12 | pr.mean(5:8)>.8+1e-12);
                if v==1
                    covErr=max(covErr,max(abs(pr.covariance-reshape(D(j,23:86),8,8)),[],'all'));
                    X=reshape(D(j,107:150),4,11);W=reshape(D(j,87:106),2,10);
                    rr=chol(pr.covariance,'lower')\([X(:,1);rho(:,j)]-pr.mean);
                    costErr=max(costErr,abs(rr'*rr-D(j,10)));
                    if mod(j-1,25)==0
                        xx=X(:,1);
                        for h=1:numel(good)-1,xx=mhe_joint_model(xx,rho(:,j),W(:,h),U(:,good(h)),cv);windowErr=max(windowErr,max(abs(xx-X(:,h+1))));end
                    end
                end
            end
        end
    end
    assert(covErr<=1e-7 && costErr<=1e-4 && windowErr<=1e-7,'Sealed history reconstruction failed.');
    assert(all(bounds([3,4])==0),'Constrained prior outside declared box.');
    ids=round(r.prediction_times/cfg.Tsync)+1;errors=zeros(numel(ids),3,4,3);
    for mode=1:3
        for i=1:numel(ids)
            j=ids(i);parameters=[zeros(4,1),rho(:,j),((r.theta_reference(j,:)-r.theta_nominal)./abs(r.theta_nominal)).'];
            for k=1:3
                x=Y(:,j);
                for h=j:j+4
                    ui=U(:,h);
                    if mode==2,ui=U(:,h:h+1);end
                    if mode==3
                        denseCfg=cfg;denseCfg.Tsync=cfg.Tsync/cfg.substeps;denseCfg.substeps=1;
                        for ss=1:cfg.substeps
                            tt=t(h)+([ss-1,ss]*cfg.Tsync/cfg.substeps);
                            ti=interp1(run.logs.truth.t,run.logs.truth.values(:,[7,4]),tt,'linear').';
                            x=mhe_joint_model(x,parameters(:,k),zeros(2,1),[ti;repmat(U(3,h),1,2)],denseCfg);
                        end
                    else,x=mhe_joint_model(x,parameters(:,k),zeros(2,1),ui,cfg);end
                end
                errors(i,k,:,mode)=x-Y(:,j+5);
            end
        end
    end
    inputErr=max(abs(errors(:,:,:,1)-r.prediction_errors),[],'all');assert(inputErr<=1e-7,'Recorded input reproduction failed.');
    for v=1:4
        mode=1+double(any(v==[2,4]));err=errors(:,:,:,mode);scaled=squeeze(sqrt(mean((err./reshape(cfg.measurementStd,1,1,4)).^2,[1,3])));
        body=squeeze(sqrt(mean((err(:,:,3:4)./reshape(cfg.measurementStd(3:4),1,1,2)).^2,[1,3])));
        row=table(n,v,a.row.speed_mps,string(a.row.condition),string(a.row.path_id),sum(valid),bounds(v),bounds(v)/sum(valid), ...
            max(means(5:8,valid,v),[],'all'),min(means(5:8,valid,v),[],'all'),scaled(1),scaled(2),body(1),body(2),covErr,costErr,windowErr,inputErr, ...
            'VariableNames',{'record','variant','speed_mps','condition','path','valid_samples','prior_outside_count','prior_outside_fraction','prior_rho_max','prior_rho_min', ...
            'old_nominal_scaled_rmse','old_parameter_scaled_rmse','old_nominal_body_scaled_rmse','old_parameter_body_scaled_rmse','covariance_replay_error','arrival_cost_replay_error','window_replay_error','prediction_replay_error'});
        rows=[rows;row]; %#ok<AGROW>
    end
    save(fullfile(out,sprintf('audit_%02d.mat',n)),'means','errors','bounds','t','-v7');
    if selected
        s=struct('t',t,'Y',Y,'U',U,'cfg',cfg,'speed',a.row.speed_mps,'E',E,'D',D, ...
            'loggedRho',rho,'referenceRho',((r.theta_reference-r.theta_nominal)./abs(r.theta_nominal)).', ...
            'indices',find(t>=30-1e-8 & t<42-1e-8).','priors',{priors});
        assert(numel(s.indices)==60 && ~isempty(priors{1}));
        xp=reshape(D(start-1,107:150),4,11);wp=reshape(D(start-1,87:106),2,10);
        s.initialSeed=[xp(:,2);rho(:,start-1);reshape([wp(:,2:end),zeros(2,1)],[],1)];s.initialX=xp;s.initialW=wp;segments{n-9}=s;
    end
    writetable(rows,fullfile(out,'replay_48_summary.csv'));
    fprintf('REPLAY %d/48 priorOutside original=%d input=%d prior=%d combined=%d\n',n,bounds);budgetSave();
end
save(fullfile(out,'selected_segments.mat'),'segments','-v7');
end

function [r,row,component]=fitSequence(s,label,variantId,out)
cfg=s.cfg;nt=numel(s.t);indices=s.indices;
r=struct('rho',nan(4,nt),'state',nan(4,nt),'w',nan(2,nt),'cost',nan(1,nt), ...
    'usable',false(1,nt),'exitflag',nan(1,nt),'iterations',nan(1,nt),'solve_ms',nan(1,nt), ...
    'prior_rho',nan(4,nt),'cost_parts',nan(3,nt),'raw_singular',nan(4,nt),'projected_singular',nan(4,nt), ...
    'regularized_singular',nan(4,nt),'weak_direction',nan(4,nt),'information_fraction',nan(1,nt),'without_w_scaled_rmse',nan(1,nt));
pr=s.initialPrior;if isempty(pr),pr=mhe_joint_arrival('init',cfg);end
previous=[];lastRho=zeros(4,1);
if s.kind=="vehicle",committedX=s.initialX;committedW=s.initialW;end
if ~isempty(s.initialSeed),lastRho=s.initialSeed(5:8);end
for j=indices
    a=max(1,j-cfg.Ne);L=j-a;
    if a>1 && (j~=indices(1) || isempty(s.initialPrior))
        pr=mhe_joint_arrival('shift',cfg,pr,s.Y(:,a-1),mhe_joint_interval_input(s.U,a-1,cfg));
    end
    if j==indices(1) && ~isempty(s.initialSeed),seed=s.initialSeed;
    elseif s.kind=="vehicle",seed=[committedX(:,2);lastRho;reshape([committedW(:,2:end),zeros(2,1)],[],1)];
    elseif isempty(previous),seed=[s.Y(:,a);lastRho;zeros(2*L,1)];
    elseif L<cfg.Ne || j<=cfg.Ne+1,seed=[s.Y(:,a);lastRho;reshape([previous.w,zeros(2,1)],[],1)];
    else,seed=[previous.X(:,2);lastRho;reshape([previous.w(:,2:end),zeros(2,1)],[],1)];end
    endInput=j-1;if cfg.inputReconstruction=="linear_measured",endInput=j;end
    reserveCall(sprintf('%s/%s/%02d/t=%.1f',label,s.kind,s.id,s.t(j)));
    sol=mhe_joint_solve(s.Y(:,a:j),s.U(:,a:endInput),pr,cfg,seed);
    if sol.usable
        lastRho=sol.rho;
        if s.kind=="vehicle",committedX=sol.X;committedW=sol.w;end
    end
    r.rho(:,j)=lastRho;r.state(:,j)=sol.x;r.w(:,j)=sol.w(:,end);r.cost(j)=sol.cost;
    r.usable(j)=sol.usable;r.exitflag(j)=sol.exitflag;r.iterations(j)=sol.iterations;r.solve_ms(j)=sol.solveTimeMs;
    r.prior_rho(:,j)=pr.mean(5:8);r.cost_parts(:,j)=sol.costParts;previous=sol;
    r.solver_state(:,j)=sol.x;r.optimized_rho(:,j)=sol.rho;
    if s.kind=="vehicle" && ~sol.usable,r.state(:,j)=s.Y(:,j);end
    save(fullfile(out,sprintf('partial_%s_%s_%02d.mat',label,s.kind,s.id)),'r','sol','pr','j','seed','-v7');
    assert(all(lastRho>=-1-1e-6 & lastRho<=.8+1e-6));
    if any(variantId==[3,4]),assert(all(pr.mean(5:8)>=-1-1e-12 & pr.mean(5:8)<=.8+1e-12));end
    meas=sol.jacobian(9:8+4*(L+1),:);jp=meas(:,5:8);jn=meas(:,[1:4,9:end]);
    projected=jp-jn*pinv(jn,1e-10)*jp;
    augp=[jp;zeros(2*L,4)];augn=[jn;zeros(2*L,4),diag(1./repmat(cfg.processStd,L,1))];
    profiled=augp-augn*pinv(augn,1e-10)*augp;
    r.raw_singular(:,j)=svd(jp);[~,ss,vv]=svd(projected,0);r.projected_singular(:,j)=diag(ss);r.weak_direction(:,j)=vv(:,end);
    r.regularized_singular(:,j)=svd(profiled);r.information_fraction(j)=norm(projected,'fro')^2/max(norm(jp,'fro')^2,realmin);
    xx=sol.X(:,1);errors=zeros(4,L+1);errors(:,1)=xx-s.Y(:,a);
    for h=a:j-1,xx=mhe_joint_model(xx,lastRho,zeros(2,1),mhe_joint_interval_input(s.U,h,cfg),cfg);errors(:,h-a+2)=xx-s.Y(:,h+1);end
    r.without_w_scaled_rmse(j)=sqrt(mean((errors./cfg.measurementStd).^2,'all'));
end
mask=indices;if s.kind=="synthetic",mask=indices(s.t(indices)>=15);end
[common,native,predIds]=forecasts(s,r,cfg);
r.common_prediction_errors=common;r.native_prediction_errors=native;r.prediction_indices=predIds;
cs=squeeze(sqrt(mean((common./reshape(cfg.measurementStd,1,1,4)).^2,[1,3])));
ns=squeeze(sqrt(mean((native./reshape(cfg.measurementStd,1,1,4)).^2,[1,3])));
rhoErr=r.rho(:,mask)-s.referenceRho(:,mask);stateErr=r.state(:,mask)-s.Y(:,mask);
box=abs(r.rho(:,indices)+1)<=1e-6 | abs(r.rho(:,indices)-.8)<=1e-6;
row=table(string(label),string(s.kind),s.id,s.speed,variantId,numel(indices),mean(r.usable(indices)),sum(r.exitflag(indices)<=0), ...
    sqrt(mean(rhoErr.^2,'all')),max(abs(rhoErr),[],'all'),sqrt(mean(stateErr.^2,'all')),cs(1),cs(2),ns(1),ns(2), ...
    mean(any(box,1)),mean(any(r.prior_rho(:,indices)<-1-1e-12 | r.prior_rho(:,indices)>.8+1e-12,1)), ...
    median(r.information_fraction(mask)),median(r.projected_singular(4,mask)),median(r.solve_ms(indices)),max(r.solve_ms(indices)), ...
    mean(r.solve_ms(indices)>cfg.runtime.deadlineMs),mean(r.without_w_scaled_rmse(mask)),mean(r.cost_parts(1,mask)./max(r.cost(mask),realmin)), ...
    'VariableNames',{'variant','kind','sequence','speed_mps','variant_id','optimization_calls','usable_fraction','nonpositive_exit_count', ...
    'rho_reference_rmse','rho_reference_max','state_rmse','common_nominal_scaled_rmse','common_mhe_scaled_rmse','native_nominal_scaled_rmse','native_mhe_scaled_rmse', ...
    'parameter_boundary_fraction','prior_outside_fraction','information_fraction_median','projected_min_singular_median','solve_ms_median','solve_ms_max', ...
    'deadline_exceeded_fraction','window_without_w_scaled_rmse','arrival_cost_fraction'});
component=table();channel=squeeze(sqrt(mean(common.^2,1)));
for k=1:4
    rr=table(string(label),string(s.kind),s.id,s.speed,k,sqrt(mean(rhoErr(k,:).^2)),mean(rhoErr(k,:)),sqrt(mean(stateErr(k,:).^2)), ...
        channel(1,k),channel(2,k),sqrt(mean(r.w(min(k,2),mask).^2)),mean(box(k,:)),median(r.raw_singular(k,mask)),median(r.projected_singular(k,mask)), ...
        'VariableNames',{'variant','kind','sequence','speed_mps','component','rho_reference_rmse','rho_bias','state_rmse', ...
        'prediction_nominal_rmse','prediction_mhe_rmse','process_residual_rms_index_clamped_to_2','boundary_fraction','raw_singular','projected_singular'});
    component=[component;rr]; %#ok<AGROW>
end
budgetSave();
end

function [common,native,ids]=forecasts(s,r,cfg)
indices=s.indices;
if s.kind=="synthetic",ids=11:5:size(s.U,2)-4;else,ids=indices(mod(indices-1,5)==0 & indices+5<=numel(s.t));end
common=zeros(numel(ids),2,4);native=common;commonCfg=cfg;
if s.kind=="vehicle",commonCfg.inputReconstruction="linear_measured";end
for i=1:numel(ids)
    j=ids(i);
    for mode=1:2
        rho=zeros(4,1);if mode==2,rho=r.rho(:,j);end
        for inputMode=1:2
            cc=cfg;if inputMode==1,cc=commonCfg;end
            x=s.Y(:,j);for h=j:j+4,x=mhe_joint_model(x,rho,zeros(2,1),mhe_joint_interval_input(s.U,h,cc),cc);end
            if inputMode==1,common(i,mode,:)=x-s.Y(:,j+5);else,native(i,mode,:)=x-s.Y(:,j+5);end
        end
    end
end
end
function reserveCall(tag)
global MHE_REPAIR_BUDGET
budgetCheck();assert(MHE_REPAIR_BUDGET.calls<MHE_REPAIR_BUDGET.max_calls,'Optimization budget exhausted.');
MHE_REPAIR_BUDGET.calls=MHE_REPAIR_BUDGET.calls+1;MHE_REPAIR_BUDGET.last_call=tag;
fid=fopen(fullfile(MHE_REPAIR_BUDGET.out,'calls.csv'),'a');assert(fid>=0);fprintf(fid,'%d,%.6f,%s\n',MHE_REPAIR_BUDGET.calls,utcnow(),tag);fclose(fid);
end
function budgetCheck()
global MHE_REPAIR_BUDGET
assert(utcnow()-MHE_REPAIR_BUDGET.start_unix<MHE_REPAIR_BUDGET.max_seconds,'Time budget exhausted.');
end
function budgetSave()
global MHE_REPAIR_BUDGET
MHE_REPAIR_BUDGET.elapsed_seconds=utcnow()-MHE_REPAIR_BUDGET.start_unix;
jsonfile(fullfile(MHE_REPAIR_BUDGET.out,'budget.json'),MHE_REPAIR_BUDGET);
end
function t=utcnow(),t=posixtime(datetime('now','TimeZone','UTC'));end
function jsonfile(file,value)
fid=fopen(file,'w');assert(fid>=0);c=onCleanup(@()fclose(fid));fprintf(fid,'%s\n',jsonencode(value,PrettyPrint=true));
end
