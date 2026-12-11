function report=frozen_mhe_evidence(action,root)
% Approved offline audit and twelve bounded model-matched sequences. No learning.
out=fullfile(root,'results','frozen_fusion_mhe_evidence_20261021');
switch string(action)
    case "prepare"
        suite=matlab.unittest.TestSuite.fromFile(fullfile(root,'tests','mheJointEstimatorTest.m'));
        result=run(suite);assert(all([result.Passed]),'Estimator correctness preflight failed.');
        [c,v,source]=fusion_shared_rl_scenario_runner('configuration');
        paths=["results/rl_td3_preview_result_audit/current_mpc_tracking_20260915_164012_526", ...
            "results/plant_mismatch/fixed_parameter_mismatch/payload_1200kg_20260915_181617_848", ...
            "results/plant_mismatch/time_varying_mismatch/payload_ramp_1200_to_2300_20260915_201604_868", ...
            "results/plant_mismatch/time_varying_disturbed_mismatch/payload_ramp_force_1000N_20260917_205346_358"];
        declarations=cell(1,4);
        for i=1:4,z=load(fullfile(root,paths(i),'report.mat'),'report');declarations{i}=z.report.declaration;end
        originalMpc=localize(declarations{1}.mpc_source,root);
        fprintf('EXISTING_MPC_SOURCE=%s\n',originalMpc);
        z=load(fullfile(originalMpc,'report.mat'),'report');scenes=z.report.declaration.scenarios;
        assert(numel(scenes)==12);
        report=struct('preflight_passed',true,'tests',numel(result),'original_mpc',originalMpc, ...
            'paths',paths,'reward',c.policy.cfg.reward,'scale',c.policy.cfg.scale,'conclusion_allowed',false);
        save(fullfile(out,'prepared.mat'),'c','v','source','paths','declarations','originalMpc','scenes','report','-v7.3');
        jsonfile(fullfile(out,'preflight.json'),report);
    case "identification"
        assert(~isfile(fullfile(out,'identification_started.json')),'No automatic reruns.');
        clock=tic;started=posixtime(datetime('now','TimeZone','UTC'));
        jsonfile(fullfile(out,'identification_started.json'),struct('start_unix',started,'max_seconds',7200,'max_sequences',12));
        z=load(fullfile(out,'prepared.mat'),'c');cfg=z.c.mhe;rows=table();sequences=cell(12,1);count=0;
        for speed=[.8,1.25,2]
            for drift=[false,true]
                for strong=[true,false]
                    assert(toc(clock)<7100,'Identification budget reached.');count=count+1;
                    t=(0:.2:20).';N=numel(t)-1;k=0:N-1;
                    delta=zeros(1,N);if strong,delta=.12*sin(1.3*k)+.035*sin(.47*k);end
                    U=[delta;speed*ones(1,N);zeros(1,N)];
                    rho=repmat([.10;-.10;.08;-.08],1,N+1);
                    if drift,rho=rho+[.08;-.06;.04;-.03]*(t.'/20);end
                    Y=zeros(4,N+1);
                    for j=1:N,Y(:,j+1)=mhe_joint_model(Y(:,j),rho(:,j),zeros(2,1),U(:,j),cfg);end
                    assert(all(Y>=cfg.stateLower & Y<=cfg.stateUpper,'all'),'Synthetic trajectory outside estimator domain.');
                    est=zeros(4,N+1);state=zeros(4,N+1);usable=false(N+1,1);w=zeros(2,N+1);
                    prior=mhe_joint_arrival('init',cfg);prev=[];lastRho=zeros(4,1);info=zeros(N+1,1);
                    for j=2:N+1
                        assert(toc(clock)<7100,'Identification budget reached.');
                        a=max(1,j-cfg.Ne);L=j-a;
                        if a>1,prior=mhe_joint_arrival('shift',cfg,prior,Y(:,a-1),U(:,a-1));end
                        if isempty(prev),seed=[Y(:,a);lastRho;zeros(2*L,1)];
                        elseif L<cfg.Ne || j<=cfg.Ne+1,seed=[Y(:,a);lastRho;reshape([prev.w,zeros(2,1)],[],1)];
                        else,seed=[prev.X(:,2);lastRho;reshape([prev.w(:,2:end),zeros(2,1)],[],1)];end
                        sol=mhe_joint_solve(Y(:,a:j),U(:,a:j-1),prior,cfg,seed);
                        usable(j)=sol.usable;
                        if sol.usable,lastRho=sol.rho;end
                        est(:,j)=lastRho;state(:,j)=sol.x;w(:,j)=sol.w(:,end);prev=sol;
                        J=[];
                        for h=a:j-1,[~,D]=mhe_joint_model(Y(:,h),zeros(4,1),zeros(2,1),U(:,h),cfg);J=[J;D(:,5:8)];end %#ok<AGROW>
                        info(j)=min(svd(J));
                    end
                    mask=t>=15;err=est-rho;
                    [nomErr,estErr]=forecast(Y,U,est,cfg);
                    change=NaN;if nomErr>1e-12,change=100*(estErr/nomErr-1);end
                    row=table(count,speed,drift,strong,mean(usable(2:end)), ...
                        sqrt(mean(err(:,mask).^2,'all')),max(abs(err(:,mask)),[],'all'), ...
                        sqrt(mean((state(:,mask)-Y(:,mask)).^2,'all')), ...
                        mean(info(mask)),nomErr,estErr,change, ...
                        'VariableNames',{'sequence','speed_mps','drifting','strong_excitation','usable_fraction', ...
                        'terminal_rho_rmse','terminal_rho_max_abs','terminal_state_rmse','terminal_information_min_singular', ...
                        'prediction_nominal_scaled_rmse','prediction_mhe_scaled_rmse','prediction_change_percent'});
                    rows=[rows;row];sequences{count}=struct('t',t,'U',U,'Y',Y,'rho_true',rho, ...
                        'rho_est',est,'state_est',state,'usable',usable,'process_residual',w,'information',info); %#ok<AGROW>
                    save(fullfile(out,sprintf('identification_%02d.mat',count)),'row','t','U','Y','rho','est','state','usable','w','info','-v7');
                    writetable(rows,fullfile(out,'identification_summary.csv'));
                    fprintf('IDENTIFICATION %d/12 speed=%.2f drift=%d strong=%d rhoRMSE=%.6g predictionChange=%.3f%%\n', ...
                        count,speed,drift,strong,row.terminal_rho_rmse,row.prediction_change_percent);
                end
            end
        end
        report=struct('completed_sequences',count,'wall_seconds',toc(clock),'budget_seconds',7200, ...
            'training_updates',0,'critic_updates',0,'conclusion_allowed',false);
        save(fullfile(out,'identification.mat'),'rows','sequences','cfg','report','-v7.3');jsonfile(fullfile(out,'identification_report.json'),report);
    case "audit"
        z=load(fullfile(out,'prepared.mat'));rows=table();records=cell(48,1);sources=cell(48,1);count=0;
        labels=["baseline","fixed","varying","disturbed"];
        for condition=1:4
            for n=1:12
                count=count+1;
                if condition==1
                    file=fullfile(z.originalMpc,'scenarios',sprintf('case_%d_2.mat',n));q=load(file,'record');r=q.record.run;
                    base=init_pfcs18_params();plant=base.plant;plant.Calpha0=plant.Calpha0*1.1;
                    plant.massModel.time=[0;r.config.t_end_s];plant.massModel.payload=[0;0];
                else
                    file=fullfile(root,z.paths(condition),sprintf('raw_%02d_2.mat',n));q=load(file,'run');r=q.run;
                    if condition==2,variant=z.declarations{condition}.variant;else,variant=z.declarations{condition}.variants{n};end
                    plant=variant.plant;
                end
                sources{count}=struct('file',file,'sha256',filehash(file));
                cfg=r.meta.mhe_joint_config;el=r.logs.mhe.estimate;dl=r.logs.mhe.diagnostic;
                t=el.t(:);E=el.values;D=dl.values;sm=interp1(r.logs.sensor.t,r.logs.sensor.values,t,'nearest');
                assert(size(E,2)==15 && size(D,2)==150);
                tr=interp1(r.logs.truth.t,r.logs.truth.values,t,'linear');
                props=pfcs_mass_properties(plant.massModel,t);
                payloadError=max(abs(props.mg-tr(:,43)));assert(payloadError<1e-6,'Payload reconstruction mismatch.');
                thetaRef=physicalReference(plant,props);theta=E(:,7:10);theta0=cfg.theta0(:).';
                cfgPlant=cfg;cfgPlant.nom.lf=props.lf(1);cfgPlant.nom.lr=props.lr(1); %#ok<NASGU>
                valid=E(:,2)>.5 & t>=2 & t<=r.termination.logical_time_s+1e-9;
                err=(theta-thetaRef)./abs(thetaRef);nomErr=(theta0-thetaRef)./abs(thetaRef);
                Y=[r.logs.controller.values(:,1:2),sm(:,6)+cfg.velocityLever*sm(:,7),sm(:,7)].';
                U=[sm(:,8),sm(:,5),E(:,13)].';
                rho=((theta-theta0)./abs(theta0)).';
                predT=[];predErrors=[];
                for j=find(valid).'
                    if mod(j-1,5)~=0 || j+5>numel(t) || t(j+5)>r.termination.logical_time_s,continue;end
                    candidates=[zeros(4,1),rho(:,j),((thetaRef(j,:)-theta0)./abs(theta0)).'];
                    er=zeros(3,4);
                    for mode=1:3
                        x=Y(:,j);
                        for h=j:j+4,x=mhe_joint_model(x,candidates(:,mode),zeros(2,1),U(:,h),cfg);end
                        er(mode,:)=(x-Y(:,j+5)).';
                    end
                    predT(end+1,1)=t(j);predErrors(end+1,:,:)=er; %#ok<AGROW>
                end
                scaled=squeeze(sqrt(mean((predErrors./reshape(cfg.measurementStd,1,1,4)).^2,[1,3])));
                channel=squeeze(sqrt(mean(predErrors.^2,1)));
                row=table(labels(condition),n,z.scenes{n}.row.speed_mps,string(z.scenes{n}.row.path_id), ...
                    sum(valid),payloadError,sqrt(mean(err(valid,:).^2,'all')),sqrt(mean(nomErr(valid,:).^2,'all')), ...
                    mean(E(:,2)>.5),scaled(1),scaled(2),scaled(3),100*(scaled(2)/scaled(1)-1), ...
                    channel(1,1),channel(2,1),channel(3,1), ...
                    'VariableNames',{'condition','scenario_order','speed_mps','path_id','valid_parameter_samples', ...
                    'payload_max_error_kg','physical_reference_relative_rmse','nominal_reference_relative_rmse', ...
                    'usable_fraction','prediction_nominal_scaled_rmse','prediction_mhe_scaled_rmse','prediction_reference_scaled_rmse', ...
                    'prediction_change_percent','prediction_nominal_ey_rmse_m','prediction_mhe_ey_rmse_m','prediction_reference_ey_rmse_m'});
                rows=[rows;row]; %#ok<AGROW>
                records{count}=struct('condition',labels(condition),'scenario_order',n,'t',t,'theta',theta, ...
                    'theta_reference',thetaRef,'theta_nominal',theta0,'valid',valid,'diagnostic',D, ...
                    'prediction_times',predT,'prediction_errors',predErrors,'payload',props.mg);
                record=records{count};save(fullfile(out,sprintf('physical_audit_%02d.mat',count)),'record','row','-v7');
                writetable(rows,fullfile(out,'physical_audit_summary.csv'));
                fprintf('PHYSICAL_AUDIT %d/48 %s case=%d paramRMSE=%.3f predictionChange=%.2f%%\n', ...
                    count,labels(condition),n,row.physical_reference_relative_rmse,row.prediction_change_percent);
            end
        end
        report=struct('records',count,'new_trajectories',0,'missing_records',0,'conclusion_allowed',false, ...
            'reference_type',"STATIC_LOAD_PHYSICAL_REFERENCE_NOT_EXACT_GLOBAL_EQUIVALENT_TRUTH", ...
            'prediction_type',"ONE_SECOND_RECORDED_INPUT_CONDITIONAL_OPEN_LOOP_FROM_SAME_MEASURED_STATE");
        save(fullfile(out,'physical_audit.mat'),'records','rows','sources','report','-v7.3');
        jsonfile(fullfile(out,'physical_audit_report.json'),report);jsonfile(fullfile(out,'physical_audit_sources.json'),sources);
    otherwise,error('Unknown operation.');
end
end

function theta=physicalReference(p,a)
Ff=a.m*p.g.*a.lr./(a.lf+a.lr)/2;Fr=a.m*p.g.*a.lf./(a.lf+a.lr)/2;
Cf=2*p.Calpha0(1)*(Ff/p.Fz0(1)).^p.loadExponent;
Cr=2*p.Calpha0(3)*(Fr/p.Fz0(3)).^p.loadExponent;
theta=[Cf./a.m,Cr./a.m,a.lf.*Cf./a.Iz,a.lr.*Cr./a.Iz];
end
function [base,estimated]=forecast(Y,U,rho,cfg)
errors=zeros(0,2,4);
for j=11:5:size(U,2)-4
    for mode=1:2
        q=zeros(4,1);if mode==2,q=rho(:,j);end
        x=Y(:,j);for h=j:j+4,x=mhe_joint_model(x,q,zeros(2,1),U(:,h),cfg);end
        errors(end+double(mode==1),mode,:)=(x-Y(:,j+5))./cfg.measurementStd;
    end
end
v=squeeze(sqrt(mean(errors.^2,[1,3])));base=v(1);estimated=v(2);
end
function p=localize(p,root)
p=replace(string(p),'\','/');i=strfind(p,'results/');assert(~isempty(i));p=fullfile(root,extractAfter(p,i(end)-1));
end
function jsonfile(p,s)
fid=fopen(p,'w');assert(fid>=0);g=onCleanup(@()fclose(fid));fprintf(fid,'%s\n',jsonencode(s,PrettyPrint=true));
end
function h=filehash(p)
fid=fopen(p,'rb');assert(fid>=0);g=onCleanup(@()fclose(fid));d=java.security.MessageDigest.getInstance('SHA-256');
while ~feof(fid),b=fread(fid,1048576,'*uint8');d.update(typecast(b,'int8'));end
h=lower(string(reshape(dec2hex(typecast(d.digest(),'uint8'),2).',1,[])));
end
