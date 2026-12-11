function report = diagnoseStraightOscillation(mode)
%DIAGNOSESTRAIGHTOSCILLATION Approved offline diagnostic; no controller edits.
% Replays native sensor/MHE logs, then checks small-signal model mismatch.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root,fullfile(root,'src'));
if nargin==1 && string(mode)=="supplement"
    report=renderSupplement(root); return;
end
sources = {fullfile(root,'results','fixed_mpc_path_speed_matrix','run_20260910_173525_499'), ...
    fullfile(root,'results','mhe_anmpc_path_speed_matrix','run_20260910_174357_303')};
resultRoot = fullfile(root,'results','straight_oscillation_diagnosis');
if ~isfolder(resultRoot), mkdir(resultRoot); end
out = fullfile(resultRoot,['run_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
[~,lease] = pfcs_result_lifecycle('create',resultRoot,out, ...
    struct('purpose','OFFLINE_STRAIGHT_OSCILLATION_DIAGNOSIS','conclusion_allowed',false));
cleanup = onCleanup(@() pfcs_result_lifecycle('release',resultRoot,out,lease));
base = init_pfcs18_params();
mcfg = mhe_config(base);
cases = cell(2,6); rows = struct([]); local = struct([]);
for chain = 1:2
    sourceAudit = pfcs_result_lifecycle('inspect',fileparts(sources{chain}),sources{chain});
    assert(sourceAudit.manifest_verified);
    summary = readtable(fullfile(sources{chain},'scenario_summary.csv'),'TextType','string');
    summary = summary(ismember(summary.path_id,["straight_L60","turn_left_R52"]),:);
    summary = sortrows(summary,{'path_id','speed_mps'});
    for j = 1:height(summary)
        loaded = load(fullfile(sources{chain},summary.raw_mat_relative_path(j)),'record');
        run = loaded.record.run;
        if chain == 1, cfg = controller_config(); core = @controller_core_step; step = @controller_prediction_step;
        else, cfg = anmpc_config(); core = @anmpc_core_step; step = @anmpc_prediction_step; end
        fingerprint = pfcs_controller_config_fingerprint(cfg);
        assert(fingerprint.controller_config_hash == run.meta.controller_summary.controller_config_hash);
        cfg.captureQpSnapshots = true; % analysis-only copy; numerical configuration unchanged
        snap = run.meta.controller_summary.initial_parameter_snapshot;
        nom = struct('m',snap.mass_kg,'Iz',snap.yaw_inertia_kg_m2,'lf',snap.lf_m, ...
            'lr',snap.lr_m,'lc',snap.cg_to_control_point_m,'modelGain',snap.prediction_model_gain(:), ...
            'steerWn',snap.steering_natural_frequency_rad_s,'steerZeta',snap.steering_damping_ratio);
        s = replay(run,loaded.record.metrics,nom,cfg,mcfg,core,step,chain,base.plant);
        s.path = summary.path_id(j); s.speed = summary.speed_mps(j);
        s.chain = ["Fixed-MPC","MHE-MPC"]; s.chain = s.chain(chain);
        cases{chain,j} = s;
        r = struct('controller',s.chain,'path',s.path,'speed',s.speed, ...
            'replay_command_max_rad',max(abs(s.replayU-s.u)), ...
            'reference_ey_replay_max_m',max(abs(s.replayEy-s.ey)), ...
            'applied_command_max_rad',max(abs(s.applied-s.u)), ...
            'sensor_ey_truth_max_m',max(abs(s.sensorEy-s.trueEy)), ...
            'feedback_ey_truth_rmse_m',rms(s.ey-s.trueEy), ...
            'qp_success_fraction',mean(s.exitflag==1),'fallback_count',sum(s.fallback~=0), ...
            'command_rate_bound_fraction',mean(abs(s.uRate)>=cfg.rateMax-1e-7), ...
            'physical_rate_bound_fraction',mean(abs(s.rate)>=cfg.rateMax-1e-7), ...
            'continuous_rate_bound_time_fraction',s.continuousRateFraction, ...
            'physical_angle_peak_deg',rad2deg(max(abs(s.delta))), ...
            'one_step_affine_angle_rmse_deg',rad2deg(rms(s.affineAngle-s.nextDelta)), ...
            'one_step_nonlinear_angle_rmse_deg',rad2deg(rms(s.nonlinearAngle-s.nextDelta)), ...
            'one_step_actual_actuator_reconstruction_rmse_deg',rad2deg(rms(s.actualActuatorAngle-s.nextDelta)), ...
            'wrong_direction_fraction',mean((s.u-s.delta).*s.rate<0 & abs(s.rate)>deg2rad(1)), ...
            'ltv_fraction',mean(s.mode==0),'early_ey_rmse_m',rms(s.trueEy(s.t>=5 & s.t<=15)), ...
            'late_ey_rmse_m',rms(s.trueEy(s.t>=max(5,s.t(end)-10))), ...
            'period_s',oscillationPeriod(s.t,s.trueEy), ...
            'theta_relative_change_max',max(abs(s.theta./nom.modelGain.'-1),[],'all'));
        assert(r.replay_command_max_rad<1e-8,'Offline command reproduction failed.');
        assert(r.reference_ey_replay_max_m<1e-8,'Reference reproduction failed.');
        rows = [rows;r]; %#ok<AGROW>
        if j <= 3 && chain == 1
            local = [local;localAnalysis(nom,cfg,base.plant,s.speed)]; %#ok<AGROW>
            localRow=struct2table(local(end));
            disp(jsonencode(localRow(:,1:5)));
        end
        disp(jsonencode(r));
    end
end
report = struct('directory',out,'sources',{sources},'summary',struct2table(rows), ...
    'local',struct2table(local),'conclusion_allowed',false,'cases',{cases});
report.diagnosticSource = fileread(mfilename('fullpath')+".m");
guard('diagnosis.mat'); save(fullfile(out,'diagnosis.mat'),'report','-v7.3');
guard('scenario_diagnosis.csv'); writetable(report.summary,fullfile(out,'scenario_diagnosis.csv'));
guard('local_closed_loop.csv'); writetable(report.local(:,1:5),fullfile(out,'local_closed_loop.csv'));
% Tracking and steering figures only; no solver/runtime dashboards.
colors = [0 .32 .7;.85 .25 .08];
for chain = 1:2
    fig = figure('Visible','off','Color','w','Units','inches','Position',[1 1 11 8]);
    tiledlayout(3,3,'TileSpacing','compact','Padding','compact');
    for j = 1:3
        s = cases{chain,j};
        ax = nexttile(j); plot(s.t,s.trueEy,'Color',colors(chain,:),'LineWidth',1.2);
        ylabel('e_y (m)'); title(sprintf('%s, v = %.2f m/s',s.chain,s.speed)); decorate(ax);
        ax = nexttile(3+j); stairs(s.t,rad2deg(s.u),'Color',[.2 .2 .2],'LineWidth',1.1); hold on;
        plot(s.t,rad2deg(s.delta),'Color',colors(chain,:),'LineWidth',1.3);
        plot(s.t+0.2,rad2deg(s.nonlinearAngle),'--','Color',[.15 .6 .3],'LineWidth',1);
        ylabel('Steering (deg)'); decorate(ax);
        if j==1, legend('Command','Actual angle','One-step prediction','Location','best'); end
        ax = nexttile(6+j); plot(s.t,rad2deg(s.rate),'Color',colors(chain,:),'LineWidth',1.1); hold on;
        yline(16,'k:'); yline(-16,'k:'); ylabel('Actual rate (deg/s)'); decorate(ax);
    end
    emit(fig,sprintf('straight_%s.png',char(cases{chain,1}.chain)));
end
fig = figure('Visible','off','Color','w','Units','inches','Position',[1 1 11 6]);
tiledlayout(2,3,'TileSpacing','compact','Padding','compact');
for chain = 1:2
    for j = 1:3
        s = cases{chain,j}; b = cases{chain,j+3};
        ax = nexttile((chain-1)*3+j);
        plot(s.t,s.trueEy,'Color',colors(chain,:),'LineWidth',1.3); hold on;
        plot(b.t,b.trueEy,'--','Color',[.1 .55 .3],'LineWidth',1.3);
        on = find(diff([0;b.mode;0])==1); off = find(diff([0;b.mode;0])==-1)-1;
        for k=1:numel(on), xline(b.t(on(k)),':','RTI on','HandleVisibility','off'); xline(b.t(off(k)),':','RTI off','HandleVisibility','off'); end
        title(sprintf('%s, v = %.2f m/s',s.chain,s.speed)); ylabel('e_y (m)'); decorate(ax);
        if j==1, legend('Straight path','Left-turn path','Location','best'); end
    end
end
emit(fig,'straight_vs_turn.png');
fig = figure('Visible','off','Color','w','Units','inches','Position',[1 1 11 4]);
tiledlayout(1,3,'TileSpacing','compact','Padding','compact');
for j=1:3
    ax=nexttile; plot(local(j).time{1},local(j).nominalResponse{1},'Color',[0 .32 .7],'LineWidth',1.3); hold on;
    plot(local(j).time{1},local(j).actuatorResponse{1},'--','Color',[.85 .25 .08],'LineWidth',1.3);
    ylabel('e_y (m)'); title(sprintf('Local models, v = %.2f m/s',local(j).speed)); decorate(ax);
    if j==1, legend('Nominal first-order actuator','Active-branch second-order actuator','Location','best'); end
end
emit(fig,'local_model_response.png');
report.lifecycle = pfcs_result_lifecycle('seal',resultRoot,out,lease);
audit = pfcs_result_lifecycle('inspect',resultRoot,out); assert(audit.manifest_verified);
disp(out); disp(jsonencode(report.local(:,1:5)));
    function guard(name)
        pfcs_result_lifecycle('assert_writable',resultRoot,out,lease,fullfile(out,name));
    end
    function emit(fig,name)
        guard(name); exportgraphics(fig,fullfile(out,name),'Resolution',450); close(fig);
    end
end

function s = replay(run,metrics,nom,cfg,mcfg,core,step,chain,plant)
t = run.logs.controller.t; c = run.logs.controller.values;
sensor = sample(run.logs.sensor,t,'previous'); truth = sample(run.logs.truth,t,'linear');
applied = sample(run.logs.applied,t,'previous');
if chain==2
    log=run.logs.mhe.estimate;
    [et,ei]=unique(log.t,'last');
    assert(min(t)>=min(et) && max(t)<=max(et));
    estimate=interp1(et,log.values(ei,:),t,'previous');
    assert(all(isfinite(estimate(:,[1:2 9:13])),'all'));
    assert(all(isfinite(estimate(estimate(:,2)>.5,3:8)),'all'));
end
scfg = sensor_config(run.config.sensor_profile);
geometry = struct('mheReferenceX',mcfg.xRef,'mheReferenceY',0, ...
    'controlPointX',run.refCfg.controlPointX,'controlPointY',run.refCfg.controlPointY);
series = pfcs_performance_series(run,metrics);
mask = t>=metrics.scoring_start_time_s-1e-9 & t<=metrics.scoring_end_time_s+1e-9 & c(:,5)>.5 & c(:,11)>.5;
assert(sum(mask)==numel(series.controller.t_s));
n = numel(t); uReplay = zeros(n,1); eyReplay=zeros(n,1); sensorEy=zeros(n,1);
affine=nan(n,1); nonlinear=nan(n,1); thetaApplied=zeros(n,4);
refState=[]; sensorRefState=[]; mem=[]; prevDelta=0; prevEnable=false;
theta=nom.modelGain; hasTheta=false;
for k=1:n
    v=sensor(k,:).';
    if chain==2
        [theta,~,hasTheta]=anmpc_parameter_input(estimate(k,:).',mcfg,theta,hasTheta,nom.modelGain);
        v=mhe_mpc_measurement_fusion(v,estimate(k,:).',mcfg.stateCount,geometry);
    end
    thetaApplied(k,:)=theta.';
    if v(1)<=.5
        mem=[]; prevEnable=false; continue;
    end
    meas=struct('enable',v(1)>.5,'Xc',v(2),'Yc',v(3),'psi',v(4), ...
        'vx',v(5),'vy',v(6),'r',v(7),'deltaCal',v(8),'VX',v(9),'VY',v(10));
    if ~prevEnable, prevDelta=v(8); end
    if chain==1, fb=controller_preprocess(meas,prevDelta,scfg,cfg);
    else, fb=anmpc_preprocess(meas,prevDelta,scfg,cfg); end
    [ref,refState]=reference_error(run.path,[fb.Xc fb.Yc fb.psi],fb.vx,refState,run.refCfg);
    [sr,sensorRefState]=reference_error(run.path,sensor(k,2:4),sensor(k,5),sensorRefState,run.refCfg);
    sensorEy(k)=sr.ey;
    preview=reference_preview(run.path,ref.sStar,fb.vx,cfg.Np,run.refCfg);
    fb.e_y=ref.ey; fb.e_psi=ref.ePsi; fb.kappaPrev=preview.kappa; fb.enable=ref.refValid>.5;
    [uReplay(k),d,mem]=core(fb,theta,mem,nom,cfg);
    eyReplay(k)=ref.ey;
    if fb.enable && isfield(d,'qpSnapshot') && d.qpSnapshot.success
        q=d.qpSnapshot; pred=q.c0+q.Gu*q.U; affine(k)=pred(5);
        xn=step(q.x0,uReplay(k),preview.kappa(1),theta,fb.vx,nom,cfg); nonlinear(k)=xn(5);
    end
    prevDelta=v(8); prevEnable=true;
end
s=struct('t',t(mask),'ey',c(mask,1),'trueEy',series.controller.ey_truth_m, ...
    'epsi',c(mask,2),'u',c(mask,13),'delta',truth(mask,7),'rate',truth(mask,8), ...
    'theta',thetaApplied(mask,:),'mode',c(mask,6),'exitflag',c(mask,7),'fallback',c(mask,30), ...
    'replayU',uReplay(mask),'replayEy',eyReplay(mask),'sensorEy',sensorEy(mask), ...
    'applied',applied(mask,1),'affineAngle',affine(mask),'nonlinearAngle',nonlinear(mask));
nextTruth=sample(run.logs.truth,t(mask)+cfg.Ts,'linear');
s.nextDelta=nextTruth(:,7); s.uRate=[0;diff(s.u)]/cfg.Ts;
s.actualActuatorAngle=zeros(size(s.t));
states=truth(mask,[7 8 34]);
for k=1:numel(s.t)
    z=states(k,:).'; h=.001; n=round(cfg.Ts/h);
    for j=1:n
        k1=actuatorRhs(z,s.u(k),plant); k2=actuatorRhs(z+h*k1/2,s.u(k),plant);
        k3=actuatorRhs(z+h*k2/2,s.u(k),plant); k4=actuatorRhs(z+h*k3,s.u(k),plant);
        z=z+h*(k1+2*k2+2*k3+k4)/6;
        z(1)=min(max(z(1),-plant.deltaMax),plant.deltaMax);
        z(2)=min(max(z(2),-plant.deltaRateMax),plant.deltaRateMax);
        z(3)=min(max(z(3),-plant.deltaMax),plant.deltaMax);
        if abs(z(1))>=plant.deltaMax-plant.projectionTolerance && z(1)*z(2)>0, z(2)=0; end
    end
    s.actualActuatorAngle(k)=z(1);
end
ix=run.logs.truth.t>=metrics.scoring_start_time_s & run.logs.truth.t<=metrics.scoring_end_time_s;
tt=run.logs.truth.t(ix); vv=run.logs.truth.values(ix,8);
s.continuousRateFraction=trapz(tt,double(abs(vv)>=cfg.rateMax-1e-7))/(tt(end)-tt(1));
end

function dz=actuatorRhs(z,u,p)
dd=p.steerWn^2*(z(3)-z(1))-2*p.steerZeta*p.steerWn*z(2);
if abs(z(2))>=p.deltaRateMax-p.projectionTolerance && z(2)*dd>0, dd=0; end
d=z(2);
if abs(z(1))>=p.deltaMax-p.projectionTolerance
    if z(1)*d>0, d=0; end
    if z(1)*z(2)>=0 && z(1)*dd>0, dd=0; end
end
e=u-z(3); dz=[d;dd;p.hysteresisRate*sign(e)*max(abs(e)-p.hysteresisHalfWidth,0)];
end

function v=sample(log,t,method)
[times,idx]=unique(log.t,'last');
v=interp1(times,log.values(idx,:),t,method,NaN);
assert(all(isfinite(v),'all'),'Requested timestamp is outside stored log.');
end

function p=oscillationPeriod(t,y)
idx=find(islocalmax(y) & t>5);
if numel(idx)>=3, p=median(diff(t(idx))); else, p=NaN; end
end

function r=localAnalysis(nom,cfg,p,v)
% Same unconstrained finite-horizon law, including previous-command state.
cfg.captureQpSnapshots=true;
fb=struct('e_y',0,'e_psi',0,'vy',0,'r',0,'delta',0,'vx',v, ...
    'kappaPrev',zeros(1,cfg.Np+1),'enable',true);
[~,d]=controller_core_step(fb,nom.modelGain,[],nom,cfg); q=d.qpSnapshot;
H=q.H(1:cfg.Nc,1:cfg.Nc); F=zeros(cfg.Nc,6);
for j=1:6
    f=fb; mem=[];
    if j<=5
        names={'e_y','e_psi','vy','r','delta'}; f.(names{j})=1e-4;
    else
        mem=struct('plan',zeros(cfg.Np,1),'lastU',1e-4,'failCount',0,'z0',[],'fault',false);
    end
    [u,dj]=controller_core_step(f,nom.modelGain,mem,nom,cfg);
    F(:,j)=dj.qpSnapshot.f(1:cfg.Nc)/1e-4;
    uq=-H\dj.qpSnapshot.f(1:cfg.Nc);
    assert(abs(u-uq(1))<1e-8,'Local inactive-constraint gain check failed.');
end
K=H\F; K=K(1,:);
[A,B]=controller_prediction_linearize(zeros(5,1),0,0,nom.modelGain,v,nom,cfg);
nominal=[A zeros(5,1);zeros(1,6)]-[B;1]*K;
% Vehicle Jacobian retained; replace only actuator by Plant active branch.
Ac=zeros(4); bc=zeros(4,1); h=1e-6;
for j=1:5
    x=zeros(5,1); x(j)=h;
    plus=controller_nl_dynamics(x,0,0,nom.modelGain,v,nom,cfg);
    minus=controller_nl_dynamics(-x,0,0,nom.modelGain,v,nom,cfg);
    if j<=4, Ac(:,j)=(plus(1:4)-minus(1:4))/(2*h); else, bc=(plus(1:4)-minus(1:4))/(2*h); end
end
actual=zeros(7); actual(1:4,1:4)=Ac; actual(1:4,5)=bc;
actual(5,6)=1; actual(6,5)=-nom.steerWn^2;
actual(6,6)=-2*nom.steerZeta*nom.steerWn; actual(6,7)=nom.steerWn^2;
actual(7,7)=-p.hysteresisRate; input=zeros(7,1); input(7)=p.hysteresisRate;
zoh=expm([actual input;zeros(1,8)]*cfg.Ts); Aa=zoh(1:7,1:7); Ba=zoh(1:7,8);
select=zeros(6,8); select(1:5,1:5)=eye(5); select(6,8)=1;
augmented=[Aa zeros(7,1);zeros(1,8)]-[Ba;1]*K*select;
% Active-branch diagnostic additionally retaining front/rear tire relaxation.
th=nom.modelGain; At=zeros(9); Bt=zeros(9,1);
At(1,2)=v; At(1,3)=1; At(1,4)=nom.lc; At(2,4)=1;
At(3,4)=-v; At(3,5)=th(1); At(3,6)=th(2);
At(4,5)=th(3); At(4,6)=-th(4);
At(5,3)=1/p.sigmaAlpha(1); At(5,4)=nom.lf/p.sigmaAlpha(1); At(5,5)=-v/p.sigmaAlpha(1);
At(6,3)=1/p.sigmaAlpha(3); At(6,4)=-nom.lr/p.sigmaAlpha(3); At(6,6)=-v/p.sigmaAlpha(3); At(6,7)=-v/p.sigmaAlpha(3);
At(7:9,7:9)=actual(5:7,5:7); Bt(9)=p.hysteresisRate;
zt=expm([At Bt;zeros(1,10)]*cfg.Ts);
St=zeros(6,10); St(1:4,1:4)=eye(4); St(5,7)=1; St(6,10)=1;
augT=[zt(1:9,1:9) zeros(9,1);zeros(1,10)]-[zt(1:9,10);1]*K*St;
en=eig(nominal); ea=eig(augmented); et=eig(augT);
[~,ii]=max(abs(ea)); period=2*pi*cfg.Ts/abs(angle(ea(ii)));
r=struct('speed',v,'nominal_radius',max(abs(en)),'actuator_mismatch_radius',max(abs(ea)), ...
    'actuator_and_tire_radius',max(abs(et)),'actuator_mode_period_s',period, ...
    'nominal_eigs',{en.'},'actuator_eigs',{ea.'},'tire_eigs',{et.'},'gain',{K});
time=(0:150)'*cfg.Ts; xn=zeros(6,1); xa=zeros(8,1); xn(1)=.01; xa(1)=.01;
yn=zeros(size(time)); ya=yn;
for k=1:numel(time), yn(k)=xn(1); ya(k)=xa(1); xn=nominal*xn; xa=augmented*xa; end
r.time={time}; r.nominalResponse={yn}; r.actuatorResponse={ya};
% Cells keep table variables scalar-width and preserve complex eigenvectors.
end

function decorate(ax)
grid(ax,'on'); box(ax,'on'); xlabel(ax,'Time (s)');
set(ax,'FontName','Times New Roman','FontSize',10,'LineWidth',.8,'GridAlpha',.15);
end

function report=renderSupplement(root)
% Read-only follow-up on sealed replay; no repeated controller execution.
resultRoot=fullfile(root,'results','straight_oscillation_diagnosis');
source=fullfile(resultRoot,'run_20260910_203410_922');
audit=pfcs_result_lifecycle('inspect',resultRoot,source); assert(audit.manifest_verified);
a=load(fullfile(source,'diagnosis.mat'),'report'); original=a.report;
out=fullfile(resultRoot,['supplement_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,out,struct('source',source,'conclusion_allowed',false));
cleanup=onCleanup(@() pfcs_result_lifecycle('release',resultRoot,out,lease));
rows=struct([]);
for chain=1:2
    for j=1:3
        s=original.cases{chain,j}; b=original.cases{chain,j+3};
        switchIdx=find(b.mode>0,1); tt=b.t(1:switchIdx-1);
        near=abs(s.rate)>=.95*deg2rad(16);
        row=struct('controller',s.chain,'speed',s.speed, ...
            'rate_peak_sampled_deg_s',rad2deg(max(abs(s.rate))), ...
            'near_rate_limit_sample_fraction',mean(near), ...
            'last_pre_rti_time_s',tt(end), ...
            'pre_rti_ey_max_difference_m',max(abs(interp1(s.t,s.trueEy,tt)-b.trueEy(1:switchIdx-1))), ...
            'pre_rti_command_max_difference_rad',max(abs(interp1(s.t,s.u,tt)-b.u(1:switchIdx-1))), ...
            'left_path_rti_duration_s',sum(b.mode)*.2);
        rows=[rows;row]; %#ok<AGROW>
    end
end
report=struct('directory',out,'source',source,'summary',struct2table(rows),'conclusion_allowed',false);
report.source_code=fileread(mfilename('fullpath')+".m");
pfcs_result_lifecycle('assert_writable',resultRoot,out,lease,fullfile(out,'supplement.mat'));
save(fullfile(out,'supplement.mat'),'report');
pfcs_result_lifecycle('assert_writable',resultRoot,out,lease,fullfile(out,'supplement.csv'));
writetable(report.summary,fullfile(out,'supplement.csv'));
fig=figure('Visible','off','Color','w','Units','inches','Position',[1 1 11 4]);
layout=tiledlayout(1,3,'TileSpacing','compact','Padding','compact');
title(layout,'Local linear diagnostic only: constraints and deadband omitted','FontWeight','normal','FontSize',11);
for j=1:3
    q=original.local(j,:); t=q.time{1}; yn=q.nominalResponse{1}; ya=q.actuatorResponse{1};
    keep=t<=8;
    ax=nexttile; plot(t(keep),yn(keep),'Color',[0 .32 .7],'LineWidth',1.3); hold on;
    plot(t(keep),ya(keep),'--','Color',[.85 .25 .08],'LineWidth',1.3);
    title(sprintf('v = %.2f m/s',q.speed)); ylabel('e_y (m)'); decorate(ax);
    if j==1, legend('Nominal actuator','Second-order active branch','Location','best'); end
end
pfcs_result_lifecycle('assert_writable',resultRoot,out,lease,fullfile(out,'local_response_detail.png'));
exportgraphics(fig,fullfile(out,'local_response_detail.png'),'Resolution',450); close(fig);
report.lifecycle=pfcs_result_lifecycle('seal',resultRoot,out,lease);
audit=pfcs_result_lifecycle('inspect',resultRoot,out); assert(audit.manifest_verified);
disp(out); disp(jsonencode(report.summary)); disp(audit.content_tree_sha256);
end
