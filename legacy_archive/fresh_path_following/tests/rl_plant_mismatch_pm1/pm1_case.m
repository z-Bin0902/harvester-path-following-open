function summary=pm1_case(root,caseDir,refsFile,condition,arm,n)
%PM1_CASE One reserved, non-retriable run of docs/RL_PLANT_MISMATCH_PM1_PROTOCOL.md: arm RL (M-s04), MPG, MP5H,
% F or FG on C1 scene n under the Plant-side condition P1 (Plant cornering stiffness 0.6 x the nominal 1.1) or
% P2 (constant 2300 kg payload, nominal empty). Every controller keeps the C1 K0 nominal model; only the Plant
% changes. The K0 level and MPC option statements are copied verbatim from tests/mpc_confirm_c1/c1_case.m.
% Truth enters Analysis only (metrics, wiring check of the Plant record, steering-equation residual).
root=char(root); caseDir=char(caseDir); refsFile=char(refsFile); condition=string(condition); arm=string(arm);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','mpc_confirm_c1'),fileparts(mfilename('fullpath')));
assert(ismember(condition,["P1","P2"]),'PFCS:PM1:Condition','Unknown condition %s.',condition);
assert(ismember(arm,["RL","MPG","MP5H","F","FG"]),'PFCS:PM1:Arm','Unknown arm %s.',arm);
if ~isfolder(caseDir), mkdir(caseDir); end
startedFile=fullfile(caseDir,'matlab_started.json');
assert(~isfile(startedFile),'PFCS:PM1:RepeatedAttempt','This run already started; retries are forbidden.');
writeJson(startedFile,struct('condition',condition,'arm',arm,'scene',n,'started_utc',utcNow(),'retry_allowed',false));
summary=struct('condition',condition,'arm',arm,'scene',n,'execution_status',"NOT_STARTED", ...
    'analysis_status',"NOT_STARTED",'passed',false,'conclusion_allowed',false);
RHO=0.6; PAYLOAD=2300;
r=[]; d=[]; exception=[]; elapsed=NaN; declaration=struct(); cleanup=onCleanup(@resetHarness); %#ok<NASGU>
base=arm; fixedArm=ismember(base,["F","FG"]); stiff=ismember(base,["FG","MPG"]); mismatch="K0";
try
    C=c1_scenes(root); d=C.scenes{n}; init=C.initial_errors; weights=C.unified.weights;
    a=d.row; summary.path_id=string(a.path_id); summary.speed_mps=a.speed_mps;
    if stiff, assert(a.speed_mps<=1.25+1e-12,'PFCS:PM1:Speed','Stiffened arms run only at <= 1.25 m/s.'); end
    P=jsondecode(fileread(fullfile(root,'results','mhe_actuator_stage2_20261024','peff_attempt_01','peff_summary.json'))); pe=P.P_eff;
    levels=struct('K0',[1 pe.wn pe.zeta 0],'K1',[.6 pe.wn pe.zeta 0],'K2',[1 1.5 .9 0], ...
        'K3',[1 pe.wn pe.zeta 1.5],'K4',[.6 1.5 .9 1.5]);
    [plantOverride,loadId,variant,plantDecl]=plantCondition(condition,RHO,PAYLOAD);
    if arm=="RL"
        z=load(fullfile(root,'results','rl_bc_coverage_r4_20261112','bc_M_s04','bc_policy.mat'),'policy'); policy=z.policy;
        rctx=struct('plant_solver',"ode15s",'wall_clock_limit_s',560,'controller_interface',"ORIGINAL", ...
            'study_purpose',"RL_PLANT_MISMATCH_PM1_20261117",'training_exploration',false);
        declaration=struct('arm',arm,'condition',condition,'scene',n,'path_id',string(a.path_id),'speed_mps',a.speed_mps, ...
            'initial_errors',init,'load_id',loadId,'plant_override',plantOverride,'plant',plantDecl, ...
            'run_context',rctx,'conclusion_allowed',false);
        save(fullfile(caseDir,'predeclared.mat'),'declaration','-v7.3');
        writeJson(fullfile(caseDir,'declaration.json'),declaration);
        watch=tic;
        r=rl_td3_scenario_runner(d.path,a.speed_mps,loadId,a.sensor_profile_id,a.random_seed, ...
            init,a.requested_duration_s,policy,plantOverride,rctx,variant);
        elapsed=toc(watch);
    else
        w=weights; candidate="gentle_tracking";
        if base=="FG"
            w.qEy=sqrt(2)*w.qEy; w.qEpsi=sqrt(2)*w.qEpsi; w.rDu=w.rDu/sqrt(2); candidate="gentle_tracking_g2";
        end
        ctx=struct('tuning_set_id',"UNIFIED_FOUR_ALGORITHM_TEST_20261023",'candidate_id',candidate, ...
            'phase',"NOMINAL_CANDIDATE",'weights',w);
        v=levels.(char(mismatch)); q=struct('wn',v(2),'zeta',v(3),'offset_deg',v(4));
        if fixedArm
            shadow=struct('enabled',false,'mode',"M0",'mpc_actuator_model',"second");
        else
            shadow=struct('enabled',true,'mode',"M4",'controller_authority',"MHE_MPC", ...
                'estimator_profile',"JOINT_PAPER",'arrival_penalty_mode',"joint",'stop_at_path_end',true, ...
                'input_reconstruction',"linear_measured",'curvature_reconstruction',"path_station", ...
                'published_state',"estimate");
            shadow.mpc_actuator_model="second"; shadow.actuator_identification=true; shadow.mpc_actuator_source="mhe";
            shadow.actuator_identification_gate="burst_hybrid";
        end
        shadow.mpc_actuator_parameters=q; shadow.mpc_reference_model="steady_state_blend";
        if v(1)~=1, shadow.controller_calpha_scale=v(1); end
        if base=="MPG", shadow.mpc_weight_schedule=struct('mode',"constant",'gain',2); end
        % P1 only: keep the controller-side nominal stiffness at 1.1 while the Plant runs at 1.1*RHO.
        if condition=="P1", shadow.controller_calpha_scale=1/RHO; end
        declaration=struct('arm',arm,'condition',condition,'scene',n,'path_id',string(a.path_id),'speed_mps',a.speed_mps, ...
            'initial_errors',init,'load_id',loadId,'plant_override',plantOverride,'plant',plantDecl, ...
            'shadow',shadow,'run_context',ctx,'conclusion_allowed',false);
        save(fullfile(caseDir,'predeclared.mat'),'declaration','-v7.3');
        writeJson(fullfile(caseDir,'declaration.json'),declaration);
        watch=tic; fixed_mpc_scenario_runner('reset');
        r=fixed_mpc_scenario_runner(d.path,a.speed_mps,loadId,a.sensor_profile_id,a.random_seed, ...
            init,plantOverride,a.requested_duration_s,ctx,shadow,variant);
        elapsed=toc(watch);
    end
catch ME
    exception=struct('identifier',string(ME.identifier),'message',string(ME.message), ...
        'report',string(getReport(ME,'extended','hyperlinks','off')));
end
save(fullfile(caseDir,'run.mat'),'r','d','exception','elapsed','declaration','-v7.3');
summary.wall_seconds=elapsed;
if ~isempty(exception) || isempty(r) || isempty(r.logs.truth.t)
    summary.execution_status="FAILED"; summary.analysis_status="NO_TRAJECTORY";
    if ~isempty(exception), summary.exception=exception; end
    writeJson(fullfile(caseDir,'summary.json'),summary); fprintf('CASE_FINISH %s\n',jsonencode(summary)); return;
end
summary.execution_status="COMPLETED";
if isfield(r,'termination') && isfield(r.termination,'logical_reason')
    summary.termination=string(r.termination.logical_reason);
end
try
    assert(logical(r.meta.truth_isolation_wiring_verified),'PFCS:PM1:TruthIsolation','Truth isolation failed.');
    semantic="RL"; if fixedArm, semantic="A"; elseif arm~="RL", semantic="D"; end
    s=unified_analyze(r,d,semantic,elapsed,1,caseDir,[]);
    names=fieldnames(s);
    for j=1:numel(names), summary.(names{j})=s.(names{j}); end
    summary.arm=arm; summary.condition=condition; summary.scene=n; summary.analysis_status="COMPLETED";
catch ME
    summary.analysis_status="FAILED"; summary.analysis_exception=struct('identifier',string(ME.identifier), ...
        'message',string(ME.message),'report',string(getReport(ME,'extended','hyperlinks','off')));
end
if arm~="RL" && ~fixedArm
    % MPC per-tick solve time (controller diagnostic field 8) over enabled ticks, as in C1.
    c=r.logs.controller.values; on=c(:,11)>.5; st=c(on,8);
    summary.mpc_solve=struct('p95_s',prctile(st,95),'max_s',max(st),'ticks',numel(st));
end
try
    z=load(refsFile,'refs'); key=sprintf('%s_s%02d',lower(char(arm)),n);
    summary.wiring=wiring(pm1_meta(r),z.refs.(key),condition,RHO,PAYLOAD);
    summary.wiring.reference_key=string(key);
catch ME
    summary.wiring=struct('passed',false,'exception',string(ME.message));
end
try
    summary.steer_check=steerCheck(r);
catch ME
    summary.steer_check=struct('exception',string(ME.message));
end
summary.passed=summary.analysis_status=="COMPLETED";
writeJson(fullfile(caseDir,'summary.json'),summary);
fprintf('CASE_FINISH %s\n',jsonencode(rmfield(summary,intersect(fieldnames(summary), ...
    {'extra','mhe','scoring','initial','wiring','steer_check','weights','weight_schedule'}))));
end

function [override,loadId,variant,decl]=plantCondition(condition,rho,payload)
% Plant-side condition only; the controllers' nominal configuration is set by their own options.
variant=[];
if condition=="P1"
    override=struct('rhoCalpha',1.1*rho); loadId="empty";
    decl=struct('kind',"rhoCalpha_override",'plant_rho_calpha',1.1*rho,'rho_calpha_plant_over_controller',rho, ...
        'controller_calpha_scale_mpc',1/rho,'payload_kg',0);
else
    nominalPFCS=init_pfcs18_params(); nominalPFCS.plant.Calpha0=1.10*nominalPFCS.plant.Calpha0;
    [~,audit]=fixed_mpc_initial_parameter_snapshot(nominalPFCS);
    assert(strcmp(audit.sha256,'df5c341aa2aaca23dee6fa1ecb2771f631c3331584d0bdcf9ef4e542c50ebc6f'), ...
        'PFCS:PM1:Nominal','The nominal PFCS differs from docs/MISMATCH_PLANTS.md.');
    variant=plant_fixed_parameter_mismatch(nominalPFCS,payload); override=struct(); loadId="variant";
    decl=struct('kind',string(variant.kind),'plant_rho_calpha',1.1,'payload_kg',payload, ...
        'nominal_snapshot_sha256',string(audit.sha256));
end
end

function w=wiring(cur,ref,condition,rho,payload)
% Plant record changed as declared; controller nominal equal to the C1 K0 record of the same arm and scene.
P=cur.plant; R=ref.plant; same=numel(P.calpha0_n_per_rad)==numel(R.calpha0_n_per_rad);
if condition=="P1"
    w.plant_calpha_ratio_error=max(abs(P.calpha0_n_per_rad./R.calpha0_n_per_rad-rho));
    w.plant_payload_difference_kg=abs(P.payload_kg-R.payload_kg);
    w.plant_mass_difference_kg=abs(P.mass_kg-R.mass_kg);
    w.plant_ok=same && w.plant_calpha_ratio_error<=1e-12 && w.plant_payload_difference_kg==0 && ...
        w.plant_mass_difference_kg==0;
else
    w.plant_payload_error_kg=abs(P.payload_kg-payload);
    w.plant_added_mass_error_kg=abs(P.mass_kg-R.mass_kg-payload);
    w.plant_calpha_relative_error=max(abs(P.calpha0_n_per_rad./R.calpha0_n_per_rad-1));
    w.plant_ok=same && w.plant_payload_error_kg<=1e-9 && w.plant_added_mass_error_kg<=1e-6 && ...
        w.plant_calpha_relative_error<=1e-12;
end
w.plant_now=P; w.plant_reference=R;
names=union(fieldnames(cur.nominal),fieldnames(ref.nominal));
w.nominal_fields=string(names(:)).'; w.nominal_max_relative_error=0; missing=strings(1,0);
for k=1:numel(names)
    f=names{k};
    if ~isfield(cur.nominal,f) || ~isfield(ref.nominal,f) || ~isequal(size(cur.nominal.(f)),size(ref.nominal.(f)))
        missing(end+1)=string(f); continue %#ok<AGROW>
    end
    e=abs(cur.nominal.(f)-ref.nominal.(f))./max(abs(ref.nominal.(f)),1);
    w.nominal_max_relative_error=max([w.nominal_max_relative_error e(:).']);
end
w.nominal_missing=missing;
w.nominal_ok=isempty(missing) && w.nominal_max_relative_error<=1e-9;
w.snapshot_sha_equal_report_only=isfield(cur.report,'initial_parameter_snapshot_sha256') && ...
    isfield(ref.report,'initial_parameter_snapshot_sha256') && ...
    cur.report.initial_parameter_snapshot_sha256==ref.report.initial_parameter_snapshot_sha256;
w.passed=w.plant_ok && w.nominal_ok;
end

function s=steerCheck(r)
% I1 method: logged steering-rate difference quotient against the Plant steering equation (rate limit included).
P=init_pfcs18_params(); p=P.plant;
[t,iu]=unique(r.logs.truth.t,'last'); v=r.logs.truth.values(iu,:);
d=v(:,7); dd=v(:,8); zh=v(:,34); dt=diff(t); a=@(x)(x(1:end-1)+x(2:end))/2;
acc=p.steerWn^2*(a(zh)-a(d))-2*p.steerZeta*p.steerWn*a(dd); ad=a(dd); tol=p.projectionTolerance;
acc(ad>=p.deltaRateMax-tol & acc>0)=0; acc(ad<=-p.deltaRateMax+tol & acc<0)=0;
res=rad2deg(diff(dd)./max(dt,eps)-acc); res(dt<=0)=0;
big=abs(res)>50; st=find(big & ~[false; big(1:end-1)]); en=find(big & ~[big(2:end); false]);
nSub=0; nInst=0; worstDip=0; worstRes=0; ex=struct([]);
for j=1:numel(st)
    t0=t(st(j)); t1=t(en(j)+1); dur=t1-t0; peakRes=max(abs(res(st(j):en(j))));
    if dur<0.005, nInst=nInst+1; continue; end
    nSub=nSub+1;
    before=t>=t0-0.1 & t<=t0; after=t>=t0 & t<=t1+0.3;
    rb=rad2deg(max(abs(dd(before)))); sgn=sign(dd(find(before,1,'last')));
    ra=rad2deg(min(sgn*dd(after)));
    dip=rb-ra; worstDip=max(worstDip,dip); worstRes=max(worstRes,peakRes);
    ex=[ex struct('t_start_s',t0,'t_end_s',t1,'duration_s',dur,'resid_max_degps2',peakRes, ...
        'rate_before_degps',rb,'rate_min_after_degps',ra,'rate_dip_degps',dip)]; %#ok<AGROW>
end
s=struct('substantive_excursions',nSub,'instant_points',nInst,'resid_max_degps2',max([0; abs(res)]), ...
    'worst_dip_degps',worstDip,'worst_substantive_resid_degps2',worstRes,'samples',numel(t),'excursions',ex);
end

function writeJson(file,value)
assert(~isfile(file),'PFCS:PM1:Overwrite','Refusing to overwrite %s.',file);
fid=fopen(file,'w'); assert(fid>=0,'Unable to create %s',file);
clean=onCleanup(@()fclose(fid)); fprintf(fid,'%s\n',jsonencode(value,PrettyPrint=true));
end

function value=utcNow()
value=string(datetime('now','TimeZone','UTC','Format',"yyyy-MM-dd'T'HH:mm:ss.SSS'Z'"));
end

function resetHarness()
try
    fixed_mpc_scenario_runner("reset");
catch
end
try
    bdclose('all');
catch
end
end
