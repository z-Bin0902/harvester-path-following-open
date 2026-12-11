function summary=h1_case(root,c1,caseDir,name,solver,maxStep)
%H1_CASE One reserved, non-retriable rerun of a C1 case for docs/PLANT_SOLVER_H1_PROTOCOL.md.
% C1 declaration of `name`; solver "" keeps the harness default, otherwise shadow.plant_solver overrides the
% solver and MaxStep of this simulation only. Reports the steering-equation residual of the Plant record (Analysis
% only), compares with the C1 record, and runs the C1 analysis (semantic D for MHE arms, A for fixed arms).
root=char(root); c1=char(c1); caseDir=char(caseDir); name=char(name); solver=string(solver);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','mpc_confirm_c1'));
assert(strcmp(which('fixed_mpc_scenario_runner'),fullfile(root,'src','fixed_mpc_scenario_runner.m')));
rec=fullfile(c1,'matrix',name); fixedArm=startsWith(name,'f_');
if ~isfolder(caseDir), mkdir(caseDir); end
startedFile=fullfile(caseDir,'matlab_started.json');
assert(~isfile(startedFile),'PFCS:H1:RepeatedAttempt','This run already started; retries are forbidden.');
writeJson(startedFile,struct('case',name,'solver',solver,'max_step_s',maxStep,'started_utc',utcNow(),'retry_allowed',false));
summary=struct('case',name,'solver',solver,'max_step_s',maxStep,'execution_status',"NOT_STARTED", ...
    'analysis_status',"NOT_STARTED",'passed',false,'conclusion_allowed',false);
r=[]; d=[]; exception=[]; elapsed=NaN; cleanup=onCleanup(@resetHarness); %#ok<NASGU>
try
    z=load(fullfile(rec,'predeclared.mat'),'declaration'); dec=z.declaration;
    n=str2double(regexp(name,'(?<=_s)\d+$','match','once'));
    C=c1_scenes(root); d=C.scenes{n}; a=d.row;
    assert(isequaln(a,dec.scene_row),'PFCS:H1:Scene','Scene %d differs from the C1 declaration.',n);
    shadow=dec.shadow;
    assert(~isfield(shadow,'plant_solver'),'PFCS:H1:Declaration','C1 declared no solver override.');
    if strlength(solver)>0, shadow.plant_solver=struct('solver',solver,'max_step_s',maxStep); end
    watch=tic; fixed_mpc_scenario_runner('reset');
    r=fixed_mpc_scenario_runner(d.path,a.speed_mps,"empty",a.sensor_profile_id,a.random_seed, ...
        dec.initial_errors,struct('rhoCalpha',1.1),a.requested_duration_s,dec.run_context,shadow,[]);
    elapsed=toc(watch);
catch ME
    exception=struct('identifier',string(ME.identifier),'message',string(ME.message), ...
        'report',string(getReport(ME,'extended','hyperlinks','off')));
end
save(fullfile(caseDir,'run.mat'),'r','d','exception','elapsed','-v7.3');
summary.wall_seconds=elapsed;
if ~isempty(exception) || isempty(r) || isempty(r.logs.truth.t)
    summary.execution_status="FAILED"; summary.analysis_status="NO_TRAJECTORY";
    if ~isempty(exception), summary.exception=exception; end
    writeJson(fullfile(caseDir,'summary.json'),summary); fprintf('CASE_FINISH %s\n',jsonencode(summary)); return;
end
summary.execution_status="COMPLETED";
summary.harness=r.meta.harness;
summary.steering=steeringResidual(root,r);
z=load(fullfile(rec,'run.mat'),'r'); o=z.r;
if fixedArm
    pairs={'truth',o.logs.truth.values,r.logs.truth.values;'applied',o.logs.applied.values,r.logs.applied.values; ...
        'controller_ey',o.logs.controller.values(:,1),r.logs.controller.values(:,1)};
else
    keep=setdiff(1:30,[8 14 15 16 19 20 21 24]);
    pairs={'truth',o.logs.truth.values,r.logs.truth.values; ...
        'controller',o.logs.controller.values(:,keep),r.logs.controller.values(:,keep); ...
        'applied',o.logs.applied.values,r.logs.applied.values; ...
        'mhe_estimate',o.logs.mhe.estimate.values,r.logs.mhe.estimate.values; ...
        'actuator',o.logs.mhe.actuator.values,r.logs.mhe.actuator.values};
    c=r.logs.controller.values; summary.retry_ticks=sum(c(:,7)<=0 & c(:,30)==0);
end
cmp=struct(); same=true;
for k=1:size(pairs,1), dmax=maxDiff(pairs{k,2},pairs{k,3}); cmp.([pairs{k,1} '_max_abs_difference'])=dmax; same=same && dmax<=1e-9; end
cmp.identical_to_c1=same; summary.comparison=cmp;
try
    assert(logical(r.meta.truth_isolation_wiring_verified),'PFCS:H1:TruthIsolation','Truth isolation failed.');
    semantic="D"; if fixedArm, semantic="A"; end
    s=unified_analyze(r,d,semantic,elapsed,1,caseDir,[]);
    names=fieldnames(s);
    for j=1:numel(names), summary.(names{j})=s.(names{j}); end
    summary.analysis_status="COMPLETED";
catch ME
    summary.analysis_status="FAILED"; summary.analysis_exception=struct('identifier',string(ME.identifier), ...
        'message',string(ME.message),'report',string(getReport(ME,'extended','hyperlinks','off')));
end
if ~fixedArm
    c=r.logs.controller.values; on=c(:,11)>.5; st=c(on,8);
    summary.mpc_solve=struct('p95_s',prctile(st,95),'max_s',max(st),'ticks',numel(st));
end
summary.case=name; summary.solver=solver; summary.max_step_s=maxStep;
if strlength(solver)==0
    summary.passed=same && summary.analysis_status=="COMPLETED";
else
    summary.passed=summary.analysis_status=="COMPLETED";
end
writeJson(fullfile(caseDir,'summary.json'),summary);
fprintf('CASE_FINISH %s\n',jsonencode(rmfield(summary,intersect(fieldnames(summary),{'extra','mhe','scoring','harness'}))));
end

function s=steeringResidual(root,r)
% Difference quotient of the logged steering rate against the Plant steering equation (as in G1).
P=init_pfcs18_params(); p=P.plant;
[t,iu]=unique(r.logs.truth.t,'last'); v=r.logs.truth.values(iu,:);
d=v(:,7); dd=v(:,8); zh=v(:,34); dt=diff(t); a=@(x)(x(1:end-1)+x(2:end))/2;
ok=dt>0; acc=p.steerWn^2*(a(zh)-a(d))-2*p.steerZeta*p.steerWn*a(dd);
tol=p.projectionTolerance; ad=a(dd);
acc(ad>=p.deltaRateMax-tol & acc>0)=0; acc(ad<=-p.deltaRateMax+tol & acc<0)=0;
res=rad2deg((dd(2:end)-dd(1:end-1))./max(dt,eps)-acc); res(~ok)=0;
mid=a(t); big=abs(res)>50;
starts=find(big & ~[false; big(1:end-1)]);
w=t>=47.0 & t<=48.0;
[mx,im]=max(abs(res));
s=struct('excursions_over_50_degps2',numel(starts),'excursion_start_times_s',mid(starts).', ...
    'resid_max_degps2',mx,'resid_max_at_s',mid(im),'rate_min_47_48_degps',rad2deg(min(dd(w))), ...
    'rate_min_47_48_at_s',pickMin(t(w),dd(w)),'samples',numel(t),'step_median_s',median(dt(ok)));
end

function v=pickMin(t,x)
[~,i]=min(x); v=t(i);
end

function d=maxDiff(a,b)
if ~isequal(size(a),size(b)), d=Inf; return; end
e=abs(a-b); e(a==b | (isnan(a)&isnan(b)))=0;
if any(isnan(e(:))), d=Inf; elseif isempty(e), d=0; else, d=max(e(:)); end
end

function writeJson(file,value)
assert(~isfile(file),'PFCS:H1:Overwrite','Refusing to overwrite %s.',file);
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
end
