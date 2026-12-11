function e1_precheck(root,c1,d2,out)
%E1_PRECHECK Steps 1 and 2 of docs/MHE_MPC_FIX_E1_PROTOCOL.md, run before the src edit.
% Step 1: the D2 QP snapshots of mp5h_k3_s16 whose hard solve was not accepted are re-solved as recorded and
% with the interval-average rate slack opened (ub(Nc+2)=inf, warm start recomputed by anmpc_warm_start for the
% opened bounds, same solver options). Step 2: every other C1 MHE run (mp5h, mpg) must show fallbackCode 0,
% fault 0 and iteration-limit flag 0 on every controller tick, so the retry can never fire there.
root=char(root); c1=char(c1); d2=char(d2); out=char(out);
addpath(fullfile(root,'src'));
if ~isfolder(out), mkdir(out); end
res=struct('conclusion_allowed',false);

% Step 1: offline gate on the D2 failure snapshots.
z=load(fullfile(d2,'run_on','snapshots.mat'),'snapshots'); S=z.snapshots;
acfg=anmpc_config(); maxIt=acfg.solverMaxIterations;
bad=find(cellfun(@(s)~s.qp.success,S));
rows=struct([]);
for m=1:numel(bad)
    s=S{bad(m)}; q=s.qp; Nc=numel(q.rateBound);
    [~,~,eh,oh]=quadprog(q.H,q.f,q.Aineq,q.bineq,[],[],q.lb,q.ub,q.initialGuess,s.solverOptions);
    ubS=q.ub; ubS(Nc+2)=inf;
    g=anmpc_warm_start(q.initialGuessRaw,q.lastU,q.Aineq,q.bineq,q.lb,ubS,q.rateBound,Nc);
    [zs,~,es,os]=quadprog(q.H,q.f,q.Aineq,q.bineq,[],[],q.lb,ubS,g,s.solverOptions);
    ok=es==1 && os.iterations<maxIt && ~isempty(zs) && all(isfinite(zs));
    r=struct('t_s',s.time,'recorded_exitflag',q.exitflag,'recorded_raw_exitflag',q.rawExitflag, ...
        'recorded_iterations',q.iterations,'hard_resolve_exitflag',eh,'hard_resolve_iterations',oh.iterations, ...
        'hard_reproduced',eh==q.rawExitflag && oh.iterations==q.iterations, ...
        'soft_exitflag',es,'soft_iterations',os.iterations,'soft_accepted',ok, ...
        'rate_slack_degps',NaN,'u0_deg',NaN,'hard_row_max_violation',NaN);
    if ok
        r.rate_slack_degps=rad2deg(zs(Nc+2)); r.u0_deg=rad2deg(zs(1));
        % Increment rows (1..2Nc) and command bounds stay hard in the retry.
        r.hard_row_max_violation=max([0; q.Aineq(1:2*Nc,:)*zs-q.bineq(1:2*Nc); ...
            q.lb(1:Nc)-zs(1:Nc); zs(1:Nc)-q.ub(1:Nc)]);
    end
    rows=[rows r]; %#ok<AGROW>
end
res.offline=struct('failure_snapshots',numel(bad),'ticks',rows, ...
    'passed',numel(bad)==4 && all([rows.hard_reproduced]) && all([rows.soft_accepted]));
fprintf('OFFLINE failures=%d passed=%d\n',numel(bad),res.offline.passed);

% Step 2: the other 139 C1 MHE runs never had a rejected QP.
D=[dir(fullfile(c1,'matrix','mp5h_*')); dir(fullfile(c1,'matrix','mpg_*'))];
names=setdiff(string({D.name}),"mp5h_k3_s16");
runs=struct([]);
for k=1:numel(names)
    z=load(fullfile(c1,'matrix',names(k),'run.mat'),'r'); c=z.r.logs.controller.values;
    on=c(:,11)>.5;
    runs=[runs struct('name',names(k),'ticks',size(c,1), ...
        'fallback_ticks',sum(c(:,30)~=0 | ~isfinite(c(:,30))),'fault_ticks',sum(c(:,10)~=0), ...
        'iteration_limit_ticks',sum(c(:,29)~=0),'enabled_exitflag_not_one',sum(on & c(:,7)~=1), ...
        'max_qp_iterations',max(c(on,22)))]; %#ok<AGROW>
end
clean=[runs.fallback_ticks]==0 & [runs.fault_ticks]==0 & [runs.iteration_limit_ticks]==0;
res.c1_other_runs=struct('runs',numel(runs),'clean',sum(clean),'not_clean',{cellstr(names(~clean))}, ...
    'enabled_exitflag_not_one_total',sum([runs.enabled_exitflag_not_one]), ...
    'max_qp_iterations',max([runs.max_qp_iterations]),'passed',numel(runs)==139 && all(clean));
fprintf('C1 runs=%d clean=%d passed=%d\n',numel(runs),sum(clean),res.c1_other_runs.passed);
writetable(struct2table(runs),fullfile(out,'c1_other_runs.csv'));
res.passed=res.offline.passed && res.c1_other_runs.passed;
assert(~isfile(fullfile(out,'precheck.json')),'PFCS:E1:Overwrite','precheck.json exists.'); fid=fopen(fullfile(out,'precheck.json'),'w');
fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);
fprintf('PRECHECK_FINISH passed=%d\n',res.passed);
end
