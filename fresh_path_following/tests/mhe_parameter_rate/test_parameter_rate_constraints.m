function report=test_parameter_rate_constraints(root,out)
% Non-optimizing checks. This is not a vehicle simulation or solver trial.
root=char(root); out=char(out); dest=fullfile(out,'preflight');
if ~isfolder(dest),mkdir(dest);end
assert(~isfile(fullfile(dest,'summary.json')),'Preflight cannot be repeated.');
addpath(root,fullfile(root,'src'));
report=struct('passed',false,'optimization_calls',0,'vehicle_trajectories',0, ...
    'checks',strings(0,1),'failure',"");
try
    p=init_pfcs18_params(); nom=anmpc_nominal_model(p);
    ac=anmpc_config(); sc=sensor_config("SENS-IDEAL-SYNC");
    cfg=mhe_joint_config(nom,ac,sc);
    assert(cfg.Tsync==.2 && isempty(cfg.runtime.parameterRateLimitPerS));
    old=cfg; old.runtime=rmfield(old.runtime,'parameterRateLimitPerS');
    [lo,hi]=mhe_joint_parameter_bounds(old,NaN,NaN);
    [lo2,hi2]=mhe_joint_parameter_bounds(cfg,NaN,NaN);
    assert(isequal(lo,lo2,cfg.runtime.parameterLower) && ...
        isequal(hi,hi2,cfg.runtime.parameterUpper)); mark('default_and_missing_field_unchanged');
    cfg.runtime.parameterRateLimitPerS=[.3;.6;.5;.3]; dt=.2;
    [lo,hi]=mhe_joint_parameter_bounds(cfg,zeros(4,1),dt);
    close(lo,-[.06;.12;.10;.06]); close(hi,[.06;.12;.10;.06]);
    mark('first_update_from_nominal');
    rho=[-.99;.79;-.98;.78];
    [lo,hi]=mhe_joint_parameter_bounds(cfg,rho,dt);
    close(lo,[-1;.67;-1;.72]); close(hi,[-.93;.8;-.88;.8]);
    mark('signed_empirical_intersection');
    zero=cfg; zero.runtime.parameterRateLimitPerS=zeros(4,1);
    [lo,hi]=mhe_joint_parameter_bounds(zero,rho,dt);
    close(lo,rho);close(hi,rho);mark('zero_rate_holds_parameters');
    [lo,hi]=mhe_joint_parameter_bounds(cfg,zeros(4,1),.1);
    close(hi,[.03;.06;.05;.03]);close(lo,-hi);mark('elapsed_time_scaling');
    for bad={[-1;1;1;1],[NaN;1;1;1],[Inf;1;1;1],ones(3,1),ones(4,1)*1i}
        b=cfg;b.runtime.parameterRateLimitPerS=bad{1};
        rejects(@()mhe_joint_parameter_bounds(b,zeros(4,1),dt));
    end
    for bad={0,-.2,NaN,Inf,[.2 .2]}
        rejects(@()mhe_joint_parameter_bounds(cfg,zeros(4,1),bad{1}));
    end
    rejects(@()mhe_joint_parameter_bounds(cfg,[NaN;0;0;0],dt));
    rejects(@()mhe_joint_parameter_bounds(cfg,[.9;0;0;0],dt));
    mark('invalid_rate_time_anchor_rejected');
    % Bounds must not alter the objective, gradients, or arrival recursion.
    cfg.arrivalPenaltyMode="state_marginal";
    prior=mhe_joint_arrival("init",cfg); Y=zeros(4,2); U=[0;2;0];
    z=zeros(10,1); problem=struct('Y',Y,'U',U,'prior',prior,'cfg',cfg);
    before=mhe_joint_solve('evaluate',problem,z,[],[]);
    bounded=cfg;
    [bounded.runtime.parameterLower,bounded.runtime.parameterUpper]= ...
        mhe_joint_parameter_bounds(cfg,zeros(4,1),dt);
    problem.cfg=bounded;
    after=mhe_joint_solve('evaluate',problem,z,[],[]);
    assert(isequaln(before,after));
    assert(isequaln(mhe_joint_arrival('shift',cfg,prior,Y(:,1),U), ...
        mhe_joint_arrival('shift',bounded,prior,Y(:,1),U)));
    mark('objective_gradient_and_arrival_unchanged');
    theta=cfg.theta0+abs(cfg.theta0).*[.06;.12;.10;.06];
    close((theta-cfg.theta0)./abs(cfg.theta0),[.06;.12;.10;.06]);
    mark('physical_parameter_normalization');
    % A test-only solver double exercises the actual runtime state machine.
    % It records solve bounds and returns predetermined usable/unusable flags.
    doubleDir=fullfile(root,'tests','mhe_parameter_rate','test_doubles');
    savedPath=path; restore=onCleanup(@()restoreSolver(savedPath));
    addpath(doubleDir,'-begin'); clear mhe_joint_solve
    assert(strcmp(which('mhe_joint_solve'),fullfile(doubleDir,'mhe_joint_solve.m')));
    global MHE_RATE_TEST_CAPTURE
    MHE_RATE_TEST_CAPTURE=struct('calls',{{}},'usable',[true false false true]);
    m=mhe_joint_runtime('init',cfg); initialPrior=m.prior;
    pathDef=reference_path_library('s_bend',struct('radius',5.2,'arcAngle',pi/2, ...
        'leadIn',20,'insert',10,'leadOut',20)); rc=reference_config();
    estimates=zeros(15,5);
    for j=1:5
        t=(j-1)*.2; sync=[1;2+2*t;.4;0;2;0;0;0;zeros(4,1)];
        batch=oneBatch(sc,t);
        [m,estimates(:,j)]=mhe_joint_runtime('step',cfg,m,t,sync,batch,pathDef,rc,sc);
        if j==1,assert(isempty(MHE_RATE_TEST_CAPTURE.calls));end
        if j==2,firstRho=m.rho;end
        if j==3 || j==4,close(m.rho,firstRho);end
    end
    calls=MHE_RATE_TEST_CAPTURE.calls; assert(numel(calls)==4);
    close(calls{1}.cfg.runtime.parameterUpper,[.06;.12;.10;.06]);
    for k=2:4
        close(calls{k}.cfg.runtime.parameterUpper,2*[.06;.12;.10;.06]);
        close(calls{k}.cfg.runtime.parameterLower,zeros(4,1));
        assert(isequaln(calls{k}.prior,initialPrior));
    end
    close(m.rho,2*[.06;.12;.10;.06]);
    assert(isequal(estimates(2,:),[0 1 0 0 1]));
    mark('runtime_first_update_failed_holds_and_no_accumulation');
    packed=mhe_joint_runtime('pack',cfg,m);
    assert(isequaln(mhe_joint_runtime('unpack',cfg,packed),m));
    mark('persistent_state_schema_unchanged');
    % Missing-field legacy config and explicit disabled config have identical
    % runtime values and diagnostics under the same deterministic returns.
    legacy=cfg;legacy.runtime=rmfield(legacy.runtime,'parameterRateLimitPerS');
    disabled=cfg;disabled.runtime.parameterRateLimitPerS=[];
    a=runtimePair(legacy,sc,pathDef,rc); b=runtimePair(disabled,sc,pathDef,rc);
    assert(isequaln(a,b));mark('disabled_runtime_matches_missing_field');
    clear restore
    assert(strcmp(which('mhe_joint_solve'),fullfile(root,'src','mhe_joint_solve.m')));
    clear global MHE_RATE_TEST_CAPTURE
    report.passed=true;
catch ME
    report.failure=string(ME.identifier)+": "+string(ME.message);
    report.stack=ME.stack;
end
fid=fopen(fullfile(dest,'summary.json'),'w');assert(fid>=0);
fprintf(fid,'%s\n',jsonencode(report,PrettyPrint=true));fclose(fid);
assert(report.passed,'PFCS:ParameterRate:Preflight','%s',report.failure);
    function mark(name),report.checks(end+1,1)=string(name);end
end

function close(a,b)
assert(isequal(size(a),size(b)) && max(abs(a(:)-b(:)))<1e-12,'Numerical check failed.');
end
function rejects(f)
caught=false;try,f();catch,caught=true;end
assert(caught,'Invalid argument was accepted.');
end
function restoreSolver(savedPath)
path(savedPath);clear mhe_joint_solve
end
function value=runtimePair(cfg,sc,pathDef,rc)
global MHE_RATE_TEST_CAPTURE
MHE_RATE_TEST_CAPTURE=struct('calls',{{}},'usable',true);
m=mhe_joint_runtime('init',cfg);
for j=1:2
    t=(j-1)*.2;sync=[1;2+2*t;.4;0;2;0;0;0;zeros(4,1)];
    [m,e,d]=mhe_joint_runtime('step',cfg,m,t,sync,oneBatch(sc,t),pathDef,rc,sc);
end
value=struct('memory',m,'estimate',e,'diagnostic',d);
end
function row=oneBatch(sc,t)
s=sensor_mhe_batch_schema(sc);row=nan(s.width,1);
row(1:5)=[s.schema_code;t-sc.Tsync;t;0;4];
for c=1:4
    ch=s.channels(c);raw=sc.channels(c);
    row([ch.rateIndex,ch.delayIndex,ch.ageMaxIndex,ch.maxSlotsIndex,ch.countIndex])= ...
        [raw.rate;raw.delay;raw.ageMax;ch.maxSlots;1];
    slot=ch.slotIndices{1};
    row([slot.sampleIdIndex,slot.tSampleIndex,slot.tAvailIndex,slot.valueIndices])= ...
        [round(t*raw.rate)+1;t;t;zeros(raw.dim,1)];
end
end
