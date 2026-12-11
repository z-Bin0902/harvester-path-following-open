function varargout = mhe_joint_runtime(action,cfg,varargin)
%MHE_JOINT_RUNTIME Causal joint MHE state machine; no Plant/Truth arguments.
switch string(action)
    case "init"
        m.count=0; m.lastTime=-1; m.ref=zeros(4,1);
        m.prior=mhe_joint_arrival("init",cfg);
        m.Y=zeros(4,cfg.Ne+1); m.U=zeros(inputRows(cfg),cfg.Ne+1);
        m.X=zeros(4,cfg.Ne+1); m.W=zeros(2,cfg.Ne);
        m.rho=zeros(4,1); m.ids=zeros(4,1);
        if actuatorEnabled(cfg), m.act=mhe_actuator_identify("init",cfg.actuatorIdentification); end
        varargout={m};
    case "pack"
        m=varargin{1};
        varargout={[m.count;m.lastTime;m.ref;m.prior.mean; ...
            m.prior.covariance(:);m.prior.measurementsAbsorbed; ...
            m.Y(:);m.U(:);m.X(:);m.W(:);m.rho;m.ids]};
        if actuatorEnabled(cfg)
            varargout={[varargout{1};mhe_actuator_identify("pack",cfg.actuatorIdentification,m.act)]};
        end
    case "unpack"
        v=varargin{1}; p=0;
        m.count=take(1,1); m.lastTime=take(1,1); m.ref=take(4,1);
        m.prior.mean=take(8,1); m.prior.covariance=take(8,8);
        m.prior.measurementsAbsorbed=take(1,1);
        m.Y=take(4,cfg.Ne+1); m.U=take(inputRows(cfg),cfg.Ne+1);
        m.X=take(4,cfg.Ne+1); m.W=take(2,cfg.Ne);
        m.rho=take(4,1); m.ids=take(4,1);
        if actuatorEnabled(cfg)
            m.act=mhe_actuator_identify("unpack",cfg.actuatorIdentification,v(p+1:end));
        end
        varargout={m};
    case "step"
        % Legacy callers request three outputs; the opt-in actuator
        % estimate is the fourth (cfg.actuatorIdentification only).
        [varargout{1:max(nargout,3)}]=step(cfg,varargin{:});
    otherwise
        error('PFCS:JointMHE:RuntimeAction','Unknown runtime action.');
end
    function a=take(n,k)
        a=reshape(v(p+(1:n*k)),n,k); p=p+n*k;
    end
end

function n=inputRows(cfg)
% Legacy windows store [delta;vx;kappaRef]. The opt-in path-station
% curvature also stores the measured reference station sStar.
n=3+double(mhe_joint_curvature_mode(cfg));
end

function tf=actuatorEnabled(cfg)
tf=isfield(cfg,'actuatorIdentification');
end

function [m,estimate,diagnostic,actuator]=step(cfg,m,t,sync,batch,path,refCfg,scfg,uPrev)
schema=mhe_joint_output_schema();
estimate=zeros(schema.estimateWidth,1); estimate(1)=schema.schema_code;
estimate(7:10)=cfg.theta0+abs(cfg.theta0).*m.rho; estimate(11)=4;
diagnostic=zeros(schema.diagnosticWidth,1); diagnostic(1)=schema.schema_code;
diagnostic(3)=t;
if t<=m.lastTime+1e-10
    error('PFCS:JointMHE:RepeatedTick','Only committed consecutive ticks may be consumed.');
end
[streams,meta]=sensor_mhe_batch_decode(batch,scfg);
if abs(meta.tTick-t)>1e-9
    error('PFCS:JointMHE:FutureData','Batch time differs from current tick.');
end
for c=1:4
    if numel(streams(c).sampleId)~=1 || ...
            streams(c).sampleId<=m.ids(c) || ...
            abs(streams(c).tSample-t)>1e-9
        error('PFCS:JointMHE:FreshData','Joint profile requires one fresh event per channel and tick.');
    end
    m.ids(c)=streams(c).sampleId;
end
% Opt-in actuator identification: uPrev is the command applied over the
% interval that ended at this tick; sync(8) is the measured steering angle.
actuator=[];
if actuatorEnabled(cfg)
    if sync(1)>.5
        [m.act,actuator]=mhe_actuator_identify("step",cfg.actuatorIdentification,m.act,uPrev,sync(8));
    else
        actuator=mhe_actuator_identify("estimate",cfg.actuatorIdentification,m.act);
    end
end
previousTickTime=m.lastTime;
m.lastTime=t;
diagnostic(19)=meta.totalCount;
if sync(1)<.5
    return
end
refState=[];
if m.ref(1)>.5
    refState=struct('initialized',true,'sPrev',m.ref(2), ...
        'suspectCount',m.ref(3),'latchedInvalid',m.ref(4)>.5);
end
[ref,rs]=reference_error(path,sync(2:4),sync(5),refState,refCfg);
m.ref=[double(rs.initialized);rs.sPrev;rs.suspectCount;double(rs.latchedInvalid)];
y=[ref.ey;ref.ePsi;sync(6)+cfg.velocityLever*sync(7);sync(7)];
u=[sync(8);sync(5);ref.kappaRef];
curvatureMode=mhe_joint_curvature_mode(cfg);
if curvatureMode
    u=[u;ref.sStar];
    cfg.curvaturePath=path; % known reference path; used for stage curvature only
end
estimate(3:6)=y; estimate(12:15)=[ref.sStar;ref.kappaRef;ref.refValid;sync(5)];
diagnostic(22)=ref.refValid;
if ~ref.refValid
    return
end
shifted=m.count==cfg.Ne+1;
if shifted
    m.prior=mhe_joint_arrival("shift",cfg,m.prior,m.Y(:,1),mhe_joint_interval_input(m.U,1,cfg));
    m.Y(:,1:end-1)=m.Y(:,2:end); m.U(:,1:end-1)=m.U(:,2:end);
    m.count=m.count-1;
end
m.count=m.count+1; K=m.count; N=K-1;
m.Y(:,K)=y; m.U(:,K)=u;
diagnostic(4:5)=[N;4*K]; diagnostic(17)=m.prior.measurementsAbsorbed;
diagnostic(18)=norm(m.prior.covariance(1:4,5:8),'fro');
diagnostic(23:86)=m.prior.covariance(:);
if N<1
    return
end
if shifted
    seed=[m.X(:,2);m.rho;reshape([m.W(:,2:end),zeros(2,1)],[],1)];
else
    seed=[m.Y(:,1);m.rho;reshape(m.W(:,1:N),[],1)];
end
inputCount=N;
if isfield(cfg,'inputReconstruction') && string(cfg.inputReconstruction)=="linear_measured", inputCount=K; end
if curvatureMode, inputCount=K; end
% Anchor the optimization box to the last actually published/held rho.
% Every consumed tick advances lastTime, including an unusable solve, so a
% failure does not accumulate a larger change allowance at the next tick.
solveCfg=cfg;
[solveCfg.runtime.parameterLower,solveCfg.runtime.parameterUpper]= ...
    mhe_joint_parameter_bounds(cfg,m.rho,t-previousTickTime);
out=mhe_joint_solve(m.Y(:,1:K),m.U(:,1:inputCount),m.prior,solveCfg,seed);
diagnostic(2)=double(out.usable);
diagnostic(6:16)=[out.exitflag;out.solveTimeMs; ...
    double(out.solveTimeMs>cfg.runtime.deadlineMs);out.cost;out.costParts; ...
    out.optimality;out.iterations;out.functionCount;out.violation];
diagnostic(20:21)=out.w(:,end);
W=zeros(2,cfg.Ne); W(:,1:N)=out.w;
X=zeros(4,cfg.Ne+1); X(:,1:K)=out.X;
diagnostic(87:106)=W(:); diagnostic(107:150)=X(:);
if out.usable
    m.rho=out.rho; m.X=X; m.W=W;
    estimate(2)=1; estimate(7:10)=out.theta;
    % Opt-in diagnostic arm: publishedState="measurement" keeps the measured
    % xi (already in estimate(3:6)) so the MPC receives MHE parameters with
    % the measured state. The estimated window trajectory stays in diagnostic.
    if ~(isfield(cfg,'publishedState') && string(cfg.publishedState)=="measurement")
        estimate(3:6)=out.x;
    end
end
end
