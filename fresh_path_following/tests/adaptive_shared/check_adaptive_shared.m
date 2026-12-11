function summary=check_adaptive_shared()
root=setup_adaptive_shared();
road=track_route(16011,2);path=struct('samples',road.samples,'spacing',road.spacing);
base=adaptive_shared.LowPriorBaseline("wheeled");
c=base.mhe;c.substeps=10;c.inputReconstruction="linear_measured";
Y=repmat([.04;.01;0;0],1,11);U=[linspace(0,.05,11);2*ones(1,11);zeros(1,11)];
prior=base.prior;z=[Y(:,1);zeros(24,1)];p=struct('Y',Y,'U',U,'prior',prior,'cfg',c);
box=[c.stateLower c.stateUpper;c.runtime.parameterLower c.runtime.parameterUpper;repmat([-c.processBound c.processBound],10,1)];
W=chol(prior.covariance,'lower')\eye(8);K=zeros(80,10);
[~,X,~,J,r]=mhe_fast_solve(Y,U(1:2,:),K,prior.mean,W,z,base.physical,box,0);
v=mhe_joint_solve("evaluate",p,z,[],[]);
summary.modelDifference=max(abs(X-v.X),[],'all');summary.jacobianDifference=max(abs(J-v.jacobian),[],'all');
assert(summary.modelDifference<1e-12&&summary.jacobianDifference<1e-9&&norm(r-v.residual,inf)<1e-9);
[zn,~,ss]=mhe_fast_solve(Y,U(1:2,:),K,prior.mean,W,z,base.physical,box,6);
ref=mhe_joint_solve(Y,U,prior,c,z);summary.originalSQPObjective=ref.cost;summary.nativeObjective=ss(1);
summary.optimizerParameterDifference=norm(zn-ref.z,inf);
assert(ss(1)<=1.001*ref.cost+1e-9&&ss(3)<=1e-6);
for kind=["dualtrack","wheeled"]
    cz=adaptive_shared.SharedHarvesterController(kind,43193,"zero");co=adaptive_shared.SharedHarvesterController(kind,43193,"one");
    independent=adaptive_shared.LowPriorBaseline(kind);
    truthFree=adaptive_shared.SharedHarvesterController(kind,43193,"dynamic");
    reference=ValueTrack("critic",43193,path,struct('gain',1,'margin',0));reference.exploration=false;
    referenceNew=adaptive_shared.ShadowValueRL(kind,43193,path);pastRL=0;
    legacyProbe=ValueTrack("critic",43193,path,struct('gain',1,'margin',0));
    if kind=="wheeled",sq=adaptive_shared.LowPriorBaseline(kind);sq.matlabReference=true;end
    pastSQ=0;archivedDiff=[];passiveDiff=[];probeDiff=[];
    past=0;n=65;diff0=zeros(n,1);diff1=diff0;total=diff0;solve=diff0;
    scale=co.limits.command_max_rad/1.05;if kind=="wheeled",scale=-scale;end
    for j=1:n
        t=(j-1)*.2;nav=[.5+2*t;.12*sin(.35*t);.01*cos(.3*t);2;.02*cos(.35*t);.015*sin(.4*t);2-.08*sin(t);2+.08*sin(t)];
        [u,info]=cz.step(nav,path,t);
        reference.observe(nav);independent.observe(nav,reference.current,past,path);
        ub=independent.propose(reference.current,cz.limits);independent.commitApplied(ub,reference.current);past=ub;
        [~,L]=reference.choose(t);[u1,~]=co.step(nav,path,t);diff0(j)=abs(u-ub);diff1(j)=abs(u1-scale*L(5));
        referenceNew.observe(nav,pastRL);pastRL=referenceNew.propose(t);referenceNew.commitApplied(pastRL);
        passiveDiff(j)=abs(u1-pastRL);
        legacyProbe.observe(nav);[~,probeLog]=legacyProbe.choose(t);probeDiff(j)=abs(u1-scale*probeLog(5));
        if kind=="wheeled"
            sq.observe(nav,reference.current,pastSQ,path);pastSQ=sq.propose(reference.current,cz.limits);
            sq.commitApplied(pastSQ,reference.current);archivedDiff(j)=abs(pastSQ-u);
        end
        [ap,dy]=truthFree.step(nav,path,t);assert(abs(ap-truthFree.rl.previousD*scale)<1e-13);
        if j<=21,assert(dy.alpha==0);end
        total(j)=dy.totalMs;solve(j)=dy.baseMs;
        if j==30,branch=copy(truthFree);end
        if j==31
            [other,~]=branch.step(nav,path,t);assert(abs(other-ap)<1e-13);branch.rl.weights=branch.rl.weights+1;
            assert(norm(branch.rl.weights-truthFree.rl.weights)>1);
        end
    end
    summary.(kind)=struct('zeroDifference',max(diff0),'oneNoProbeValueTrackDifference',max(diff1), ...
        'oneStandalonePassiveDifference',max(passiveDiff),'oneArchivedProbeDifference',max(probeDiff), ...
        'zeroArchivedSQPDifference',max(archivedDiff),'ticks',n,'totalP95Ms',prctile(total(2:end),95),'mheP95Ms',prctile(solve(2:end),95));
    assert(max(diff0)<=1e-14&&max(diff1)<=1e-14&&max(passiveDiff)<=1e-14);
end
% Reject an illicit truth field and eagerly reject a repeated clock.
caught=false;try,truthFree.step(nav,setfield(path,'truth',17),t+.2);catch err,caught=strcmp(err.identifier,'adaptive_shared:road');end
assert(caught);summary.extraTruthFieldRejected=caught;
disp(summary);disp(summary.wheeled);disp(summary.dualtrack);
end
