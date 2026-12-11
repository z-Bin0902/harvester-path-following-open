function summary=benchmark_shared_replay(out)
% External wall clock around the complete step, using a single MATLAB process.
% The second replay has permuted hidden data. Only the same eight measured channels
% and two public path fields are ever passed to the controller.
root=setup_adaptive_shared();p=jsondecode(fileread(fullfile(root,'tests','adaptive_shared','protocol.json')));
want=["G_wave","R3_O_gap","r102181_shock"];answer={};ticks=cell(0,1);idx=0;
for id=want
    j=find(string({p.jobs.scene})==id & string({p.jobs.arm})=="dynamic",1);job=p.jobs(j);
    path=fullfile(out,'runs',job.family,job.scene,num2str(job.seed),'dynamic','trajectory.mat');d=load(path);
    T=array2table(d.trace,'VariableNames',d.names);road=shared_road(job.case);public=struct('samples',road.samples,'spacing',road.spacing);
    kind="wheeled";if string(job.family)=="E4",kind="dualtrack";end
    col={'xMeas','yMeas','psiMeas','vMeas','latMeas','yawMeas','leftMeas','rightMeas'};
    n=height(T);h=RandStream('mt19937ar','Seed',120211);
    changed=T;hidden={'ey','heading','x','y','refX','refY','loadKg','fx','fy','actual','fix','plantValid'};
    for name=hidden,changed.(name{1})=1000*randn(h,n,1);end
    cmds=zeros(n,2);full=zeros(n,1);mhe=zeros(n,1);
    for pass=1:2
        ctrl=adaptive_shared.SharedHarvesterController(kind,job.seed,"dynamic");
        if pass==1,v=T{:,col};else,v=changed{:,col};end
        for k=1:n
            nav=v(k,:)';ticId=tic;[cmds(k,pass),diag]=ctrl.step(nav,public,T.t(k));elapsed=1000*toc(ticId);
            if pass==1,full(k)=elapsed;mhe(k)=diag.baseMs;end
        end
    end
    idx=idx+1;answer{idx}=struct('scene',job.scene,'seed',job.seed,'samples',n,'coldFirstMs',full(1),'e2eP95Ms',prctile(full,95), ...
        'e2eP99Ms',prctile(full,99),'e2eMaxMs',max(full),'above50',sum(full>50),'above200',sum(full>200), ...
        'mheP95Ms',prctile(mhe,95),'mheMaxMs',max(mhe),'above15',sum(mhe>15),'hiddenPerturbMaxDiff',max(abs(diff(cmds,1,2))), ...
        'closedLoopReplayMaxDiff',max(abs(T.command-cmds(:,1)))); %#ok<AGROW>
    ticks{idx}=table(repmat(id,n,1),T.t,full,mhe,'VariableNames',{'scene','t','total_ms','mhe_ms'}); %#ok<AGROW>
end
summary=struct2table([answer{:}]);writetable(summary,fullfile(out,'external_benchmark.csv'));
writetable(vertcat(ticks{:}),fullfile(out,'external_benchmark_ticks.csv'));
assert(all(summary.hiddenPerturbMaxDiff<1e-12)&&all(summary.closedLoopReplayMaxDiff<1e-9),'adaptive_shared:isolation','Input-only replay differs.');
end
