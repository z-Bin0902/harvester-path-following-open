% TRAINING. Same local straight origin, initial state, terrain, mass and noise.
% Changing only the longitudinal station of the first curvature changes preview
% and the response data. No test path until the common-state evaluation.
if ~isfolder(folder),mkdir(folder);end
orig=load(source);cols=setdiff(1:62,[36 37 62]);
originalRoad=road;originalPath=path;initial=state;
collecting=true;acquired=zeros(151,62,2);coef=zeros(151,34,2);trainField=zeros(151,8,2);
for condition=1:2
    road=originalRoad;
    if condition==1
        % Prepend 40 m of straight travel.
        grid=(0:.04:39.96)';tmp=road.samples;tmp(:,1:2)=tmp(:,1:2)+40;
        road.samples=[[grid,grid,zeros(numel(grid),3)];tmp];road.length=road.length+40;
    else
        % Drop 20 m within the original straight and rebase station and X.
        road.samples=road.samples(501:end,:);road.samples(:,1:2)=road.samples(:,1:2)-20;road.length=road.length-20;
    end
    path=struct('samples',road.samples,'spacing',road.spacing);
    st0=initial;st0.policy=copy(initial.policy);
    for tick=1:151
        [st0,acquired(tick,:,condition),trainField(tick,:,condition)]=advance(st0,tick);
        assert(st0.active);rl0=st0.policy.rl;
        coef(tick,:,condition)=[rl0.model(:)' rl0.weights(:)'];
    end
end
assert(isequaln(trainField(:,:,1),trainField(:,:,2)) && all(trainField(:,7,1)==200));
assert(isequaln(acquired(1,1:12,1),acquired(1,1:12,2)));
assert(all(abs(acquired(:,56,1))<1e-10));
% TEST. Replay original V3 hull until just after the 60.0 s command.
collecting=false;road=originalRoad;path=originalPath;state=initial;
for tick=1:301
    [state,this,~]=advance(state,tick);
    assert(isequaln(this(cols),orig.trace(tick,cols)));
    lr=state.policy.rl;assert(isequaln([lr.model(:)' lr.weights(:)'],orig.paramsLog(tick,1:34)))
end
assert(orig.trace(302,2)>gates(1,4) && orig.trace(302,2)<gates(2,1))
prefix=orig.trace(1:301,:);shared=orig.trace(302,1:12);g=gates(2,:);
save(fullfile(folder,"training.mat"),'acquired','coef','trainField','names','shared','g','prefix','noise','-v7')
% Factorial response/value swap on the real first pass, then four time budgets
% for each of the two controlled collection paths, with zero terminal value.
labels=["R20V20","R20V30","R30V20","R30V30","line10","line15","line20","line30","bend10","bend15","bend20","bend30"];
budgets=[100 100 150 150 50 75 100 150 50 75 100 150];
for a0=1:numel(labels)
    st0=state;st0.policy=copy(state.policy);pol=st0.policy;
    L=pol.rl;age=budgets(a0);rv=floor(age/10);vv=0;
    if a0<=4
        valrow=101+50*double(mod(a0,2)==0);
        co=[orig.paramsLog(age+1,1:18) orig.paramsLog(valrow,19:34)];
        vv=orig.trace(valrow,29);
    else
        co=[coef(age+1,1:18,1+(a0>8)) zeros(1,16)];
    end
    L.model=reshape(co(1:18),6,3);L.weights=co(19:34)';
    L.modelVersion=rv;L.valueVersion=vv;
    pol.memory=pol.memory([]);L.warm(:)=st0.applied;
    Z=nan(420,62);exitAt=Inf;
    for b0=1:420
        [st0,Z(b0,:),~]=advance(st0,301+b0);
        assert(isequal([L.model(:)' L.weights(:)'],co))
        if Z(b0,2)>=g(4),exitAt=min(exitAt,b0);end
        if ~st0.active || b0>=exitAt+30,break;end
    end
    Z=Z(1:b0,:);assert(isequaln(Z(1,1:12),shared))
    assert(isfinite(exitAt) || ~st0.active)
    save(fullfile(folder,labels(a0)+".mat"),'Z','co','g','age','names','-v7')
end
result=struct('prefix',301,'arms',numel(labels));
writelines(string(jsonencode(result)),fullfile(folder,'checked.json'));
