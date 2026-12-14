function result=experience_trial(job,folder,source)
% Paired evaluation. Only this driver may see truth, load events and ground.
% Plant, field, noise, start, clock and measurement projection follow normal_trial.
mode=string(job.mode);variant=string(job.variant);
bare=variant=="fixed" || variant=="mhe";
legacy=ismember(variant,["online","half","freeze10","freeze60"]);
research=~bare && ~legacy;
road=track_route(job.route,6);path=struct('samples',road.samples,'spacing',road.spacing);
Ts=.2;maxT=road.length/1.15+45;n=ceil(maxT/Ts)+2;
veh=dualtrack.vehicle("shifted",sin(job.route*.0097));par=dualtrack.vector(veh);
rs=RandStream('mt19937ar','Seed',job.route+job.seed);ey=(2*rand(rs)-1)*.23;h=(2*rand(rs)-1)*.04;
rs=RandStream('mt19937ar','Seed',3*job.route+job.seed+593);noise=randn(rs,8,n+31);phase=mod(job.route+job.seed,13);
xy=[.55;ey];gates=road.gates(:,1:4);reference=road.samples(:,1:5);
changes=[200 475]; % completed control intervals, not one-based row numbers
if string(job.cohort)~="paired"
    changes=ceil((.75*gates(1:2,2)+.25*gates(1:2,3))/(2*Ts))';
end
budget=job.budget;
state=struct('last',1,'prevNav',[],'mid',2,'speedI',0,'applied',0,'badSince',Inf,...
    'kg',0,'holdI',false,'active',true,'why',"TIMEOUT",'cursor',1);
state.x=[xy-veh.headerAhead*[cos(h);sin(h)];h;2;0;0;2;2;0;0];
state.raw=[xy;h;2;0;0;2;2];
if bare
    state.base=adaptive_shared.LowPriorBaseline("dualtrack");
    limits=struct('alpha_max',1,'command_max_rad',1.05,'command_increment_max_rad',1.05/10);
else
    if research
        state.policy=feedback_v3.Policy(job.seed,variant);
    else
        state.policy=counterfactual_v2.Controller("dualtrack",job.seed,false);
    end
end
names={'t','station','ey','heading','x','y','refX','refY','measEy','measHeading','fix','uPrev','uBase','uRL','alpha','command','actual','echoError',...
    'epsM','epsR','sigma','exc','adv','phase','surprise','lead','transitions','modelUpdates','valueUpdates','reward','value','td','mheValid','rlValid','fallback','mheMs','totalMs','loadKg','fx','fy','v','yaw','leftCmd','rightCmd','actuatorBias','commandRate','latMeas','yawMeas','xMeas','yMeas','psiMeas','vMeas','leftMeas','rightMeas','plantValid',...
    'kMeas','proposal','override','guardEligible','guardStart','learning','controlMs'};
trace=nan(n,numel(names));audit=nan(n,57);longitudinal=nan(n,3);additional=nan(n,24);
rawNav=nan(n,8);fieldLog=nan(n,8);paramsLog=nan(n,44);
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
    function [st,z,fieldRow]=advance(st,j)
        time=(j-1)*Ts;raw=st.raw;z=nan(1,numel(names));pos=raw(1:2);
        [st.last,station,ey0,href]=track_project(road,pos,st.last);
        heading=atan2(sin(raw(3)-href),cos(raw(3)-href));
        refxy=pos-ey0*[-sin(href);cos(href)];
        if abs(ey0)>2 || abs(heading)>pi/2
            if isinf(st.badSince),st.badSince=time;end
        else,st.badSince=Inf;end
        if time-st.badSince>=1-1e-8,st.active=false;st.why="LEFT_PATH";
        elseif station>=road.length-.12 && norm(pos-road.samples(end,2:3)')<2,st.active=false;st.why="END";
        elseif time>=maxT,st.active=false;st.why="TIMEOUT";end
        [nav,fix]=track_nav(raw,noise(:,j),time,false,phase,st.prevNav);
        st.prevNav=nav;
        z(1:12)=[time,station,ey0,heading,pos',refxy',NaN,NaN,fix,st.applied];
        timer=tic;
        if bare
            % The same measured-state and curvature features as ValueTrack.observe.
            [st.cursor,a]=sensor_features(path,nav,st.cursor);
            if variant=="mhe"
                st.base.observe(nav,a,st.applied,path);
            else
                assert(isequal(st.base.trackFit,[.85;0]) && isempty(st.base.trackRows));
            end
            [u,epsM,valid]=st.base.propose(a,limits);
            st.base.commitApplied(u,a);
            wall=1000*toc(timer);
            z([9 10 13 15 19 27 28 29 33 35 37 56 61 62])=...
                [a.e a.h u 0 epsM j-1 0 0 valid st.base.fallback wall a.k(1) 0 wall];z(59:60)=0;
        else
            if j-1>budget
                % Same interaction clock for the independent speed fit after freezing.
                rl=st.policy.rl;rl.learning=false;rl.transitions=rl.transitions+1;
            end
            alphaOverride=NaN;
            if variant=="half" && j-1>20,alphaOverride=.5;end
            st.policy.testAuthority=alphaOverride;
            if research,st.policy.mid=st.mid;st.policy.integral=st.speedI;end
            [u,d]=st.policy.step(nav,path,time);
            wall=1000*toc(timer);proposal=d.alpha;
            if legacy
                au=d.audit;proposal=au(14)+max(-.15,min(.15,au(12)-au(14)));
            end
            z([9 10 13:15 19:37])=[d.ey d.heading d.uBase d.uRL d.alpha d.epsM d.epsR d.sigma d.exc d.advantage d.phase ...
                d.surprise d.lead d.n d.modelVersion d.valueVersion d.reward d.value d.td d.mheValid d.rlValid d.fallback d.baseMs d.totalMs];
            z(56:62)=[st.policy.rl.current.k(1),proposal,isfinite(st.policy.testAuthority),0,0,st.policy.rl.learning,wall];
        end
        target=2;
        if research,target=st.policy.speedTarget;end
        st.holdI=job.anti && ((nav(7)+nav(8))*.5-nav(4)>.18 || abs(u)>.92) && nav(4)<target;
        if ~st.holdI,st.speedI=max(-.24,min(.55,st.speedI+.045*(target-nav(4))));end
        want=target+.48*(target-nav(4))+st.speedI;
        mid=max(1.3,min(2.7,st.mid+max(-.09,min(.09,want-st.mid))));st.mid=mid;
        z(16)=u;z(17)=(raw(8)-raw(7))/2;z(41:42)=raw([4 6]);z(46)=u-st.applied;st.applied=u;
        z(47:54)=[nav(5) nav(6) nav(1:4)' nav(7:8)'];duration=Ts*double(st.active);
        field=track_field(time,st.x(1:2),"adverse",road);
        field(7)=200+1900*double(j-1>=changes(1)&&j-1<changes(2));
        if collecting
            field=track_field(time,st.x(1:2),"normal",road);field(7)=200;
        end
        fieldRow=field';
        cmd=[mid-u;mid+u];[nx,nraw,echo]=dualtrack_step(st.x,cmd,field,par,duration,.01);
        z(18)=max(abs(echo(9:10)-cmd));z(43:44)=cmd;st.kg=field(7);valid=all(isfinite(nx));
        z(38)=st.kg;z(55)=valid;st.raw=nraw;st.x=nx;
        if ~valid,st.active=false;st.why="PLANT_INVALID";end
    end
end

function [index,a]=sensor_features(path,nav,index)
[index,s,e,heading]=track_project(path,nav(1:2),index);
h=atan2(sin(nav(3)-heading),cos(nav(3)-heading));v=nav(4);
table=path.samples;stations=s+(0:38)'*.2*max(v,.2);
i=min(size(table,1)-1,1+floor(stations/path.spacing));
fraction=max(0,min(1,(stations-table(i,1))./(table(i+1,1)-table(i,1))));
k=table(i,5)+fraction.*(table(i+1,5)-table(i,5));k(stations>table(end,1))=0;
z=[nav(6);nav(5);.5*(nav(8)-nav(7))];
a=struct('s',s,'e',e,'h',h,'v',v,'k',k,'z',z);
end
