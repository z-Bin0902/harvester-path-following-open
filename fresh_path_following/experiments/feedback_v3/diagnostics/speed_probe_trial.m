function result=speed_probe_trial(job,folder)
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
        state.policy=SpeedProbe(job.seed,variant);
    else
        state.policy=counterfactual_v2.Controller("dualtrack",job.seed,false);
    end
end
names={'t','station','ey','heading','x','y','refX','refY','measEy','measHeading','fix','uPrev','uBase','uRL','alpha','command','actual','echoError',...
    'epsM','epsR','sigma','exc','adv','phase','surprise','lead','transitions','modelUpdates','valueUpdates','reward','value','td','mheValid','rlValid','fallback','mheMs','totalMs','loadKg','fx','fy','v','yaw','leftCmd','rightCmd','actuatorBias','commandRate','latMeas','yawMeas','xMeas','yMeas','psiMeas','vMeas','leftMeas','rightMeas','plantValid',...
    'kMeas','proposal','override','guardEligible','guardStart','learning','controlMs'};
trace=nan(n,numel(names));audit=nan(n,57);longitudinal=nan(n,3);additional=nan(n,24);
rawNav=nan(n,8);fieldLog=nan(n,8);paramsLog=nan(n,44);
for tick=1:n
    % The trigger index exists only in this discarded simulation driver.
    active=tick>=job.at && tick<job.at+40;
    state.policy.keepNominalTurn=active && job.nominalTurn;
    state.policy.keepNominalSpeed=active && job.nominalSpeed;
    if startsWith(mode,"snap") && tick==302
        % Identical vehicle, driver, MHE, velocity forecast and path at t=60.2.
        % Remove the tail warm-start and common replay history for every budget.
        assert(trace(301,2)>=gates(1,4) && trace(301,2)<gates(2,1));
        pol=state.policy;rl=pol.rl;row=1+round(5*str2double(extractAfter(mode,4)));
        rl.model=reshape(paramsLog(row,1:18),6,3);rl.weights=paramsLog(row,19:34)';
        rl.modelVersion=trace(row,28);rl.valueVersion=trace(row,29);
        pol.memory=pol.memory([]);rl.warm(:)=state.applied;
    end
    rawNav(tick,:)=state.raw';
    [state,trace(tick,:),fieldLog(tick,:)]=advance(state,tick);
    longitudinal(tick,:)=[state.mid,state.speedI,state.holdI];
    if research
        audit(tick,:)=state.policy.audit;
        additional(tick,:)=[state.policy.extra,state.policy.deployed(:)'];
    end
    if bare
        paramsLog(tick,35:36)=state.base.trackFit(:)';
    else
        learner=state.policy.rl;
        paramsLog(tick,:)=[learner.model(:)' learner.weights(:)' state.policy.base.trackFit(:)' learner.speedFit(:)'];
    end
    if ~state.active,break;end
end
additional=additional(1:tick,:);audit=audit(1:tick,:);longitudinal=longitudinal(1:tick,:);trace=trace(1:tick,:);rawNav=rawNav(1:tick,:);
fieldLog=fieldLog(1:tick,:);paramsLog=paramsLog(1:tick,:);noise=noise(:,1:tick)';
result=struct('cohort',job.cohort,'family',"E4",'scene',job.scene,'route',job.route,'seed',job.seed,'mode',mode,...
    'stop',state.why,'complete',state.why=="END",'ticks',tick,'plannedTurns',6,'length',road.length,...
    'change_s',changes*Ts,'bad_nav',false,'probe',false,'variant',variant,'budget',budget,'anti',job.anti);
if ~isfolder(folder),mkdir(folder);end
save(fullfile(folder,'trajectory.mat'),'trace','names','gates','reference','result',...
   'audit','longitudinal','additional','rawNav','noise','fieldLog','paramsLog','veh','-v7');
writelines(string(jsonencode(result)),fullfile(folder,'outcome.json'));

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
