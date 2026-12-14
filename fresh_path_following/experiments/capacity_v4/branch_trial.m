function result=branch_trial(job,folder,source,turn)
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
        state.policy=ProbePolicy(job.seed,variant);
    else
        state.policy=counterfactual_v2.Controller("dualtrack",job.seed,false);
    end
end
names={'t','station','ey','heading','x','y','refX','refY','measEy','measHeading','fix','uPrev','uBase','uRL','alpha','command','actual','echoError',...
    'epsM','epsR','sigma','exc','adv','phase','surprise','lead','transitions','modelUpdates','valueUpdates','reward','value','td','mheValid','rlValid','fallback','mheMs','totalMs','loadKg','fx','fy','v','yaw','leftCmd','rightCmd','actuatorBias','commandRate','latMeas','yawMeas','xMeas','yMeas','psiMeas','vMeas','leftMeas','rightMeas','plantValid',...
    'kMeas','proposal','override','guardEligible','guardStart','learning','controlMs'};
trace=nan(n,numel(names));audit=nan(n,57);longitudinal=nan(n,3);additional=nan(n,24);
rawNav=nan(n,8);fieldLog=nan(n,8);paramsLog=nan(n,44);
% Branch starts and target schedules are chosen offline, never used in the main trial.
origin=load(source);master=origin.trace;goal=origin.additional(:,2);
state.payload=NaN;state.policy.forced=NaN;cols=setdiff(1:62,[36 37 62]);
assert(isequaln(origin.gates,gates) && isequaln(origin.noise,noise(:,1:size(master,1))'))
if ~isfolder(folder),mkdir(folder);end
start=changes+1;
if turn>0
    g=gates(turn,:);
    mask=master(:,2)>=g(1) & master(:,2)<g(4) & goal<2;
    rows=find(mask);assert(~isempty(rows))
    begin=rows(1)-10;finish=rows(end)+10;
    start=[start,begin];
end
for tick=1:max(start)
    if any(tick==start)
        if tick==start(1) || tick==start(2)
            % At the exact instant of load or unload, hold the pre-event mass.
            event=find(start==tick);tags=["load","unload"];nom=master(tick-1,38);
            for arm=1:2
                copyState=state;copyState.policy=copy(state.policy);
                if arm==2,copyState.payload=nom;end
                Z=nan(51,62);Q=nan(51,44);
                for b=1:51
                    [copyState,Z(b,:),~]=advance(copyState,tick+b-1);
                    Q(b,:)=param(copyState);
                end
                if arm==1
                    assert(isequaln(Z(:,cols),master(tick:tick+50,cols)) && isequaln(Q,origin.paramsLog(tick:tick+50,:)))
                    A=Z;
                else
                    assert(isequaln(Z(1,setdiff(cols,38)),A(1,setdiff(cols,38))))
                    assert(all(Z(:,38)==nom))
                    save(fullfile(folder,tags(event)+".mat"),'tick','A','Z','Q','names','-v7')
                end
            end
        else
            % Translate the observed sequence without changing its amplitude histogram.
            for shift=[0,-10,-5,5,10,Inf]
                copyState=state;copyState.policy=copy(state.policy);
                program=2*ones(finish-begin+1,1);
                if isfinite(shift),program(rows-begin+1+shift)=goal(rows);end
                Z=nan(250,62);Q=nan(250,44);speed=nan(250,1);exitAt=Inf;
                for b=1:250
                    j2=tick+b-1;copyState.policy.forced=NaN;
                    if b<=numel(program),copyState.policy.forced=program(b);end
                    [copyState,Z(b,:),~]=advance(copyState,j2);
                    Q(b,:)=param(copyState);speed(b)=copyState.policy.speedTarget;
                    if Z(b,2)>=g(4),exitAt=min(exitAt,b);end
                    if b>=exitAt+30 || ~copyState.active,break;end
                end
                Z=Z(1:b,:);Q=Q(1:b,:);speed=speed(1:b);
                valid=min(b,numel(program));assert(isequal(speed(1:valid),program(1:valid)))
                assert(isequaln(master(tick,1:12),Z(1,1:12)))
                if shift==0
                    assert(isequaln(Z(:,cols),master(tick:tick+b-1,cols)) && isequaln(Q,origin.paramsLog(tick:tick+b-1,:)))
                end
                A=master(1:tick-1,1:3);
                save(fullfile(folder,"shift"+string(shift)+".mat"),'tick','shift','A','Z','Q','names','program','speed','g','turn','-v7')
            end
        end
    end
    [state,this,~]=advance(state,tick);
    if ~isequaln(this(cols),master(tick,cols)) || ~isequaln(param(state),origin.paramsLog(tick,:)),error("Mismatch tick %d",tick);end
end
result=struct('verified',true,'prefix',tick);
writelines(string(jsonencode(result)),fullfile(folder,'checked.json'));
    function p=param(st)
        learner=st.policy.rl;
        p=[learner.model(:)' learner.weights(:)' st.policy.base.trackFit(:)' learner.speedFit(:)'];
    end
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
        if isfinite(st.payload),field(7)=st.payload;end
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
