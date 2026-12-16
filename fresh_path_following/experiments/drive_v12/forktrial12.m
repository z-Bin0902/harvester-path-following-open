function result=forktrial12(job,folder)
% Paired evaluation. Only this driver may see truth, load events and ground.
% Plant, field, noise, start, clock and measurement projection follow normal_trial.
mode=string(job.mode);variant=mode;
bare=ismember(mode,["fixed","mhe"]);
solo=ismember(mode,["rl","rlhold","rlmodel"]);research=~bare && ~solo;
pattern=char(job.pattern);cycling=~strcmp(pattern,'mix');
if cycling,road=cycles(job.route,numel(pattern));else,road=track_route(job.route,6);end
if job.mirror
    assert(cycling)
    road.samples(:,3:5)=-road.samples(:,3:5);
end
path=struct('samples',road.samples,'spacing',road.spacing);
Ts=.2;maxT=road.length/1.15+45;n=ceil(maxT/Ts)+2;
veh=dualtrack.vehicle("shifted",sin(job.route*.0097));par=dualtrack.vector(veh);
rs=RandStream('mt19937ar','Seed',job.route+job.seed);ey=(2*rand(rs)-1)*.23;h=(2*rand(rs)-1)*.04;
rs=RandStream('mt19937ar','Seed',3*job.route+job.seed+593);noise=randn(rs,8,n+31);phase=mod(job.route+job.seed,13);
xy=[.55;ey];gates=road.gates(:,1:4);reference=road.samples(:,1:5);
changes=[200 475]; % completed control intervals, not one-based row numbers
if string(job.cohort)~="paired"
    changes=ceil((.75*gates(1:2,2)+.25*gates(1:2,3))/(2*Ts))';
end
if cycling
    cuts=gates(3:2:end,1)+1.6;changes=Inf(1,numel(cuts));
    fields=zeros(8,numel(pattern));for kk=1:numel(pattern),fields(:,kk)=zone71(pattern(kk));end
else
    cuts=[Inf Inf];
end
budget=job.budget;
state=struct('last',1,'prevNav',[],'mid',2,'speedI',0,'applied',0,'badSince',Inf,...
    'kg',0,'holdI',false,'active',true,'why',"TIMEOUT",'cursor',1);
state.x=[xy-veh.headerAhead*[cos(h);sin(h)];h;2;0;0;2;2;0;0];
state.raw=[xy;h;2;0;0;2;2];
if bare
    state.base=adaptive_shared.LowPriorBaseline("dualtrack");
    limits=struct('alpha_max',1,'command_max_rad',1.05,'command_increment_max_rad',1.05/10);
elseif solo
    state.rl=joint11.Learner(job.seed,path,"adaptive");
    state.rl.learnValue=mode~="rlmodel";
else
    state.policy=drive12.Policy(job.seed,"linked");
    state.policy.rl=joint11.Learner(job.seed,path,"adaptive");
    state.policy.rl.learnValue=mode~="novalue";
end
names={'t','station','ey','heading','x','y','refX','refY','measEy','measHeading','fix','uPrev','uBase','uRL','alpha','command','actual','echoError',...
    'epsM','epsR','sigma','exc','adv','phase','surprise','lead','transitions','modelUpdates','valueUpdates','reward','value','td','mheValid','rlValid','fallback','mheMs','totalMs','loadKg','fx','fy','v','yaw','leftCmd','rightCmd','actuatorBias','commandRate','latMeas','yawMeas','xMeas','yMeas','psiMeas','vMeas','leftMeas','rightMeas','plantValid',...
    'kMeas','proposal','override','guardEligible','guardStart','learning','controlMs'};
trace=nan(n,numel(names));audit=nan(n,57);longitudinal=nan(n,3);additional=nan(n,24);
rawNav=nan(n,8);fieldLog=nan(n,8);paramsLog=nan(n,44);
resources=nan(n,10);
memoryLog=nan(n,58);supportLog=nan(n,64);caution=nan(n,1);decision=nan(n,15);stage1=nan(n,64);lookup8=nan(n,32);trackSpeed=nan(n,10);
extended=nan(n,208);latent=nan(n,35);truthForce=nan(n,2);
drive=nan(n,78);checks=nan(n,14);choices=nan(n,18);
for tick=1:n
    % Diagnostics only. The first changed-soil action is identical.
    % Intervene before processing the first new-soil measurement.
    if tick>1 && trace(tick-1,2)>=cuts(1)
        switch mode
            case "hold_drive",state.policy.judge.learning=false;
            case "hold_rl",state.policy.rl.learning=false;
            case "change_ref",state.policy.mode="meanrisk";
            case "hold_mean",state.policy.mode="split";
        end
    end
    truthForce(tick,:)=state.x(9:10).';
    rawNav(tick,:)=state.raw';
    [state,trace(tick,:),fieldLog(tick,:)]=advance(state,tick);
    longitudinal(tick,:)=[state.mid,state.speedI,state.holdI];
    if research
        resources(tick,:)=state.policy.resources;supportLog(tick,:)=state.policy.support;
        caution(tick)=state.policy.caution;decision(tick,:)=state.policy.evaluation;
        stage1(tick,:)=state.policy.stage1;lookup8(tick,:)=state.policy.lookup;trackSpeed(tick,:)=state.policy.trackSpeed;
        extended(tick,:)=state.policy.extended;latent(tick,:)=state.policy.latent;
        audit(tick,:)=state.policy.audit;
        additional(tick,:)=[state.policy.extra,state.policy.deployed(:)'];
    end
    if bare
        paramsLog(tick,35:36)=state.base.trackFit(:)';
    else
        if solo,learner=state.rl;else,learner=state.policy.rl;end
        if isa(learner,'joint11.Learner')
            memoryLog(tick,:)=[learner.bank(:)' learner.offset(:)' reshape(learner.C(7:12,:),1,18) learner.context learner.fits trace(tick,2) trace(tick,1)];
        end
        paramsLog(tick,[1:34 37:44])=[learner.model(:)' learner.weights(:)' learner.speedFit(:)'];
        if research
            paramsLog(tick,35:36)=state.policy.base.trackFit(:)';
            checks(tick,1:8)=state.policy.checks;
            choices(tick,:)=state.policy.choices;drive(tick,:)=state.policy.diagnostics;
        end
        checks(tick,9:14)=[norm(learner.C,'fro'),norm(learner.offset,'fro'),norm(learner.speedGram,'fro'),...
            norm(learner.Gc,'fro'),norm(learner.weights),norm(learner.modelGram,'fro')];
    end
    if tick>100 && trace(tick-100,2)>=cuts(1)
        state.why="EVENT20";break
    end
    if ~state.active,break;end
end
additional=additional(1:tick,:);audit=audit(1:tick,:);longitudinal=longitudinal(1:tick,:);trace=trace(1:tick,:);rawNav=rawNav(1:tick,:);
fieldLog=fieldLog(1:tick,:);paramsLog=paramsLog(1:tick,:);noise=noise(:,1:tick)';
memoryLog=memoryLog(1:tick,:);supportLog=supportLog(1:tick,:);caution=caution(1:tick);decision=decision(1:tick,:);stage1=stage1(1:tick,:);lookup8=lookup8(1:tick,:);trackSpeed=trackSpeed(1:tick,:);
if cycling
    for h=1:numel(cuts)
        jj=find(trace(:,2)>=cuts(h),1);
        if ~isempty(jj),changes(h)=jj-1;end
    end
end
result=struct('cohort',job.cohort,'family',"E4",'scene',job.scene,'route',job.route,'seed',job.seed,'mode',mode,...
    'stop',state.why,'complete',state.why=="END",'ticks',tick,'plannedTurns',size(gates,1),'length',road.length,...
    'change_s',changes*Ts,'bad_nav',false,'probe',false,'variant',variant,'budget',budget,'anti',job.anti);
if ~isfolder(folder),mkdir(folder);end
resources=resources(1:tick,:);
extended=extended(1:tick,:);latent=latent(1:tick,:);truthForce=truthForce(1:tick,:);
checks=checks(1:tick,:);choices=choices(1:tick,:);
drive=drive(1:tick,:);
save(fullfile(folder,'trajectory.mat'),'drive','checks','choices','extended','latent','truthForce','memoryLog','caution','supportLog','decision','stage1','trackSpeed','lookup8','cuts','resources','job','trace','names','gates','reference','result',...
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
        elseif solo
            % No MHE proposal or teacher. From t=0 use the same model and value planner as in the joint arm.
            rl=st.rl;rl.learning=j-1<=budget;
            a=rl.observe(nav,st.applied);[u,ok]=rl.propose(time);rl.commitApplied(u);
            wall=1000*toc(timer);
            z([9 10 14 15 20 21 27:32 34 35 37 56 61 62])=...
                [a.e a.h u 1 rl.epsR rl.sigma rl.transitions rl.modelVersion rl.valueVersion ...
                rl.ledger(1:3) ok 0 wall a.k(1) rl.learning wall];
        else
            st.policy.mid=st.mid;st.policy.integral=st.speedI;
            [u,d]=st.policy.step(nav,path,time);
            wall=1000*toc(timer);proposal=d.alpha;
            z([9 10 13:15 19:37])=[d.ey d.heading d.uBase d.uRL d.alpha d.epsM d.epsR d.sigma d.exc d.advantage d.phase ...
                d.surprise d.lead d.n d.modelVersion d.valueVersion d.reward d.value d.td d.mheValid d.rlValid d.fallback d.baseMs d.totalMs];
            z(56:62)=[st.policy.rl.current.k(1),proposal,isfinite(st.policy.testAuthority),0,0,st.policy.rl.learning,wall];
        end
        target=2;
        if research,target=st.policy.speedTarget;end
        controlled=nav(4);
        if research,controlled=controlled+st.policy.speedBias;end
        st.holdI=job.anti && ((nav(7)+nav(8))*.5-nav(4)>.18 || abs(u)>.92) && nav(4)<target;
        if ~st.holdI,st.speedI=max(-.24,min(.55,st.speedI+.045*(target-controlled)));end
        want=target+.48*(target-controlled)+st.speedI;
        mid=max(1.3,min(2.7,st.mid+max(-.09,min(.09,want-st.mid))));
        if research && isfinite(st.policy.meanCommand)
            assert(abs(mid-st.policy.diagnostics(1))<1e-9);
            mid=st.policy.meanCommand;
        end
        assert(abs(st.mid-mid)<=.09000001 && mid>=1.3-1e-9 && mid<=2.7+1e-9)
        st.mid=mid;
        z(16)=u;z(17)=(raw(8)-raw(7))/2;z(41:42)=raw([4 6]);z(46)=u-st.applied;st.applied=u;
        z(47:54)=[nav(5) nav(6) nav(1:4)' nav(7:8)'];duration=Ts*double(st.active);
        if cycling
            field=fields(:,1+sum(station>=cuts));
        else
        field=track_field(time,st.x(1:2),"adverse",road);
        field(7)=200+1900*double(j-1>=changes(1)&&j-1<changes(2));
        end
        if strcmp(job.cohort,'wave')
            % Plant-only, common time waveforms resolved along the vehicle heading.
            field(4)=field(4)+.020*sin(2*pi*time/9+job.rollPhase);
            field(5:6)=.045*sin(2*pi*time/13+job.gradePhase)*[cos(st.x(3));sin(st.x(3))];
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
