function result=normal_trial(job,folder)
% E4 observer-side study. V2 physics, controllers and sensor library are reused unchanged.
% Only the simulation driver sees plant, terrain and event labels.
mode=string(job.mode); refMode=mode=="online" || mode=="replay";
road=track_route(job.route,6);path=struct('samples',road.samples,'spacing',road.spacing);
Ts=.2;maxT=road.length/1.15+45;n=ceil(maxT/Ts)+2;
veh=dualtrack.vehicle("shifted",sin(job.route*.0097));par=dualtrack.vector(veh);
rs=RandStream('mt19937ar','Seed',job.route+job.seed);ey=(2*rand(rs)-1)*.23;h=(2*rand(rs)-1)*.04;
rs=RandStream('mt19937ar','Seed',3*job.route+job.seed+593);noise=randn(rs,8,n+31);phase=mod(job.route+job.seed,13);
xy=[.55;ey];gates=road.gates(:,1:4);reference=road.samples(:,1:5);
changes=[200 475]; % completed control intervals, not one-based row numbers
if string(job.cohort)=="new"
    changes=ceil((.75*gates(1:2,2)+.25*gates(1:2,3))/(2*Ts))';
end
budget=Inf;
if mode=="freeze10",budget=50;
elseif mode=="freezeLoad",budget=changes(1);
elseif mode=="freezeUnload",budget=changes(2);end
state=struct('last',1,'prevNav',[],'mid',2,'speedI',0,'applied',0,'badSince',Inf,...
    'kg',0,'active',true,'why',"TIMEOUT",'guard',initial_guard());
state.x=[xy-veh.headerAhead*[cos(h);sin(h)];h;2;0;0;2;2;0;0];
state.raw=[xy;h;2;0;0;2;2];
state.policy=counterfactual_v2.Controller("dualtrack",job.seed,false);
names={'t','station','ey','heading','x','y','refX','refY','measEy','measHeading','fix','uPrev','uBase','uRL','alpha','command','actual','echoError',...
    'epsM','epsR','sigma','exc','adv','phase','surprise','lead','transitions','modelUpdates','valueUpdates','reward','value','td','mheValid','rlValid','fallback','mheMs','totalMs','loadKg','fx','fy','v','yaw','leftCmd','rightCmd','actuatorBias','commandRate','latMeas','yawMeas','xMeas','yMeas','psiMeas','vMeas','leftMeas','rightMeas','plantValid',...
    'kMeas','proposal','override','guardEligible','guardStart','learning','controlMs'};
auditNames=cellstr(counterfactual_v2.Controller.auditNames());
trace=nan(n,numel(names));audit=nan(n,numel(auditNames));
rawNav=nan(n,8);fieldLog=nan(n,8);paramsLog=nan(n,44);
forks=zeros(0,10);retreatForks=zeros(0,13);
lastRetreat=-Inf;retreat=[];counter=[];
for tick=1:n
    t=(tick-1)*Ts;
    if refMode && any(tick-1==changes)
        counter=state;counter.policy=copy(state.policy);forkStart=tick;
    end
    if ~isempty(counter)
        [counter,row]=advance(counter,tick,counter.kg,NaN);
        forks(end+1,:)=[(forkStart-1)*Ts,t,t-(forkStart-1)*Ts,row([2 3 16 38 5 6 15])]; %#ok<AGROW>
        if ~counter.active || tick-forkStart>=30,counter=[];end
    end
    % Truth-based eligibility is used solely to create discarded diagnostic forks.
    checkpoint=[];
    if refMode && tick>5 && isempty(retreat) && tick-lastRetreat>16
        past=trace(tick-5:tick-1,:);peak=max(past(:,15));
        gidx=find(all(past(:,2)>=gates(:,2)' & past(:,2)<gates(:,3)',1),1);
        if ~isempty(gidx) && peak>=.5
            checkpoint=state;checkpoint.policy=copy(state.policy);
        end
    end
    rawNav(tick,:)=state.raw';
    [state,trace(tick,:),audit(tick,:),fieldLog(tick,:)]=advance(state,tick,NaN,NaN);
    learner=state.policy.rl;
    paramsLog(tick,:)=[learner.model(:)' learner.weights(:)' state.policy.base.trackFit(:)' learner.speedFit(:)'];
    if ~isempty(checkpoint) && trace(tick,2)>=gates(gidx,2) && trace(tick,2)<gates(gidx,3) && peak-trace(tick,15)>=.25-1e-9
        retreat=checkpoint;lastRetreat=tick;heldPeak=peak;arcNumber=gidx;
    end
    if ~isempty(retreat)
        forced=NaN;if tick-lastRetreat<5,forced=heldPeak;end
        [retreat,rr]=advance(retreat,tick,NaN,forced);
        retreatForks(end+1,:)=[(lastRetreat-1)*Ts,t,arcNumber,heldPeak,trace(tick,3),rr(3),trace(tick,15),rr(15),rr([5 6 2 16 17])]; %#ok<AGROW>
        if ~retreat.active || tick-lastRetreat>=16,retreat=[];end
    end
    if ~state.active,break;end
end
trace=trace(1:tick,:);audit=audit(1:tick,:);rawNav=rawNav(1:tick,:);
fieldLog=fieldLog(1:tick,:);paramsLog=paramsLog(1:tick,:);noise=noise(:,1:tick)';
result=struct('cohort',job.cohort,'family',"E4",'scene',job.scene,'route',job.route,'seed',job.seed,'mode',mode,...
    'stop',state.why,'complete',state.why=="END",'ticks',tick,'plannedTurns',6,'length',road.length,...
    'change_s',changes*Ts,'bad_nav',mode=="replay",'probe',false);
if ~isfolder(folder),mkdir(folder);end
save(fullfile(folder,'trajectory.mat'),'trace','names','gates','reference','forks','result','audit','auditNames',...
   'retreatForks','rawNav','noise','fieldLog','paramsLog','veh','-v7');
writelines(string(jsonencode(result)),fullfile(folder,'outcome.json'));

    function [st,z,au,fieldRow]=advance(st,j,kgOverride,alphaOverride)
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
        [nav,fix]=track_nav(raw,noise(:,j),time,mode=="replay",phase,st.prevNav);
        st.prevNav=nav;
        z(1:12)=[time,station,ey0,heading,pos',refxy',NaN,NaN,fix,st.applied];
        timer=tic;
        if j-1>budget
            % ValueTrack.observe increments transitions only inside its learning branch.
            % Continue counting real samples for the independent speed predictor.
            rl=st.policy.rl;rl.learning=false;rl.transitions=rl.transitions+1;
        end
        if mode=="mpc",alphaOverride=0;
        elseif j-1>20 && mode=="half",alphaOverride=.5;
        elseif j-1>20 && mode=="rl",alphaOverride=1;end
        st.policy.testAuthority=alphaOverride;
        if mode=="guard3"
            [st.policy,st.guard,u,d,flags]=guard_step(st.policy,st.guard,nav,path,time);
        else
            [u,d]=st.policy.step(nav,path,time);flags=[0 0];
        end
        wall=1000*toc(timer);au=d.audit;
        oldAlpha=au(14);proposal=oldAlpha+max(-.15,min(.15,au(12)-oldAlpha));
        z([9 10 13:15 19:37])=[d.ey d.heading d.uBase d.uRL d.alpha d.epsM d.epsR d.sigma d.exc d.advantage d.phase ...
                d.surprise d.lead d.n d.modelVersion d.valueVersion d.reward d.value d.td d.mheValid d.rlValid d.fallback d.baseMs d.totalMs];
        z(56:62)=[st.policy.rl.current.k(1),proposal,isfinite(st.policy.testAuthority),flags,st.policy.rl.learning,wall];
        st.speedI=max(-.24,min(.55,st.speedI+.045*(2-nav(4))));want=2+.48*(2-nav(4))+st.speedI;
        mid=max(1.3,min(2.7,st.mid+max(-.09,min(.09,want-st.mid))));st.mid=mid;
        z(16)=u;z(17)=(raw(8)-raw(7))/2;z(41:42)=raw([4 6]);z(46)=u-st.applied;st.applied=u;
        z(47:54)=[nav(5) nav(6) nav(1:4)' nav(7:8)'];duration=Ts*double(st.active);
        field=track_field(time,st.x(1:2),"adverse",road);
        field(7)=200+1900*double(j-1>=changes(1)&&j-1<changes(2));
        if isfinite(kgOverride),field(7)=kgOverride;end
        fieldRow=field';
        cmd=[mid-u;mid+u];[nx,nraw,echo]=dualtrack_step(st.x,cmd,field,par,duration,.01);
        z(18)=max(abs(echo(9:10)-cmd));z(43:44)=cmd;st.kg=field(7);valid=all(isfinite(nx));
        z(38)=st.kg;z(55)=valid;st.raw=nraw;st.x=nx;
        if ~valid,st.active=false;st.why="PLANT_INVALID";end
    end
end

function g=initial_guard()
g=struct('ks',nan(1,5),'a',zeros(1,5),'until',-Inf,'target',NaN,'last',-Inf);
end

function [ctrl,g,u,d,flags]=guard_step(ctrl,g,nav,path,t)
% Only sensor-derived curvature and candidate plans. No true gates, load or route ID.
peak=max(g.a);flags=[0 0];snapshot=[];
if t<g.until-1e-9
    ctrl.testAuthority=g.target;
elseif t-g.last>3.2+1e-8 && peak>=.5 && peak-ctrl.alpha>=.10-1e-9 && all(abs(g.ks)>=.10)
    snapshot=copy(ctrl);
end
[u,d]=ctrl.step(nav,path,t);
k=ctrl.rl.current.k(1);ks=[g.ks k];
if ~isempty(snapshot) && min(abs(ks))>=.10 && max(ks)-min(ks)<=.001 && peak-d.alpha>=.25-1e-9
    flags(1)=1;g.last=t;au=d.audit;
    gaps=au(end-25:end-23)-au(end-12:end-10);
    assert(abs(gaps(1)-(d.uBase-d.uRL))<1e-10)
    cmdGap=(min(peak,au(14)+.15)-d.alpha)*gaps(1);
    if abs(cmdGap)>1e-9 && gaps(1)*mean(gaps)<0
        % Re-evaluate from the pre-command copy. The rejected proposal has no effect.
        ctrl=snapshot;ctrl.testAuthority=peak;
        [u,d]=ctrl.step(nav,path,t);
        g.target=peak;g.until=t+1;flags(2)=1;
    end
end
g.ks=ks(2:end);g.a=[g.a(2:end) d.alpha];
end
