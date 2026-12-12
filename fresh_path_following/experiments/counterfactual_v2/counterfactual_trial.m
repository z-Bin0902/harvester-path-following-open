function result=counterfactual_trial(job,folder,mode)
% Truth stays on this side of the sensor boundary and is used for physics and scoring.
c=job.case;road=shared_road(c);path=struct('samples',road.samples,'spacing',road.spacing);
isTrack=string(job.family)=="E4";chassis="wheeled";if isTrack,chassis="dualtrack";end
arm=string(job.arm);Ts=.2;maxT=road.length/2+30;
if isTrack,maxT=road.length/1.15+45;end
n=ceil(maxT/Ts)+2;state=struct('last',1,'prevNav',[],'mid',2,'speedI',0,'applied',0,'badSince',Inf, ...
    'lastDelta',0,'fixedMemory',[],'fixedIndex',1,'kg',0,'active',true,'why',"TIMEOUT");
if isTrack
    veh=dualtrack.vehicle("shifted",sin(c.road*.0097));par=dualtrack.vector(veh);
    rs=RandStream('mt19937ar','Seed',c.road+job.seed);ey=(2*rand(rs)-1)*.23;h=(2*rand(rs)-1)*.04;
    rs=RandStream('mt19937ar','Seed',3*c.road+job.seed+593);noise=randn(rs,8,n+31);phase=mod(c.road+job.seed,13);
    xy=[.55;ey];state.x=[xy-veh.headerAhead*[cos(h);sin(h)];h;2;0;0;2;2;0;0];
else
    params=init_pfcs18_params();m=params.plant.massModel;par=[m.chassisMass;m.chassisIz;c.tire;c.wn;c.zeta;params.plant.cRr];
    w=wave_force_input(maxT+20,c);h=deg2rad(c.heading_deg);xy=[2;c.ey_m];state.kg=c.loads(1);
    state.x=[xy-lever(state.kg)*[cos(h);sin(h)];h;2;0;0;2./[.6;.6;.35;.35];zeros(7,1);2];
end
state.raw=[xy;h;2;0;0;2;2];scale=1;if ~isTrack,scale=-deg2rad(32)/1.05;end
legacy=ismember(arm,["probe","model","critic"]);fixed=arm=="fixed";
if legacy
    kind="critic";if arm=="model",kind="model";end
    state.policy=ValueTrack(kind,job.seed,path,struct('gain',1,'margin',0));state.policy.learnValue=kind~="model";
elseif fixed
    state.nom=controller_theta_nominal();state.nom.theta0=1.1*state.nom.theta0;
    state.cfg=controller_config();state.cfg.actuatorModel="second";state.cfg.referenceModel="steady_state_blend";
    state.cfg.referenceBlendSpeeds=[.8 2];state.nom.actuator=struct('wn',2.217,'zeta',.565,'offset',0,'rate',state.cfg.rateMax);
    state.cfg.qEy=6.25;state.cfg.qEpsi=7.5;state.cfg.rDu=200;
else
    if arm=="schedule",schedule=road.gates(:,1:4);else,schedule=[];end
    if mode=="legacyReplay"
        state.policy=counterfactual_v2.LegacyForkController(chassis,job.seed,arm,schedule);
    else
        state.policy=counterfactual_v2.Controller(chassis,job.seed,mode=="micro");
    end
end
names={'t','station','ey','heading','x','y','refX','refY','measEy','measHeading','fix','uPrev','uBase','uRL','alpha','command','actual','echoError', ...
    'epsM','epsR','sigma','exc','adv','phase','surprise','lead','transitions','modelUpdates','valueUpdates','reward','value','td','mheValid','rlValid','fallback','mheMs','totalMs','loadKg','fx','fy','v','yaw','leftCmd','rightCmd','actuatorBias','commandRate','latMeas','yawMeas','xMeas','yMeas','psiMeas','vMeas','leftMeas','rightMeas','plantValid'};
trace=nan(n,numel(names));forks=zeros(0,7);events=[40 95];counter=[];
auditNames=cellstr(counterfactual_v2.Controller.auditNames());
audit=nan(n,numel(auditNames));retreatForks=zeros(0,8);retreat=[];lastRetreat=-Inf;
for tick=1:n
    t=(tick-1)*Ts;
    if isTrack && string(c.kind)=="shock" && any(abs(events-t)<1e-8)
        counter=state;counter.policy=copy(state.policy);counter.kg=state.kg;forkStart=t;
    end
    if ~isempty(counter)
        [counter,row]=advance(counter,tick,counter.kg);forks(end+1,:)=[forkStart,t,t-forkStart,row([2,3,16,38])]; %#ok<AGROW>
        if ~counter.active || t-forkStart>=6-1e-9,counter=[];end
    end
    % Offline same-state fork. Arc labels are only used by the experimenter.
    % For disjoint 3.2 s observation windows, look for a drop of >=.25 from
    % a high authority (>=.5) reached in the preceding five ticks of the same arc.
    checkpoint=[];peak=NaN;gidx=0;
    if isTrack && tick>5 && isempty(retreat) && t-lastRetreat>3.2+1e-8
        past=trace(tick-5:tick-1,:);peak=max(past(:,15));
        gidx=find(all(past(:,2)>=road.gates(:,2)' & past(:,2)<road.gates(:,3)',1),1);
        if ~isempty(gidx) && peak>=.5
            checkpoint=state;checkpoint.policy=copy(state.policy);
        end
    end
    [state,trace(tick,:),audit(tick,:)]=advance(state,tick,NaN);
    if ~isempty(checkpoint) && trace(tick,2)>=road.gates(gidx,2) && trace(tick,2)<road.gates(gidx,3) && peak-trace(tick,15)>=.25-1e-9
        retreat=checkpoint;lastRetreat=t;heldPeak=peak;arcNumber=gidx;
    end
    if ~isempty(retreat)
        elapsed=t-lastRetreat;
        if elapsed<1-1e-8,retreat.policy.testAuthority=heldPeak;else,retreat.policy.testAuthority=NaN;end
        [retreat,rr]=advance(retreat,tick,NaN);
        retreatForks(end+1,:)=[lastRetreat,t,arcNumber,heldPeak,trace(tick,3),rr(3),trace(tick,15),rr(15)]; %#ok<AGROW>
        if ~retreat.active || elapsed>=3.2-1e-8,retreat=[];end
    end
    if ~state.active,break;end
end
trace=trace(1:tick,:);audit=audit(1:tick,:);gates=road.gates(:,1:4);reference=road.samples(:,1:5);
if ~isfolder(folder),mkdir(folder);end
result=struct('family',job.family,'scene',job.scene,'seed',job.seed,'arm',job.arm,'stop',state.why, ...
    'mode',mode,'complete',state.why=="END",'ticks',tick,'plannedTurns',size(gates,1),'length',road.length);
save(fullfile(folder,'trajectory.mat'),'trace','names','gates','reference','forks','result','audit','auditNames','retreatForks','-v7');
writelines(string(jsonencode(result)),fullfile(folder,'outcome.json'));
    function L=lever(mass),L=4-(7800*1.4+mass*2.1)/(7800+mass);end
    function [st,z,au]=advance(st,j,override)
        au=nan(1,numel(auditNames));
        time=(j-1)*Ts;raw=st.raw;z=nan(1,numel(names));pos=raw(1:2);
        [st.last,station,ey0,href]=track_project(road,pos,st.last);heading=atan2(sin(raw(3)-href),cos(raw(3)-href));
        refxy=pos-ey0*[-sin(href);cos(href)];
        if abs(ey0)>2 || abs(heading)>pi/2
            if isinf(st.badSince),st.badSince=time;end
        else,st.badSince=Inf;end
        if time-st.badSince>=1-1e-8,st.active=false;st.why="LEFT_PATH";
        elseif station>=road.length-.12 && norm(pos-road.samples(end,2:3)')<2,st.active=false;st.why="END";
        elseif time>=maxT,st.active=false;st.why="TIMEOUT";end
        if isTrack
            [nav,fix]=track_nav(raw,noise(:,j),time,true,phase,st.prevNav);st.prevNav=nav;
        else,nav=raw;fix=true;end
        z(1:11)=[time,station,ey0,heading,pos',refxy',NaN,NaN,fix];z(12)=st.applied;
        if legacy
            timer=tic;d=st.policy.observe(nav);[cmd,lg]=st.policy.choose(time);u=scale*lg(5);a=st.policy.current;
            z([9 10 14 15 27:32 34 35 37])=[a.e a.h u 1 st.policy.transitions st.policy.modelVersion st.policy.valueVersion d(1:3) 1 0 1000*toc(timer)];
            if isTrack,mid=mean(cmd);end
        elseif fixed
            timer=tic;[st.fixedIndex,sm,e0,h0]=track_project(path,nav(1:2),st.fixedIndex);hm=atan2(sin(nav(3)-h0),cos(nav(3)-h0));
            preview=adaptive_shared.LowPriorBaseline.curvature(path,sm+(0:13)'*.2*max(.2,nav(4)));
            delta=scale*(nav(8)-nav(7))/2;fb=struct('e_y',e0,'e_psi',hm,'vy',nav(5)-st.nom.lc*nav(6), ...
                'r',nav(6),'delta',delta,'deltaDot',(delta-st.lastDelta)/.2,'vx',nav(4),'enable',true,'kappaPrev',preview);
            [u,ds,st.fixedMemory]=controller_core_step(fb,st.nom.theta0,st.fixedMemory,st.nom,st.cfg);st.lastDelta=delta;
            z([9 10 13 15 35 37])=[e0 hm u 0 ds.fallbackCode 1000*toc(timer)];
        else
            [u,d]=st.policy.step(nav,path,time);
            if isfield(d,'audit'),au=d.audit;end
            z([9 10 13:15 19:37])=[d.ey d.heading d.uBase d.uRL d.alpha d.epsM d.epsR d.sigma d.exc d.advantage d.phase ...
                d.surprise d.lead d.n d.modelVersion d.valueVersion d.reward d.value d.td d.mheValid d.rlValid d.fallback d.baseMs d.totalMs];
            if isTrack
                st.speedI=max(-.24,min(.55,st.speedI+.045*(2-nav(4))));want=2+.48*(2-nav(4))+st.speedI;
                mid=max(1.3,min(2.7,st.mid+max(-.09,min(.09,want-st.mid))));st.mid=mid;
            end
        end
        z(16)=u;z(17)=scale*(raw(8)-raw(7))/2;z(41:42)=raw([4 6]);z(46)=u-st.applied;st.applied=u;
        z(47:54)=[nav(5) nav(6) nav(1:4)' nav(7:8)'];duration=Ts*double(st.active);
        if isTrack
            field=track_field(time,st.x(1:2),"adverse",road);
            if string(c.kind)=="shock",field(7)=200+1900*double(time>=40&&time<95);end
            if isfinite(override),field(7)=override;end
            cmd=[mid-u;mid+u];[nx,nraw,echo]=dualtrack_step(st.x,cmd,field,par,duration,.01);
            z(18)=max(abs(echo(9:10)-cmd));z(43:44)=cmd;st.kg=field(7);valid=all(isfinite(nx));
        else
            q=min(1,time/maxT);loadPhase=q;sidePhase=q;
            if isfield(c,'load_ramp_s')
                loadPhase=min(1,time/c.load_ramp_s);
                sidePhase=mod(time,c.side_cycle_s)/c.side_cycle_s;
            end
            kg=interp1(c.load_fraction,c.loads,loadPhase);
            fy=interp1(c.side_fraction,c.side_values,sidePhase);
            fx=interp1(w(:,1),w(:,2),time);move=lever(st.kg)-lever(kg);
            st.x(1:2)=st.x(1:2)+move*[cos(st.x(3));sin(st.x(3))];st.x(5)=st.x(5)+move*st.x(6);st.kg=kg;
            bias=deg2rad(c.offset_deg);effective=max(-deg2rad(33),min(deg2rad(33),u+bias));
            input=[effective;2;fx;fy;0;1;1;.64;.64];[nx,nraw,echo]=fleet_wheel_step(st.x,input,par,kg,duration,.002);
            z(18)=abs(echo(2)-effective);z(39:40)=[fx fy];z(45)=bias;valid=logical(echo(5))&&all(isfinite(nx));
        end
        z(38)=st.kg;z(55)=valid;st.raw=nraw;st.x=nx;if ~valid,st.active=false;st.why="PLANT_INVALID";end
    end
end
