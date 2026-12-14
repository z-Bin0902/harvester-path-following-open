function result=fork_trial(job,folder,source)
% Paired evaluation. Only this driver may see truth, load events and ground.
% Plant, field, noise, start, clock and measurement projection follow normal_trial.
mode=string(job.mode);variant=string(job.variant);
bare=variant=="fixed" || variant=="mhe";
legacy=ismember(variant,["online","half","freeze10","freeze60"]);
research=~bare && ~legacy;
pattern=char(job.pattern);cycling=~strcmp(pattern,'mix');
if cycling,road=cycle_route(job.route);else,road=track_route(job.route,6);end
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
    cuts=gates([3,5],1)+1.6;changes=[Inf Inf];
    fields=[zone(pattern(1)),zone(pattern(2)),zone(pattern(3))];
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
else
    if research
        state.policy=capacity_v4.Policy(job.seed,variant);
        state.policy.stopResponse=job.stopResponse;
        state.policy.stopValue=job.stopValue;
        state.policy.refNom=job.refNom;
        if ~strcmp(job.rule,'v4')
            state.policy.rl=memory_v5.Learner(job.seed,path,job.rule);
        end
    else
        state.policy=counterfactual_v2.Controller("dualtrack",job.seed,false);
    end
end
names={'t','station','ey','heading','x','y','refX','refY','measEy','measHeading','fix','uPrev','uBase','uRL','alpha','command','actual','echoError',...
    'epsM','epsR','sigma','exc','adv','phase','surprise','lead','transitions','modelUpdates','valueUpdates','reward','value','td','mheValid','rlValid','fallback','mheMs','totalMs','loadKg','fx','fy','v','yaw','leftCmd','rightCmd','actuatorBias','commandRate','latMeas','yawMeas','xMeas','yMeas','psiMeas','vMeas','leftMeas','rightMeas','plantValid',...
    'kMeas','proposal','override','guardEligible','guardStart','learning','controlMs'};
% Copy the state AFTER the common command at the switch. New response first
% becomes measurable one tick later. Do not read any later row for fitting.
orig=load(source);hist=orig.trace;cols=setdiff(1:62,[36 37 62]);
assert(isequaln(orig.noise,noise(:,1:size(hist,1))') && isequal(orig.gates,gates));
if ~isfolder(folder),mkdir(folder);end
starts=round(double(orig.result.change_s)*5)+1;
for tick=1:max(starts)
    [state,t0,~]=advance(state,tick);
    assert(isequaln(t0(cols),hist(tick,cols)));
    lr=state.policy.rl;assert(isequaln([lr.model(:)' lr.weights(:)' state.policy.base.trackFit(:)' lr.speedFit(:)'],orig.paramsLog(tick,:)));
    if any(tick==starts)
        phaseNo=find(tick==starts);turn=1+phaseNo*2;g=gates(turn,:);
        assert(t0(2)>=g(1) && t0(2)<g(2));startX=state.x;
        choices=["live","read","fixed","write"];
        if phaseNo==2,choices(end+1)="recent";end
        for a=1:numel(choices)
            label=choices(a);st=state;st.policy=copy(state.policy);pol=st.policy;obj=pol.rl;
            assert(isequal(obj.C,lr.C) && isequal(st.x,startX));
            if label=="read",obj.holdFast=true;end
            if label=="fixed",obj.holdAll=true;end
            if label=="write" || label=="recent"
                lo=1;
                if label=="recent",lo=tick-300;assert(lo>=starts(1));end
                h=hist(lo:tick,:);z0=[h(:,48) h(:,47) (h(:,54)-h(:,53))*.5];
                x0=[z0(1:end-1,:) h(1:end-1,[16,12]) ones(size(h,1)-1,1)];
                sl=tanh((mean(h(1:end-1,53:54),2)-h(1:end-1,52))/.25);
                f=[x0 x0.*sl];prior=blkdiag(obj.firstGram,diag([.05 .05 .05 .05 .05 .5]));
                obj.C=(f'*f+prior)\(f'*diff(z0));
            end
            stored=obj.C;Z=nan(360,62);Q=nan(360,34);exitAt=Inf;
            Z(1,:)=t0;Q(1,:)=[lr.model(:)' lr.weights(:)'];
            for j0=2:360
                [st,Z(j0,:),~]=advance(st,tick+j0-1);
                Q(j0,:)=[obj.model(:)' obj.weights(:)'];
                if Z(j0,2)>=g(4),exitAt=min(exitAt,j0);end
                if ~st.active || j0>=exitAt+30,break;end
            end
            Z=Z(1:j0,:);Q=Q(1:j0,:);assert(isequaln(Z(2,1:12),hist(tick+1,1:12)));
            if label=="live"
                assert(isequaln(Z(:,cols),hist(tick:tick+j0-1,cols)));
                assert(isequaln(Q,orig.paramsLog(tick:tick+j0-1,1:34)));
            end
            assert(isequal(obj.C,stored));
            save(fullfile(folder,"turn"+string(turn)+"_"+label+".mat"),'tick','Z','Q','g','turn','names','stored','startX','-v7')
        end
    end
end
result=struct('verified',true,'prefix',tick);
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
        controlled=nav(4);
        if research,controlled=controlled+st.policy.speedBias;end
        st.holdI=job.anti && ((nav(7)+nav(8))*.5-nav(4)>.18 || abs(u)>.92) && nav(4)<target;
        if ~st.holdI,st.speedI=max(-.24,min(.55,st.speedI+.045*(target-controlled)));end
        want=target+.48*(target-controlled)+st.speedI;
        mid=max(1.3,min(2.7,st.mid+max(-.09,min(.09,want-st.mid))));st.mid=mid;
        z(16)=u;z(17)=(raw(8)-raw(7))/2;z(41:42)=raw([4 6]);z(46)=u-st.applied;st.applied=u;
        z(47:54)=[nav(5) nav(6) nav(1:4)' nav(7:8)'];duration=Ts*double(st.active);
        if cycling
            field=fields(:,1+sum(station>=cuts));
        else
        field=track_field(time,st.x(1:2),"adverse",road);
        field(7)=200+1900*double(j-1>=changes(1)&&j-1<changes(2));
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
