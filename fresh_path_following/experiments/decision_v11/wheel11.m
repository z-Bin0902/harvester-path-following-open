function result=wheel11(job,folder)
% Truth stays on this side of the sensor boundary and is used for physics and scoring.
c=job.case;road=shared_road(c);path=struct('samples',road.samples,'spacing',road.spacing);
arm=string(job.mode);Ts=.2;maxT=road.length/2+30;
n=ceil(maxT/Ts)+2;state=struct('last',1,'prevNav',[],'mid',2,'speedI',0,'applied',0,'badSince',Inf, ...
    'lastDelta',0,'fixedMemory',[],'fixedIndex',1,'kg',0,'active',true,'why',"TIMEOUT");
rs=RandStream('mt19937ar','Seed',c.seed+job.seed);noise=randn(rs,8,n);
    params=init_pfcs18_params();m=params.plant.massModel;par=[m.chassisMass;m.chassisIz;c.tire;c.wn;c.zeta;params.plant.cRr];
    w=wave_force_input(maxT+20,c);h=deg2rad(c.heading_deg);xy=[2;c.ey_m];state.kg=c.loads(1);
    state.x=[xy-lever(state.kg)*[cos(h);sin(h)];h;2;0;0;2./[.6;.6;.35;.35];zeros(7,1);2];
state.raw=[xy;h;2;0;0;2;2];scale=-deg2rad(32)/1.05;
fixed=arm=="fixed";mhe=arm=="mhe";
limits=struct('command_max_rad',deg2rad(32),'command_increment_max_rad',deg2rad(3.2));
if mhe
    state.base=adaptive_shared.LowPriorBaseline("wheeled");
elseif fixed
    state.nom=controller_theta_nominal();state.nom.theta0=1.1*state.nom.theta0;
    state.cfg=controller_config();state.cfg.actuatorModel="second";state.cfg.referenceModel="steady_state_blend";
    state.cfg.referenceBlendSpeeds=[.8 2];state.nom.actuator=struct('wn',2.217,'zeta',.565,'offset',0,'rate',state.cfg.rateMax);
    state.cfg.qEy=6.25;state.cfg.qEpsi=7.5;state.cfg.rDu=200;
else
    state.rl=joint11.Wheel(job.seed,path,"adaptive");
    state.rl.learnValue=arm~="rlmodel";
end
names={'t','station','ey','heading','x','y','refX','refY','measEy','measHeading','fix','uPrev','uBase','uRL','alpha','command','actual','echoError', ...
    'epsM','epsR','sigma','exc','adv','phase','surprise','lead','transitions','modelUpdates','valueUpdates','reward','value','td','mheValid','rlValid','fallback','mheMs','totalMs','loadKg','fx','fy','v','yaw','leftCmd','rightCmd','actuatorBias','commandRate','latMeas','yawMeas','xMeas','yMeas','psiMeas','vMeas','leftMeas','rightMeas','plantValid'};
trace=nan(n,numel(names));paramsLog=nan(n,44);rawNav=nan(n,8);
for tick=1:n
    rawNav(tick,:)=state.raw';
    [state,trace(tick,:)]=advance(state,tick);
    if ~fixed && ~mhe
        learner=state.rl;
        paramsLog(tick,[1:34 37:44])=[learner.model(:)' learner.weights(:)' learner.speedFit(:)'];
    end
    if ~state.active,break;end
end
paramsLog=paramsLog(1:tick,:);rawNav=rawNav(1:tick,:);noise=noise(:,1:tick)';
trace=trace(1:tick,:);gates=road.gates(:,1:4);reference=road.samples(:,1:5);
if ~isfolder(folder),mkdir(folder);end
result=struct('cohort','wheel','route',c.seed,'mode',arm,'family','E1','scene',job.scene,'seed',job.seed,'arm',job.mode,'stop',state.why, ...
    'complete',state.why=="END",'ticks',tick,'plannedTurns',size(gates,1),'length',road.length);
save(fullfile(folder,'trajectory.mat'),'trace','names','gates','reference','paramsLog','job','rawNav','noise','result','-v7');
writelines(string(jsonencode(result)),fullfile(folder,'outcome.json'));
    function L=lever(mass),L=4-(7800*1.4+mass*2.1)/(7800+mass);end
    function [st,z]=advance(st,j)
        time=(j-1)*Ts;raw=st.raw;z=nan(1,numel(names));pos=raw(1:2);
        [st.last,station,ey0,href]=track_project(road,pos,st.last);heading=atan2(sin(raw(3)-href),cos(raw(3)-href));
        refxy=pos-ey0*[-sin(href);cos(href)];
        if abs(ey0)>2 || abs(heading)>pi/2
            if isinf(st.badSince),st.badSince=time;end
        else,st.badSince=Inf;end
        if time-st.badSince>=1-1e-8,st.active=false;st.why="LEFT_PATH";
        elseif station>=road.length-.12 && norm(pos-road.samples(end,2:3)')<2,st.active=false;st.why="END";
        elseif time>=maxT,st.active=false;st.why="TIMEOUT";end
        % Equivalent channels represent a single measured axle angle. Their
        % common component is the same longitudinal measurement, not slip.
        [nav,fix]=track_nav(raw,noise(:,j),time,false,0,[]);
        proxy=.5*(raw(8)-raw(7))+.004*noise(7,j);
        nav(7:8)=nav(4)+[-proxy;proxy];
        z(1:11)=[time,station,ey0,heading,pos',refxy',NaN,NaN,fix];z(12)=st.applied;
        if mhe
            timer=tic;
            [st.fixedIndex,sm,e0,h0]=track_project(path,nav(1:2),st.fixedIndex);
            hm=atan2(sin(nav(3)-h0),cos(nav(3)-h0));
            a=struct('s',sm,'e',e0,'h',hm,'v',nav(4),'z',[nav(6);nav(5);proxy],...
                'k',adaptive_shared.LowPriorBaseline.curvature(path,sm+(0:38)'*.2*max(.2,nav(4))));
            st.base.observe(nav,a,st.applied,path);
            [u,epsM,ok]=st.base.propose(a,limits);st.base.commitApplied(u,a);
            z([9 10 13 15 19 33 35 36 37])=[e0 hm u 0 epsM ok st.base.fallback st.base.solveMs 1000*toc(timer)];
        elseif fixed
            timer=tic;[st.fixedIndex,sm,e0,h0]=track_project(path,nav(1:2),st.fixedIndex);hm=atan2(sin(nav(3)-h0),cos(nav(3)-h0));
            preview=adaptive_shared.LowPriorBaseline.curvature(path,sm+(0:13)'*.2*max(.2,nav(4)));
            delta=scale*(nav(8)-nav(7))/2;fb=struct('e_y',e0,'e_psi',hm,'vy',nav(5)-st.nom.lc*nav(6), ...
                'r',nav(6),'delta',delta,'deltaDot',(delta-st.lastDelta)/.2,'vx',nav(4),'enable',true,'kappaPrev',preview);
            [u,ds,st.fixedMemory]=controller_core_step(fb,st.nom.theta0,st.fixedMemory,st.nom,st.cfg);st.lastDelta=delta;
            u=max(-deg2rad(32),min(deg2rad(32),st.applied+max(-deg2rad(3.2),min(deg2rad(3.2),u-st.applied))));
            z([9 10 13 15 35 37])=[e0 hm u 0 ds.fallbackCode 1000*toc(timer)];
        else
            timer=tic;rl=st.rl;rl.learning=arm~="rlhold" || j-1<=300;
            a=rl.observe(nav,st.applied);[u,ok]=rl.propose(time);rl.commitApplied(u);
            z([9 10 14 15 27:32 34 35 37])=[a.e a.h u 1 rl.transitions rl.modelVersion rl.valueVersion ...
               rl.ledger(1:3) ok 0 1000*toc(timer)];
        end
        assert(abs(u-st.applied)<=deg2rad(3.2)+1e-10 && abs(u)<=deg2rad(32)+1e-10);
        z(16)=u;z(17)=scale*(raw(8)-raw(7))/2;z(41:42)=raw([4 6]);z(46)=u-st.applied;st.applied=u;
        z(47:54)=[nav(5) nav(6) nav(1:4)' nav(7:8)'];duration=Ts*double(st.active);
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
        z(38)=st.kg;z(55)=valid;st.raw=nraw;st.x=nx;if ~valid,st.active=false;st.why="PLANT_INVALID";end
    end
end
