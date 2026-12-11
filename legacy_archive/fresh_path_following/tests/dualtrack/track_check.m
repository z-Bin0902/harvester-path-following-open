function track_check(mode,root,out,policy)
if strcmp(mode,'physics')
    p=dualtrack.vehicle();p.tauRight=p.tauLeft;p.cgForward=0;par=dualtrack.vector(p);
    field=[.73;.73;.45;.032;0;0;0;0];x0=zeros(10,1);
    z=roll(x0,[0;0],field,.01);straight=roll(x0,[2;2],field,.01);
    left=roll(x0,[1.55;2.45],field,.01);right=roll(x0,[2.45;1.55],field,.01);
    finer=roll(x0,[1.55;2.45],field,.005);
    soft=field;soft(1:3)=[.23;.27;.23];mud=roll(x0,[1.55;2.45],soft,.01);
    mirrored=right.*[1;-1;-1;1;-1;-1;1;1;1;1];
    zero=max(abs(z));cross=max(abs(straight([2,3,5,6])));sym=max(abs(left(1:6)-mirrored(1:6)));
    delta=norm(left(1:2)-finer(1:2));assert(zero<1e-12 && straight(1)>5 && cross<1e-10 && sym<1e-9);
    assert(left(3)>.1 && delta<.015 && abs(left(6)-mud(6))>.002);
    result=struct('rest_max',zero,'equal_drive_cross_motion',cross,'mirrored_motion_max',sym, ...
       'left_yaw_rad',left(3),'right_yaw_rad',right(3),'firm_yaw_rate',left(6),'soft_yaw_rate',mud(6), ...
       'half_step_position_difference_m',delta);
else
    result=struct('causalReplay',[],'simulink',[]);
    for arm=["online","freeze20","io","io20","geometry"]
        tag='r17333_6';folder=fullfile(out,'runs',tag,'adverse',char(arm),'34123');
        raw=load(fullfile(folder,'run.mat'));r=raw.record;
        route=load(fullfile(out,'roads',tag,'route.mat'));rr=route.route;
        public=struct('samples',rr.samples,'spacing',rr.spacing,'segments',rr.segments);
        fresh=TrackController(arm,r.seed,public,numel(r.t)+2,policy);err=0;
        for k=1:numel(r.t)
            [cmd,log]=fresh.step(r.measured(k,:)',r.t(k));
            err=max([err;abs(cmd-r.cmd(k,:)');abs(log(:)-r.policyLog(k,:)')]);
        end
        assert(err<1e-11);result.causalReplay=[result.causalReplay;struct('arm',char(arm),'ticks',numel(r.t),'maxDifference',err)];
    end
    name='DualTrackHarvester';load_system(fullfile(root,'models',[name '.slx']));closer=onCleanup(@()close_system(name,0));
    for env=["base","adverse"]
        file=fullfile(out,'runs','r17333_6',char(env),'online','34123','run.mat');
        raw=load(file);r=raw.record;inp=Simulink.SimulationInput(name);
        inp=inp.setVariable('vehicleVector',dualtrack.vector(r.vehicle),'Workspace',name);
        inp=inp.setVariable('initialState',r.initial,'Workspace',name);
        inp=inp.setVariable('trackInputs',[r.t,r.cmd],'Workspace',name);
        inp=inp.setVariable('fieldInputs',[r.t,r.field],'Workspace',name);
        inp=inp.setModelParameter('StopTime',num2str(r.t(end),17));simulated=sim(inp);
        target={r.state,r.rawNav,r.contact};diffs=zeros(1,3);
        for col=1:3
            series=simulated.yout.getElement(col).Values;
            assert(numel(series.Time)==numel(r.t) && max(abs(series.Time(:)-r.t))<1e-8);
            a=squeeze(series.Data);if size(a,1)~=numel(r.t),a=a';end
            diffs(col)=max(abs(a-target{col}),[],'all');
        end
        assert(max(diffs)<1e-7,'Simulink replay discrepancy %.11g',max(diffs));
        result.simulink=[result.simulink;struct('case',char(env),'ticks',numel(r.t),'maxStateNavigationContactDifference',diffs)];
    end
end
fp=fopen(fullfile(out,[char(mode) '_check.json']),'w');assert(fp>=0);guard=onCleanup(@()fclose(fp));fprintf(fp,'%s\n',jsonencode(result,'PrettyPrint',true));
    function x=roll(x,act,fieldVec,h)
        for zc=1:30
            [x,~,d]=dualtrack_step(x,act,fieldVec,par,.2,h);assert(d(7)<=1+1e-12);
        end
    end
end
