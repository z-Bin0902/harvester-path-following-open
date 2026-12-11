function check_value_replay()
% Recreate all four policies with the public factory, from recorded sensors alone.
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
out=fullfile(root,'results','dualtrack_value_20261208');p=jsondecode(fileread(fullfile(out,'protocol.json')));
g=p.new_roads(1);seed=p.new_seeds(1);tag=sprintf('r%d_6',g);
ref=load(fullfile(out,'roads',tag,'route.mat'),'route');report=[];
for arm=string(p.arms(:))'
    raw=load(fullfile(out,'runs','new',tag,'adverse',arm,num2str(seed),'run.mat'),'record');r=raw.record;
    [step,learner]=create_dualtrack_value_controller(ref.route,seed,arm);
    maximum=0;rewardError=0;previous=[0;0];refIndex=1;
    for j=1:numel(r.t)
        nav=r.measured(j,:)';[cmd,log]=step(nav,r.t(j));actual=[cmd' log.tracking log.learning log.planning];
        expected=[r.cmd(j,:) r.policyLog(j,:) r.learnLog(j,:)];
        assert(isequal(isnan(actual),isnan(expected)));valid=isfinite(expected);
        maximum=max(maximum,max(abs(expected(valid)-actual(valid))));
        if j>1
            [refIndex,s,e,head]=track_project(learner.path,nav(1:2),refIndex);
            k=interp1(learner.path.samples(:,1),learner.path.samples(:,5),s,'linear',0);
            h=atan2(sin(nav(3)-head),cos(nav(3)-head));
            de=nav(4)*sin(h)+nav(5)*cos(h);
            cost=25*(1+2*min(1,k*k/.0324))*e*e+.18*h*h+2*de*de+10*((previous(2)-previous(1))*.5585053606/1.05)^2;
            rewardError=max(rewardError,abs(cost+r.learnLog(j,1)));
        end
        previous=[previous(2);(cmd(2)-cmd(1))/2];
    end
    assert(maximum<1e-10 && rewardError<1e-8);
    report=[report;struct('arm',char(arm),'ticks',numel(r.t),'maximum_replay_difference',maximum, ...
             'maximum_measured_stage_cost_difference',rewardError)]; %#ok<AGROW>
end
fp=fopen(fullfile(out,'sensor_replay.json'),'w');assert(fp>=0);guard=onCleanup(@()fclose(fp));
fprintf(fp,'%s\n',jsonencode(report,'PrettyPrint',true));
end
