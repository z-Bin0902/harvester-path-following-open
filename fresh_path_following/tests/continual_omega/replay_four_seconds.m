function replay_four_seconds(root,study,method)
% Rebuild generation at exactly 4 s from the original first route, checking every action.
addpath(root,fullfile(root,'src'),fullfile(root,'tests','online_omega_bends'), ...
    fullfile(root,'tests','fast_online_omega'),fullfile(root,'tests','fast_online_omega','course'), ...
    fullfile(root,'tests','continual_omega'),fullfile(root,'tests','continual_omega','forecast'),fullfile(study,'runtime'),'-begin');
p=jsondecode(fileread(fullfile(study,'protocol.json')));
ref=reference_config();limit=controller_config();sensor=sensor_config("SENS-IDEAL-SYNC");
c=struct('Ts',ref.Ts,'action_upper_rad',limit.uMax,'action_rate_limit_rad_s',limit.rateMax, ...
    'action_step_rad',ref.Ts*limit.rateMax,'velocity_to_control_point_m',ref.controlPointX-sensor.xRef, ...
    'scale',struct('ey_m',ref.eyMax,'epsi_rad',ref.ePsiSuspect,'vx_m_s',2,'vy_m_s',1,'yaw_rate_rad_s',1, ...
    'delta_rad',limit.uMax,'kappa_m_inv',ref.kappaMagMax));
for seed=p.seeds(:)'
    from=fullfile(study,'runs','train',method,num2str(seed),'route01');
    l=load(fullfile(from,'run.mat'),'r','ticks','job');
    job=l.job; cfg=p.learner;
    if isfield(job,'stride'),cfg.stride=job.stride;cfg.probe_end=job.probe_end;end
    agent=ForecastOmega(c,cfg,job,readmatrix(fullfile(from,'segments.csv')),22);
    trace=l.r.logs.policy_trace;
    [times,idx]=unique(trace.t(:),'last');
    for k=1:21
        row=l.ticks(k,:); m=find(abs(times-row(1))<1e-8,1);
        assert(~isempty(m));z=trace.values(idx(m),1:22)';
        a=agent.request(row(1),z,row(2),row(3),logical(row(14)),1,row(6),0);
        assert(abs(a-row(8))<1e-8 && agent.version==row(11));
        agent.issued(row(1),row(9));
    end
    checkpoint=agent.checkpointAt(21);assert(checkpoint.exposure==20);
    dest=fullfile(study,'prefix',method,num2str(seed));if ~isfolder(dest),mkdir(dest);end
    save(fullfile(dest,'step20.mat'),'checkpoint','-v7');
    bend_json(fullfile(dest,'replay.json'),struct('physical_steps',20,'stop_s',4, ...
        'versions',checkpoint.version,'checked_actions',21,'source',from));
end
end
