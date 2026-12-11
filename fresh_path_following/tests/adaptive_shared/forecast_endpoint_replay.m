function result=forecast_endpoint_replay(out)
% Replay the alpha=1 branch and the originally archived ForecastOmega on the
% same measurements and actually applied past actions. No model is trained off-line.
root=setup_adaptive_shared(); archive=root;
if ~isfolder(fullfile(archive,'tests','continual_omega','forecast'))
    archive=fullfile(fileparts(root),'legacy_archive','fresh_path_following');
end
addpath(fullfile(archive,'src'),'-end');
for dir=["tests/continual_omega/forecast","tests/continual_omega","tests/fast_online_omega/course","tests/fast_online_omega"]
    addpath(fullfile(archive,dir));
end
cache=fullfile(tempdir,'harvester_adaptive_shared',computer('arch'));addpath(cache);
runtime=fullfile(archive,'results','continual_omega_20261208','early_probe','runtime');
if ~isfile(fullfile(cache,['forecast_rollout.' mexext]))
    source=fullfile(runtime,'forecast_rollout.cpp');
    if ismac && strcmp(computer('arch'),'maca64')
        shell=fullfile(archive,'tests','dualtrack_value','build_macos.sh');
        quote=@(v) string([char(39) strrep(char(v),char(39),char([39 34 39 34 39])) char(39)]);
        [s,msg]=system(strjoin(["sh",quote(shell),quote(matlabroot),quote(source),quote(fullfile(cache,['forecast_rollout.' mexext]))]," "));assert(s==0,'%s',msg);
    else,mex('-R2018a','-outdir',cache,'-output','forecast_rollout',source);end
end
P=jsondecode(fileread(fullfile(root,'tests','adaptive_shared','protocol.json')));
batch=jsondecode(fileread(fullfile(archive,'results','continual_omega_20261208','replication','protocol.json')));
% These code paths decode physical signals before fitting; unit scales make
% the replay independent of PPO weights, including on a machine without DL Toolbox.
config=struct('Ts',.2,'action_step_rad',deg2rad(3.2),'action_upper_rad',deg2rad(32),'action_lower_rad',-deg2rad(32), ...
    'velocity_to_control_point_m',0,'scale',struct('vx_m_s',1,'epsi_rad',1,'delta_rad',1,'yaw_rate_rad_s',1,'vy_m_s',1,'kappa_m_inv',1));
records={};ncase=0;
for job=P.jobs(:)'
    if string(job.family)~="E1" || string(job.arm)~="one",continue;end
    j=job;rr=load(fullfile(out,'runs','E1',j.scene,num2str(j.seed),'one','trajectory.mat'));T=array2table(rr.trace,'VariableNames',rr.names);
    p=reference_path_library('compound_omega',j.case.geometry);g=p.segments;segments=[[g.s0]',[g.length]',[g.kappa0]',[g.kappa1]'];
    path=struct('samples',rr.reference,'spacing',.04);n=height(T);
    opt=batch.fixed_policy;opt.chain_seed=j.seed;opt.parent='';opt.rule='online';opt.budget=Inf;
    spec=batch.learner;spec.stride=5;spec.probe_end=2;
    model=ForecastOmega(config,spec,opt,segments,n+2);copyBranch=adaptive_shared.ShadowValueRL("wheeled",j.seed,path);
    errs=zeros(n,2);first=NaN;
    for k=1:n
        nav=[T.xMeas(k);T.yMeas(k);T.psiMeas(k);T.vMeas(k);T.latMeas(k);T.yawMeas(k);T.leftMeas(k);T.rightMeas(k)];
        a=copyBranch.observe(nav,T.uPrev(k));own=copyBranch.propose(T.t(k));copyBranch.commitApplied(T.command(k));
        delta=-deg2rad(32)/1.05*(nav(8)-nav(7))/2;
        obs=[a.e;a.h;a.v;nav(5);nav(6);delta;a.k(1);0;0;a.k(2:14)];
        request=model.request(T.t(k),obs,a.s,a.e,true,1,T.uPrev(k),0);
        original=rl_td3_preview_action(request,T.uPrev(k),config);
        % Force identical realized histories before comparing next-tick proposals.
        model.issued(T.t(k),T.command(k));model.commit(T.t(k));
        errs(k,:)=[abs(own-T.uRL(k)),abs(original-T.uRL(k))];if isnan(first)&&errs(k,2)>1e-14,first=T.t(k);end
    end
    ncase=ncase+1;records{ncase}=struct('scene',j.scene,'seed',j.seed,'ticks',n,'newStandaloneMax',max(errs(:,1)), ...
        'archivedForecastMax',max(errs(:,2)),'firstDifference_s',first); %#ok<AGROW>
end
result=[records{:}];assert(numel(result)==24);writetable(struct2table(result),fullfile(out,'forecast_endpoint.csv'));
end
