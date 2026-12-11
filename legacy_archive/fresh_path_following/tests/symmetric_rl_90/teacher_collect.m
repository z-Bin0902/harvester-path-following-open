function teacher_collect(file)
job=jsondecode(fileread(file)); root=char(job.root); out=char(job.out);
code=fullfile(root,'tests','symmetric_rl_90');
addpath(root,fullfile(root,'src'),code,fullfile(root,'tests','mpc_confirm_c1'),fullfile(root,'tests','symmetry_followup_20261127'));
assert(strcmp(which('anmpc_sfun'),fullfile(pwd,'anmpc_sfun.m')));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
w=load(fullfile(root,'results','rl_bc_coverage_r4_20261112','bc_M_s04','bc_policy.mat'),'policy');
sym=candidate_mirror(w.policy);
z=load(fullfile(root,'results','mpc_confirm_c1_20261028','matrix','mpg_k0_s06','predeclared.mat'),'declaration');
dec=z.declaration; assert(strcmpi(dec.arm,'mpg'));
global PF_TRAIN_STUDENT
raw=init_pfcs18_params(); raw.plant.Calpha0=raw.plant.Calpha0*1.1;
for k=1:numel(job.cases)
    c=job.cases(k); dir=fullfile(out,'runs',c.id); if ~isfolder(dir), mkdir(dir); end
    if isfile(fullfile(dir,'ok.json')), continue; end
    PF_TRAIN_STUDENT=struct('enabled',~strcmp(c.behavior,'teacher'),'policy',w.policy);
    if strcmp(c.behavior,'projected'), PF_TRAIN_STUDENT.policy=sym; end
    path=reference_path_library("turn_"+string(c.side),struct('radius',c.radius,'arcAngle',pi/2,'leadIn',c.lead_in,'leadOut',c.lead_out));
    init=dec.initial_errors; init.ey=c.ey; init.ePsi=deg2rad(c.epsi);
    dur=path.totalLength+30;
    fo=struct('time_s',[0;1;dur],'lateral_force_n',[0;0;0],'application_height_m',1);
    v=pfcs_mismatch_plant("constant_load_force_test",raw,0,0,fo);
    fixed_mpc_scenario_runner('reset');
    fprintf('BEGIN %s\n',c.id);
    r=fixed_mpc_scenario_runner(path,1,"variant","SENS-IDEAL-SYNC",c.seed,init,struct(),dur, ...
        dec.run_context,dec.shadow,v);
    assert(strcmp(r.execution_status,'COMPLETED'),'Run failed: %s',jsonencode(r.termination));
    assert(r.meta.truth_isolation_wiring_verified);
    assert(strcmp(r.termination.logical_reason,'PATH_END_REACHED'),'Logical end: %s',r.termination.logical_reason);
    save(fullfile(dir,'run.mat'),'r','c','-v7.3');
    [t,i]=unique(double(r.logs.controller.t(:)),'last'); ok=t<r.termination.logical_time_s-1e-8;
    t=t(ok); i=i(ok); d=r.logs.controller.values(i,:);
    s=align(r.logs.sensor,t); applied=align(r.logs.applied,t);
    p=PF_TRAIN_STUDENT.policy; prevU=0; prevD=0; prevOk=false; state=[];
    vals=zeros(numel(t),21);
    for j=1:numel(t)
        [x,ref,state,enabled]=rl_td3_preview_observation(s(j,:)',path,state,r.refCfg,p.cfg,prevU,prevD,prevOk);
        assert(enabled && ref.refValid>.5 && abs(ref.ey-d(j,1))<1e-7);
        y=(d(j,13)-prevU)/p.cfg.action_step_rad;
        if ~PF_TRAIN_STUDENT.enabled
            assert(abs(applied(j)-d(j,13))<1e-9);
        else
            a=double(extractdata(predict(p.actor,dlarray(single(x),'CB'))));
            reconstructed=rl_td3_preview_action(a,prevU,p.cfg);
            assert(abs(applied(j)-reconstructed)<1.e-6,'Student action not applied');
        end
        valid=d(j,5)>.5 && d(j,11)>.5 && d(j,7)>0 && d(j,30)==0 && d(j,10)<.5;
        if valid, assert(abs(y)<=1.000003,'Infeasible label'); end
        vals(j,:)=[t(j),x(:)',y,prevU,applied(j),d(j,13),d(j,7),d(j,30),valid,d(j,1)];
        prevU=applied(j); prevD=s(j,8); prevOk=enabled;
    end
    hdr=["t_s","x"+(1:12),"label","prev_u","applied_u","proposal_u","exitflag","fallback","valid","ey_m"];
    tab=array2table(vals,'VariableNames',cellstr(hdr));
    writetable(tab,fullfile(dir,'ticks.csv'));
    info=struct('case',c,'rows',height(tab),'valid',sum(tab.valid),'dropped',sum(~tab.valid),'max_abs_ey',max(abs(tab.ey_m)),...
        'max_teacher_applied_difference_rad',max(abs(tab.proposal_u-tab.applied_u)));
    fid=fopen(fullfile(dir,'ok.json'),'w');fprintf(fid,'%s',jsonencode(info));fclose(fid);
    fprintf('FINISH %s valid=%d/%d\n',c.id,info.valid,info.rows);
end
end

function v=align(log,t)
[st,ix]=unique(double(log.t(:)),'last');
v=interp1(st,double(log.values(ix,:)),t,'previous','extrap');
end
