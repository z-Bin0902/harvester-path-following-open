function report=preflight_input_curvature(root,out)
%PREFLIGHT_INPUT_CURVATURE Zero-optimization checks of the opt-in input semantics.
% Legacy equivalence is checked against the frozen pre-change model source.
root=char(root); out=char(out); dest=fullfile(out,'preflight');
if ~isfolder(dest), mkdir(dest); end
assert(~isfile(fullfile(dest,'summary.json')),'Preflight cannot be repeated.');
addpath(root,fullfile(root,'src'));
report=struct('passed',false,'optimization_calls',0,'vehicle_trajectories',0, ...
    'checks',strings(0,1),'failure',"",'max_errors',struct());
tmp=tempname; mkdir(tmp); cleanupTmp=onCleanup(@()rmdir(tmp,'s'));
try
    for name=["mhe_joint_model","mhe_joint_solve","mhe_joint_runtime", ...
            "mhe_joint_interval_input","mhe_joint_kappa_stage","mhe_joint_curvature_mode"]
        assert(strcmp(which(char(name)),fullfile(root,'src',char(name+".m"))),char(name));
    end
    mark('production_functions_resolve_from_src');
    % Frozen legacy model under a private name.
    before=fullfile(out,'source_before','mhe_joint_model.m');
    txt=fileread(before);
    txt=regexprep(txt,'function \[next, J\] = mhe_joint_model\(', ...
        'function [next, J] = legacy_mhe_joint_model(','once');
    fid=fopen(fullfile(tmp,'legacy_mhe_joint_model.m'),'w'); fprintf(fid,'%s',txt); fclose(fid);
    addpath(tmp);
    p=init_pfcs18_params(); [nom,~]=anmpc_nominal_model(p);
    ac=anmpc_config(); sc=sensor_config("SENS-IDEAL-SYNC");
    cfg=mhe_joint_config(nom,ac,sc);
    assert(~isfield(cfg,'inputReconstruction') && ~isfield(cfg,'curvatureReconstruction') && ...
        ~isfield(cfg,'publishedState') && cfg.arrivalPenaltyMode=="joint");
    assert(~mhe_joint_curvature_mode(cfg));
    mark('default_configuration_has_no_new_fields');
    rng(20261023,'twister');
    worst=0;
    for trial=1:40
        x=[.3*randn;.1*randn;.2*randn;.1*randn]; rho=.6*(rand(4,1)-.5); w=[.3;.1].*randn(2,1);
        u0=[.2*randn;1+rand;.2*(rand-.5)]; u1=u0+[.05*randn;.05*randn;0];
        for input={u0,[u0,u1]}
            [a,Ja]=mhe_joint_model(x,rho,w,input{1},cfg);
            [b,Jb]=legacy_mhe_joint_model(x,rho,w,input{1},cfg);
            a2=mhe_joint_model(x,rho,w,input{1},cfg); b2=legacy_mhe_joint_model(x,rho,w,input{1},cfg);
            assert(isequal(a,b) && isequal(Ja,Jb) && isequal(a2,b2),'Legacy model output changed.');
        end
        U=[u0,u1]; linCfg=cfg; linCfg.inputReconstruction="linear_measured";
        assert(isequal(mhe_joint_interval_input(U,1,cfg),u0));
        assert(isequal(mhe_joint_interval_input(U,1,linCfg),U));
        % Constant stage curvature reproduces the legacy linear branch exactly.
        sCfg=linCfg; sCfg.curvatureReconstruction="path_station";
        st=struct('du',U,'kappaStage',u0(3)*ones(2*cfg.substeps,4));
        [c,Jc]=mhe_joint_model(x,rho,w,st,sCfg);
        [d,Jd]=mhe_joint_model(x,rho,w,U,linCfg);
        worst=max([worst,abs(c-d)',abs(Jc(:)-Jd(:))']);
        assert(isequal(c,d) && isequal(Jc,Jd),'Constant stage curvature differs from legacy linear.');
        % ZOH delta with constant stage curvature equals legacy ZOH on the 2x grid.
        zCfg=cfg; zCfg.curvatureReconstruction="path_station";
        st=struct('du',u0,'kappaStage',u0(3)*ones(2*cfg.substeps,4));
        e1=mhe_joint_model(x,rho,w,st,zCfg);
        fine=cfg; fine.substeps=2*cfg.substeps;
        e2=legacy_mhe_joint_model(x,rho,w,u0,fine);
        assert(isequal(e1,e2),'ZOH stage-curvature branch differs from legacy on the same grid.');
    end
    report.max_errors.constant_stage_vs_legacy_linear=worst;
    mark('legacy_zoh_and_linear_model_bit_identical_and_constant_stage_equivalence');
    path=reference_path_library("s_bend",struct('radius',5.2,'arcAngle',pi/2, ...
        'leadIn',20,'insert',10,'leadOut',20));
    pc=cfg; pc.curvatureReconstruction="path_station"; pc.curvaturePath=path;
    b1=20; k1=1/5.2;
    s0=b1-.17; s1=b1+.21; % no stage lands exactly on the breakpoint
    K=mhe_joint_kappa_stage(s0,s1,pc);
    q=reference_path_eval(path,s0);
    assert(K(1,1)==q.kappa && q.kappa==0 && K(end,4)==k1);
    frac=((0:2*pc.substeps-1)'+[0,.5,.5,1])/(2*pc.substeps);
    assert(isequal(K==k1,(s0+frac*(s1-s0))>=b1) && all(K(:)==0 | K(:)==k1));
    K2=mhe_joint_kappa_stage(30,30.4,pc); assert(all(K2(:)==0));
    mark('stage_curvature_follows_known_path_and_right_continuity');
    % Jacobian across a curvature jump (finite differences).
    st=struct('du',[[.05;2;0],[.08;2;0]],'kappaStage',K); jc=pc;
    jc.inputReconstruction="linear_measured";
    x=[.1;.02;.05;-.03]; rho=[.1;-.2;.05;.3]; w=[.2;-.1];
    [~,J]=mhe_joint_model(x,rho,w,st,jc);
    z=[x;rho;w]; Jn=zeros(4,10); h=1e-6;
    for i=1:10
        dz=zeros(10,1); dz(i)=h;
        f=@(zz) mhe_joint_model(zz(1:4),zz(5:8),zz(9:10),st,jc);
        Jn(:,i)=(f(z+dz)-f(z-dz))/(2*h);
    end
    report.max_errors.jacobian_fd_across_jump=max(abs(J(:)-Jn(:)));
    assert(report.max_errors.jacobian_fd_across_jump<2e-6,'Jacobian check failed.');
    mark('stage_curvature_jacobian_matches_finite_differences');
    % Runtime state layout: legacy unchanged, opt-in carries the station row.
    m=mhe_joint_runtime("init",cfg); v=mhe_joint_runtime("pack",cfg,m);
    assert(numel(v)==2+4+8+64+1+44+33+44+20+4+4 && size(m.U,1)==3);
    r=mhe_joint_runtime("unpack",cfg,v); assert(isequaln(r,m));
    m2=mhe_joint_runtime("init",pc); m2.U(:)=1:numel(m2.U);
    v2=mhe_joint_runtime("pack",pc,m2);
    assert(size(m2.U,1)==4 && numel(v2)==numel(v)+11);
    assert(isequaln(mhe_joint_runtime("unpack",pc,v2),m2));
    mark('runtime_pack_unpack_legacy_size_unchanged_optin_station_row');
    % Arrival propagation accepts the stage-curvature interval input.
    pr=mhe_joint_arrival("init",pc);
    Uw=[[.05;2;0;s0],[.08;2;0;s1]];
    a=mhe_joint_arrival("shift",pc,pr,[0;0;0;0],mhe_joint_interval_input(Uw,1,pc));
    assert(all(isfinite(a.mean)) && all(isfinite(a.covariance(:))));
    chol(a.covariance);
    mark('arrival_shift_with_stage_curvature_finite_and_positive_definite');
    report.passed=true;
catch ME
    report.failure=string(ME.identifier)+": "+string(ME.message); report.stack=ME.stack;
end
fid=fopen(fullfile(dest,'summary.json'),'w'); assert(fid>=0);
fprintf(fid,'%s\n',jsonencode(report,PrettyPrint=true)); fclose(fid);
assert(report.passed,'PFCS:InputCurvature:Preflight','%s',report.failure);
    function mark(name), report.checks(end+1,1)=string(name); end
end
