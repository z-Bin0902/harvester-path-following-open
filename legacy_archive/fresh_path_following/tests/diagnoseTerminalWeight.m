function report = diagnoseTerminalWeight()
%DIAGNOSETERMINALWEIGHT Read-only three-speed diagnosis using saved t=0 data.
% No controller configuration, Plant, or sealed source record is modified.
root = fileparts(fileparts(mfilename('fullpath')));
source = fullfile(root,'results','fixed_mpc_path_speed_matrix', ...
    'run_20260910_164905_797','scenarios', ...
    'FIXED_MPC_STRAIGHT_L60_V0P80','raw_scenario_record.mat');
d = load(source,'record');
s = d.record.run.meta.controller_summary.initial_parameter_snapshot;
nom = struct('lf',s.lf_m,'lr',s.lr_m,'lc',s.cg_to_control_point_m);
theta = s.prediction_model_gain(:);
report = struct('source',source,'snapshot',s, ...
    'purpose','DIAGNOSTIC_ONLY','conclusion_allowed',false);
owners = {'controller','anmpc'};
speeds = [0.8 1.25 2];
rows = cell(6,1);
n = 0;
for ownerIndex = 1:2
    owner = owners{ownerIndex};
    config = str2func([owner '_config']);
    linearize = str2func([owner '_linearize']);
    discrete = str2func([owner '_prediction_linearize']);
    terminal = str2func([owner '_terminal_weight']);
    cfg = config();
    Q = diag([cfg.qEy cfg.qEpsi cfg.qVy cfg.qR cfg.qDelta]);
    R = cfg.rTerminalInput;
    for speed = speeds
        n = n+1;
        [A,B] = discrete(zeros(5,1),0,0,theta,speed,nom,cfg);
        [Ac,Bc] = linearize(zeros(5,1),0,0,theta,speed,nom,cfg);
        exact = expm([Ac Bc; zeros(1,6)]*cfg.Ts);
        row = struct('owner',owner,'speed_mps',speed,'Ad',A,'Bd',B, ...
            'Ac',Ac,'Bc',Bc,'continuous_eigenvalues',eig(Ac), ...
            'discrete_eigenvalues',eig(A), ...
            'exact_local_zoh_eigenvalues',eig(exact(1:5,1:5)), ...
            'local_rk4_zoh_difference_inf',norm(A-exact(1:5,1:5),inf));
        ev = eig(A);
        row.pbh_min_singular_values = zeros(5,1);
        for j = 1:5
            row.pbh_min_singular_values(j) = min(svd([ev(j)*eye(5)-A B]));
        end
        row.production_solver_error = '';
        row.production_P = [];
        row.production_info = struct();
        try
            [row.production_P,row.production_info] = terminal(A,B,Q,R);
        catch exception
            row.production_solver_error = exception.identifier;
        end
        % Independent diagnostic only: this is NOT a production replacement.
        [X,K,L,info] = idare(A,B,Q,R,[],[]);
        row.reference_P = X;
        row.reference_report = info.Report;
        row.reference_closed_loop_radius = max(abs(L));
        row.reference_relative_residual = norm(Q+A'*X*A-A'*X*B*K-X,inf) ...
            /max(1,norm(X,inf));
        row.reference_min_eigenvalue = min(eig((X+X')/2));
        rows{n} = row;
        fprintf('%s v=%.2f maxEigRK4=%.9g productionError=%s refResidual=%.9g refRho=%.9g\n', ...
            owner,speed,max(abs(ev)),row.production_solver_error, ...
            row.reference_relative_residual,row.reference_closed_loop_radius);
    end
end
report.cases = vertcat(rows{:});
report.same_discrete_matrices = isequal(report.cases(1).Ad,report.cases(4).Ad) ...
    && isequal(report.cases(2).Ad,report.cases(5).Ad) ...
    && isequal(report.cases(3).Ad,report.cases(6).Ad) ...
    && isequal(report.cases(1).Bd,report.cases(4).Bd) ...
    && isequal(report.cases(2).Bd,report.cases(5).Bd) ...
    && isequal(report.cases(3).Bd,report.cases(6).Bd);
out = fullfile(root,'results','terminal_weight_diagnosis', ...
    ['run_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
mkdir(out);
save(fullfile(out,'diagnosis.mat'),'report');
fprintf('DIAGNOSTIC_RECORD=%s\n',out);
end
