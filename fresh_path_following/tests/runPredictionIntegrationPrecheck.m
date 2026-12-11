function report = runPredictionIntegrationPrecheck()
%RUNPREDICTIONINTEGRATIONPRECHECK Six short integration runs before matrices.
root = fileparts(fileparts(mfilename('fullpath')));
resultRoot = fullfile(root,'results','prediction_integration_precheck');
if ~isfolder(resultRoot)
    mkdir(resultRoot);
end
out = fullfile(resultRoot,['run_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
identity = struct('purpose','SHORT_CLOSED_LOOP_INTEGRATION', ...
    'conclusion_allowed',false);
[~,lease] = pfcs_result_lifecycle('create',resultRoot,out,identity);
cleanup = onCleanup(@() pfcs_result_lifecycle('release',resultRoot,out,lease));
report = struct('directory',out,'passed',false,'conclusion_allowed',false);
path = reference_path_library('turn_left',struct('radius',5.2,'leadIn',2,'leadOut',2));
speeds = [0.8 1.25 2.0];
owners = {'fixed','mhe'};
rows = cell(6,1); n = 0;
progress = zeros(0,3);
timedOut = false;
wallTimer = [];
watchdog = [];
for ownerIndex = 1:2
    for speed = speeds
        n = n+1;
        fprintf('PRECHECK %s speed=%.2f\n',owners{ownerIndex},speed);
        wallTimer = tic;
        watchdog = timer('ExecutionMode','fixedSpacing','Period',5, ...
            'TimerFcn',@observeProgress,'BusyMode','drop');
        timerCleanup = onCleanup(@() disposeTimer(watchdog));
        start(watchdog);
        if ownerIndex == 1
            run = fixed_mpc_scenario_runner(path,speed,'empty','SENS-IDEAL-SYNC', ...
                2026082501,struct('ey',0.4,'ePsi',0),struct('rhoCalpha',1.1),8);
        else
            run = mhe_mpc_scenario_runner(path,speed,'empty','SENS-IDEAL-SYNC', ...
                2026082501,struct('ey',0.4,'ePsi',0),struct('rhoCalpha',1.1),8,'M4');
        end
        disposeTimer(watchdog);
        clear timerCleanup;
        rows{n} = struct('controller',owners{ownerIndex},'speed',speed, ...
            'execution',run.execution_status,'termination',run.termination.logical_reason, ...
            'diagnostic_timeout',timedOut,'wall_seconds',toc(wallTimer));
        target = fullfile(out,sprintf('%s_%.2f.mat',owners{ownerIndex},speed));
        pfcs_result_lifecycle('assert_writable',resultRoot,out,lease,target);
        save(target,'run');
        disp(rows{n});
        if timedOut || string(run.execution_status) ~= "COMPLETED" || ...
                contains(string(run.termination.logical_reason),"INVALID")
            report.completed_checks = vertcat(rows{1:n});
            report.error = run.error;
            break;
        end
    end
    if timedOut || n < 3*ownerIndex
        break;
    end
end
report.completed_checks = vertcat(rows{1:n});
report.passed = ~timedOut && n == 6 && all(string({report.completed_checks.execution}) == "COMPLETED") ...
    && ~any(contains(string({report.completed_checks.termination}),"INVALID"));
target = fullfile(out,'precheck_report.mat');
pfcs_result_lifecycle('assert_writable',resultRoot,out,lease,target);
save(target,'report');
report.lifecycle = pfcs_result_lifecycle('seal',resultRoot,out,lease);
fixed_mpc_scenario_runner('reset');
disp(report);
    function observeProgress(~,~)
        models = find_system('SearchDepth',0,'Type','block_diagram');
        models = models(startsWith(string(models),'PFCS_FMPSR_'));
        if numel(models) ~= 1, return; end
        model = models{1};
        simTime = get_param(model,'SimulationTime');
        elapsed = toc(wallTimer);
        progress(end+1,:) = [n elapsed simTime];
        fprintf('PRECHECK_PROGRESS case=%d wall=%.1f simulation=%.9f\n',n,elapsed,simTime);
        progressPath = fullfile(out,'precheck_progress.mat');
        pfcs_result_lifecycle('assert_writable',resultRoot,out,lease,progressPath);
        save(progressPath,'progress');
        if elapsed >= 120
            timedOut = true;
            set_param(model,'SimulationCommand','stop');
        end
    end
end

function disposeTimer(t)
if ~isempty(t) && isvalid(t)
    stop(t);
    delete(t);
end
end
