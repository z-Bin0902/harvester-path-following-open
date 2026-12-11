function report=auditGentleMheRlMatrix(mheDir,rlDir)
%AUDITGENTLEMHERLMATRIX Independent saved-data audit; no closed-loop runs.
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root,fullfile(root,'src'));
fixedDir=fullfile(root,'results','fixed_mpc_path_speed_matrix','gentle_20260911_144754_812');
dirs=[string(fixedDir),string(mheDir),string(rlDir)]; rows=struct([]); integrity=cell(3,1);
z=load(fullfile(fixedDir,'report.mat'),'report'); fixed=z.report;
for k=1:3
    integrity{k}=pfcs_result_lifecycle('inspect',fileparts(dirs(k)),dirs(k));
    assert(integrity{k}.manifest_verified);
    z=load(fullfile(dirs(k),'report.mat'),'report'); r=z.report;
    assert(isequaln(r.declaration.scenarios,fixed.declaration.scenarios));
    sources=r.declaration.protected_sources;
    for j=1:height(sources)
        assert(sha(fullfile(root,sources.path(j)))==sources.sha256(j));
    end
    for n=1:height(r.summary)
        raw=fullfile(dirs(k),r.summary.raw_mat_relative_path(n));
        data=load(raw,'record'); rec=data.record;
        assert(isequaln(rec.declaration,fixed.declaration.scenarios{n}.row));
        metrics=pfcs_metrics(rec.run); s=pfcs_performance_series(rec.run,metrics,"METRICS_POLICY");
        difference=abs(metrics.tracking_true_ey_rmse_m-r.summary.truth_ey_rmse_m(n));
        assert(difference<1e-10 && abs(sqrt(mean(s.controller.ey_truth_m.^2))-metrics.tracking_true_ey_rmse_m)<1e-10);
        ref=load(fullfile(fixedDir,fixed.summary.raw_mat_relative_path(n)),'record');
        initialDifference=max(abs(rec.run.logs.truth.values(1,1:18)-ref.record.run.logs.truth.values(1,1:18)));
        assert(initialDifference<1e-10);
        cs=rec.run.meta.controller_summary;
        assert(~cs.runtime_truth_reads_allowed && ~cs.runtime_plant_parameter_reads_allowed && rec.run.meta.truth_isolation_wiring_verified);
        if k==2
            assert(isequal(cs.weights,fixed.declaration.weights));
            assert(string(cs.initial_parameter_snapshot_sha256)==string(ref.record.run.meta.controller_summary.initial_parameter_snapshot_sha256));
            assert(cs.runtime_parameter_updates_allowed && rec.parameter_audit.live_harness_config_verified==~ismember(n,[1 12]));
            assert(sha(rec.finalization_source.path)==rec.finalization_source.sha256);
            original=load(rec.finalization_source.path,'record');
            assert(isequaln(original.record.run,rec.run));
            if isfield(rec,'recovery_source')
                assert(sha(rec.recovery_source.path)==rec.recovery_source.sha256);
                recovered=load(rec.recovery_source.path,'record');
                assert(isequaln(recovered.record.run,rec.run));
            end
        elseif k==3
            assert(rec.run.meta.plant_solver=="ode15s" && ~rec.run.meta.training_exploration);
            assert(r.summary.frozen_action_max_error(n)<5e-6);
        end
        row=struct('controller_index',k,'scenario_order',n,'rmse_difference',difference, ...
            'initial_truth_difference',initialDifference,'raw_file_sha256',sha(raw));
        rows=[rows;row]; %#ok<AGROW>
    end
    png=dir(fullfile(dirs(k),'figures','*.png')); pdf=dir(fullfile(dirs(k),'figures','*.pdf'));
    assert(numel(png)>=height(r.summary) && numel(pdf)==numel(png));
    assert(all([png.bytes]>0) && all([pdf.bytes]>0));
end
% Equal independent equations at equal theta; an estimated theta affects prediction.
cfg=controller_config(); acfg=anmpc_config();
nom=ref.record.run.meta.controller_summary;
nom=struct('lf',nom.nominal_lf_m,'lr',nom.nominal_lr_m,'lc',nom.nominal_cg_to_control_point_m);
theta=ref.record.run.meta.controller_summary.theta0;
x=[.2;.04;.03;.02;.05]; u=.07; curvature=.1; speed=1.25;
one=controller_prediction_step(x,u,curvature,theta,speed,nom,cfg);
two=anmpc_prediction_step(x,u,curvature,theta,speed,nom,acfg);
changed=anmpc_prediction_step(x,u,curvature,1.1*theta,speed,nom,acfg);
assert(max(abs(one-two))<1e-12 && max(abs(changed-two))>1e-8);
report=struct('directories',dirs,'integrity',{integrity},'raw_audit',struct2table(rows), ...
    'equal_parameter_prediction_difference',max(abs(one-two)), ...
    'changed_parameter_prediction_difference',max(abs(changed-two)), ...
    'closed_loop_simulations',0,'conclusion_allowed',false);
last=load(fullfile(mheDir,'scenarios','FIXED_MPC_COMPOUND_OMEGA_L60_S3_R52_V2P00.mat'),'record');
s=pfcs_performance_series(last.record.run,last.record.metrics,"METRICS_POLICY");
[rate,index]=max(abs(s.controller.delta_cmd_rate_rad_s));
report.mhe_failed_endpoint_limits=struct('peak_command_deg',rad2deg(max(abs(s.controller.delta_cmd_rad))), ...
    'peak_command_rate_deg_s',rad2deg(rate),'command_rate_peak_time_s',s.controller.t_s(index), ...
    'peak_actual_deg',rad2deg(max(abs(s.truth.delta_rad))), ...
    'peak_actual_rate_deg_s',rad2deg(max(abs(s.truth.delta_dot_rad_s))), ...
    'maximum_rate_before_terminal_deg_s',rad2deg(max(abs(s.controller.delta_cmd_rate_rad_s(1:end-1)))));
report.analysis_source_sha256=sha(fullfile(root,'src','pfcs_performance_series.m'));
resultRoot=fullfile(root,'results','fixed_mhe_rl_gentle_tracking');
if ~isfolder(resultRoot), mkdir(resultRoot); end
out=fullfile(resultRoot,"audit_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
[~,lease]=pfcs_result_lifecycle('create',resultRoot,out,struct('purpose','SAVED_DATA_AUDIT','conclusion_allowed',false));
clean=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,out,lease));
report.directory=out;
save(fullfile(out,'report.mat'),'report'); writetable(report.raw_audit,fullfile(out,'raw_audit.csv'));
pfcs_result_lifecycle('seal',resultRoot,out,lease);
disp(out); disp(jsonencode(rmfield(report,{'integrity','raw_audit'})));
end
function result=sha(path)
f=fopen(path,'rb'); assert(f>=0); clean=onCleanup(@()fclose(f)); bytes=fread(f,Inf,'*uint8');
md=java.security.MessageDigest.getInstance('SHA-256'); md.update(bytes);
result=lower(string(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[])));
end
