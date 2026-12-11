function report=unified_postprocess(root,out)
%UNIFIED_POSTPROCESS Reproducibility and equivalence checks; no Plant runs.
% A and RL are unchanged algorithms: their new records on the twelve sealed
% scenes are compared point by point with the sealed records of the same
% scene and condition. ZERO_WEIGHT (fusion MPC branch with the D options) is
% compared with the standalone D record of the same scene. Tolerance 1e-9.
root=char(root); out=char(out); here=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'src'),here);
manifest=jsondecode(fileread(fullfile(out,'manifest.json')));
R=fullfile(root,'results');
sources.A={fullfile(R,'frozen_fusion_mhe_evidence_20261021','matrix','raw_1_%02d_1.mat'), ...
    fullfile(R,'plant_mismatch','fixed_parameter_mismatch','payload_1200kg_20260915_181617_848','raw_%02d_1.mat'), ...
    fullfile(R,'plant_mismatch','time_varying_disturbed_mismatch','payload_ramp_force_1000N_20260917_205346_358','raw_%02d_1.mat')};
sources.RL={fullfile(R,'restored_shared_rl_baseline','check_20261020_063423_456','raw_%02d_1.mat'), ...
    fullfile(R,'plant_mismatch','fixed_parameter_mismatch','payload_1200kg_20260915_181617_848','raw_%02d_3.mat'), ...
    fullfile(R,'frozen_fusion_mhe_evidence_20261021','matrix','raw_2_%02d_5.mat')};
repro=struct('case_id',{},'arm',{},'condition_index',{},'scene',{},'source',{},'status',{}, ...
    'samples_new',{},'samples_sealed',{},'max_ey_difference_m',{},'max_command_difference_rad',{}, ...
    'rmse_new_m',{},'rmse_sealed_m',{},'detail',{});
for j=1:numel(manifest)
    e=manifest(j); arm=string(e.arm);
    if ~ismember(arm,["A","RL"]) || e.scene>12, continue; end
    item=struct('case_id',e.case_id,'arm',arm,'condition_index',e.condition_index,'scene',e.scene, ...
        'source',"",'status',"NOT_RUN",'samples_new',NaN,'samples_sealed',NaN,'max_ey_difference_m',NaN, ...
        'max_command_difference_rad',NaN,'rmse_new_m',NaN,'rmse_sealed_m',NaN,'detail',"");
    try
        newFile=fullfile(out,sprintf('case_%03d',e.case_id),'run.mat');
        if ~isfile(newFile), repro(end+1)=item; continue; end %#ok<AGROW>
        file=sprintf(sources.(char(arm)){e.condition_index},e.scene); item.source=string(file);
        if ~isfile(file), item.status="NO_RECORD"; repro(end+1)=item; continue; end %#ok<AGROW>
        q=load(newFile,'r'); rNew=q.r;
        info=whos('-file',file); vars=string({info.name});
        if any(vars=="run"), z=load(file,'run'); rOld=z.run; else, z=load(file,'r'); rOld=z.r; end
        isRl=isfield(rOld.logs,'policy_trace');
        if isRl~=(arm=="RL"), item.status="SOURCE_TYPE_MISMATCH"; repro(end+1)=item; continue; end %#ok<AGROW>
        sNew=series(rNew); sOld=series(rOld);
        item.samples_new=numel(sNew.ey); item.samples_sealed=numel(sOld.ey);
        item.rmse_new_m=sqrt(mean(sNew.ey.^2)); item.rmse_sealed_m=sqrt(mean(sOld.ey.^2));
        [~,i1,i2]=intersect(round(sNew.t,9),round(sOld.t,9));
        item.max_ey_difference_m=max(abs(sNew.ey(i1)-sOld.ey(i2)));
        item.max_command_difference_rad=max(abs(sNew.cmd(i1)-sOld.cmd(i2)));
        same=item.samples_new==item.samples_sealed && numel(i1)==item.samples_new;
        item.status="DIFFERS";
        if same && item.max_ey_difference_m<=1e-9 && item.max_command_difference_rad<=1e-9, item.status="MATCH"; end
    catch ME
        item.status="CHECK_ERROR"; item.detail=string(ME.message);
    end
    repro(end+1)=item; %#ok<AGROW>
end
equivalence=struct('zero_weight_case',{},'d_case',{},'scene',{},'samples_common',{}, ...
    'max_ey_difference_m',{},'max_command_difference_rad',{},'rmse_zero_weight_m',{},'rmse_d_m',{}, ...
    'equivalent_1e9',{},'config_differences',{},'detail',{});
for j=1:numel(manifest)
    e=manifest(j); if string(e.arm)~="ZERO_WEIGHT", continue; end
    dId=find(arrayfun(@(m) string(m.arm)=="D" && m.scene==e.scene && m.condition_index==e.condition_index,manifest));
    item=struct('zero_weight_case',e.case_id,'d_case',manifest(dId).case_id,'scene',e.scene,'samples_common',NaN, ...
        'max_ey_difference_m',NaN,'max_command_difference_rad',NaN,'rmse_zero_weight_m',NaN,'rmse_d_m',NaN, ...
        'equivalent_1e9',false,'config_differences',strings(0,1),'detail',"");
    try
        a=load(fullfile(out,sprintf('case_%03d',e.case_id),'analysis.mat'),'series');
        b=load(fullfile(out,sprintf('case_%03d',manifest(dId).case_id),'analysis.mat'),'series');
        ca=a.series.controller; cb=b.series.controller;
        [~,i1,i2]=intersect(round(ca.t_s(:),9),round(cb.t_s(:),9));
        item.samples_common=numel(i1);
        item.max_ey_difference_m=max(abs(ca.ey_truth_m(i1)-cb.ey_truth_m(i2)));
        item.max_command_difference_rad=max(abs(ca.delta_cmd_rad(i1)-cb.delta_cmd_rad(i2)));
        item.rmse_zero_weight_m=sqrt(mean(ca.ey_truth_m.^2)); item.rmse_d_m=sqrt(mean(cb.ey_truth_m.^2));
        item.equivalent_1e9=item.max_ey_difference_m<=1e-9 && numel(i1)==numel(ca.t_s) && numel(i1)==numel(cb.t_s);
        zr=load(fullfile(out,sprintf('case_%03d',e.case_id),'predeclared.mat'),'declaration');
        dr=load(fullfile(out,sprintf('case_%03d',manifest(dId).case_id),'run.mat'),'r');
        item.config_differences=differences(zr.declaration.fusion_configuration.mhe,dr.r.meta.mhe_joint_config);
    catch ME
        item.detail=string(ME.message);
    end
    equivalence(end+1)=item; %#ok<AGROW>
end
status=string({repro.status});
report=struct('reproducibility',repro,'equivalence',equivalence, ...
    'reproducibility_counts',struct('match',sum(status=="MATCH"),'differs',sum(status=="DIFFERS"), ...
    'no_record',sum(status=="NO_RECORD"),'not_run',sum(status=="NOT_RUN"), ...
    'type_mismatch',sum(status=="SOURCE_TYPE_MISMATCH"),'check_error',sum(status=="CHECK_ERROR")), ...
    'tolerance',1e-9,'vehicle_trajectories',0,'conclusion_allowed',false);
fid=fopen(fullfile(out,'reproducibility_equivalence.json'),'w'); assert(fid>=0);
cleanup=onCleanup(@()fclose(fid)); fprintf(fid,'%s\n',jsonencode(report,PrettyPrint=true));
fprintf('POSTPROCESS match=%d differs=%d no_record=%d\n',report.reproducibility_counts.match, ...
    report.reproducibility_counts.differs,report.reproducibility_counts.no_record);
end

function s=series(r)
m=pfcs_metrics(r,struct('controllerTsS',.2));
p=pfcs_performance_series(r,m,'METRICS_POLICY');
s=struct('t',p.controller.t_s(:),'ey',p.controller.ey_truth_m(:),'cmd',p.controller.delta_cmd_rad(:));
end

function out=differences(a,b)
names=union(fieldnames(a),fieldnames(b)); out=strings(0,1);
for j=1:numel(names)
    f=names{j};
    if ~isfield(a,f), out(end+1)="only_standalone_D:"+f; %#ok<AGROW>
    elseif ~isfield(b,f), out(end+1)="only_fusion:"+f; %#ok<AGROW>
    elseif ~isequaln(a.(f),b.(f)), out(end+1)="value_differs:"+f; %#ok<AGROW>
    end
end
end
