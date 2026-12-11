function c1_preflight(root,out)
%C1_PREFLIGHT Zero-Plant check of the sixteen C1 scenes: path validation, curvature, length, duration and
% that each row differs from its unified template only in the declared fields. Writes preflight.json.
root=char(root); out=char(out);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'));
C=c1_scenes(root); allowed=["scenario_order","path_id","speed_mps","requested_duration_s", ...
    "path_library_name","path_total_length_m","path_segment_count"];
cfg=reference_config(); rows=cell(16,1); ok=true;
for n=1:16
    d=C.scenes{n}; a=d.row; t=C.unified.scenes{C.templates(n)}.row;
    rep=reference_path_validate(d.path,cfg);
    s=linspace(0,d.path.totalLength,4001); kap=zeros(size(s));
    for j=1:numel(s), q=reference_path_eval(d.path,s(j)); kap(j)=q.kappa; end
    names=fieldNames(a); changed=strings(0,1);
    for j=1:numel(names)
        if ~isequaln(a.(names{j}),t.(names{j})), changed(end+1,1)=string(names{j}); end %#ok<AGROW>
    end
    extra=setdiff(changed,allowed);
    r=struct('scene',n,'path_id',string(a.path_id),'speed_mps',a.speed_mps,'template',C.templates(n), ...
        'template_path_id',string(t.path_id),'length_m',d.path.totalLength,'duration_s',a.requested_duration_s, ...
        'max_abs_kappa',max(abs(kap)),'min_radius_m',1/max(abs(kap)),'validation_pass',logical(rep.pass), ...
        'changed_fields',changed,'undeclared_changes',extra, ...
        'sensor_profile_same',isequaln(a.sensor_profile_id,t.sensor_profile_id), ...
        'seed_same',isequaln(a.random_seed,t.random_seed));
    r.passed=r.validation_pass && isempty(extra) && r.min_radius_m>=cfg.radiusMin-1e-6 && ...
        abs(r.duration_s-(r.length_m/r.speed_mps+30))<1e-9;
    ok=ok && r.passed; rows{n}=r;
end
res=struct('passed',ok,'scenes',{rows},'initial_errors',C.initial_errors);
fid=fopen(fullfile(out,'preflight.json'),'w'); fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);
fprintf('PREFLIGHT passed=%d\n',ok);
end

function names=fieldNames(a)
if istable(a), names=a.Properties.VariableNames; else, names=fieldnames(a); end
end
