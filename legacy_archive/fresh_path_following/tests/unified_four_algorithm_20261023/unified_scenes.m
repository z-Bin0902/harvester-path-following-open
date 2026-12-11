function S=unified_scenes(root)
%UNIFIED_SCENES Fifteen scenes x three conditions on the frozen matrix platform.
% Scenes 1-12 and all condition definitions are read unchanged from the
% sealed frozen-fusion preparation. Scenes 13-15 add the S-bend of the
% 2026-10-23 MHE packages with the matrix duration rule (L/v + 30 s); the
% S-bend payload/force schedule uses the same constructor rule that the
% preflight proves on the twelve sealed variants. Read-only; writes nothing.
root=char(root);
prepared=fullfile(root,'results','frozen_fusion_mhe_evidence_20261021','prepared.mat');
z=load(prepared,'scenes','declarations','paths');
assert(numel(z.scenes)==12,'PFCS:Unified:Scenes','Expected the twelve sealed scenes.');
scenes=cell(15,1);
for n=1:12
    scenes{n}=z.scenes{n};
    assert(scenes{n}.row.scenario_order==n);
end
opts=struct('radius',5.2,'arcAngle',pi/2,'leadIn',20,'insert',10,'leadOut',20);
for k=1:3
    base=z.scenes{3+k}; a=base.row;
    assert(contains(string(a.path_id),"turn_left"),'PFCS:Unified:Template','Scene %d is not a left bend.',3+k);
    path=reference_path_library("s_bend",opts);
    if isfield(base.path,'characterizationId'), path.characterizationId="s_bend_R52_I10"; end
    a=setField(a,'scenario_order',12+k);
    a=setField(a,'path_id',"s_bend_R52_I10");
    a=setField(a,'requested_duration_s',path.totalLength/a.speed_mps+30);
    if hasField(a,'path_library_name'), a=setField(a,'path_library_name',"s_bend"); end
    if hasField(a,'path_total_length_m'), a=setField(a,'path_total_length_m',path.totalLength); end
    if hasField(a,'path_segment_count'), a=setField(a,'path_segment_count',path.nSegments); end
    d=base; d.row=a; d.path=path; scenes{12+k}=d;
end
nominalPFCS=z.declarations{4}.variants{1}.nominal_pfcs;
variants=cell(3,15);
for n=1:15
    a=scenes{n}.row;
    variants{2,n}=z.declarations{2}.variant;
    if n<=12
        variants{3,n}=z.declarations{4}.variants{n};
    else
        variants{3,n}=unified_disturbed_variant(nominalPFCS,a.speed_mps,a.requested_duration_s);
    end
end
S=struct('scenes',{scenes},'variants',{variants}, ...
    'condition_names',["baseline","fixed_1200kg","ramp_disturbed"], ...
    'weights',z.declarations{2}.weights,'nominal_pfcs',nominalPFCS, ...
    'declarations',{z.declarations},'source_paths',z.paths,'prepared_file',string(prepared));
end

function yes=hasField(a,name)
if istable(a), yes=ismember(name,a.Properties.VariableNames); else, yes=isfield(a,name); end
end

function a=setField(a,name,value)
a.(name)=value;
end
