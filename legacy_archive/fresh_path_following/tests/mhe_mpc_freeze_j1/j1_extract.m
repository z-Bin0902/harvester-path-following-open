function j1_extract(c1,out)
%J1_EXTRACT Step 1 of docs/MHE_MPC_FREEZE_J1_PROTOCOL.md: the frozen MHE-MPC configuration from the C1 declarations.
% All 80 MP5H and 60 MPG declarations must agree once the mismatch-level fields are removed; MPG adds only the
% (identical) mpc_weight_schedule; every run_context must be identical.
c1=char(c1); out=char(out); if ~isfolder(out), mkdir(out); end
level={'mpc_actuator_parameters','controller_calpha_scale'};
D=[dir(fullfile(c1,'matrix','mp5h_*')); dir(fullfile(c1,'matrix','mpg_*'))]; names=sort(string({D.name}));
base=[]; sched=[]; ctx=[]; bad=strings(0); levels=struct([]);
for k=1:numel(names)
    z=load(fullfile(c1,'matrix',names(k),'predeclared.mat'),'declaration'); dec=z.declaration; s=dec.shadow;
    lv=struct('name',names(k),'mismatch',string(dec.mismatch),'actuator',s.mpc_actuator_parameters, ...
        'calpha_scale',1);
    if isfield(s,'controller_calpha_scale'), lv.calpha_scale=s.controller_calpha_scale; end
    levels=[levels lv]; %#ok<AGROW>
    s=rmfield(s,intersect(fieldnames(s),level));
    if startsWith(names(k),"mpg_")
        if isempty(sched), sched=s.mpc_weight_schedule; elseif ~isequaln(sched,s.mpc_weight_schedule), bad(end+1)=names(k)+":schedule"; end %#ok<AGROW>
        s=rmfield(s,'mpc_weight_schedule');
    end
    if isempty(base), base=s; elseif ~isequaln(base,s), bad(end+1)=names(k)+":shadow"; end %#ok<AGROW>
    if isempty(ctx), ctx=dec.run_context; elseif ~isequaln(ctx,dec.run_context), bad(end+1)=names(k)+":run_context"; end %#ok<AGROW>
end
res=struct('declarations',numel(names),'consistent',isempty(bad),'inconsistent',{cellstr(bad)}, ...
    'mp5h_controller_options',base,'mpg_low_speed_addition',struct('mpc_weight_schedule',sched, ...
    'applies_at_speed_mps_at_most',1.25),'run_context',ctx,'mismatch_level_fields_excluded',{level}, ...
    'mismatch_levels',levels,'conclusion_allowed',false);
fid=fopen(fullfile(out,'frozen_config.json'),'w'); fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);
fprintf('EXTRACT_FINISH declarations=%d consistent=%d\n',numel(names),isempty(bad));
end
