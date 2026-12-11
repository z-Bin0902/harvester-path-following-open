function C=c1_scenes(root)
%C1_SCENES Sixteen new confirmation scenes of docs/MPC_CONFIRM_C1_PROTOCOL.md (read-only, writes nothing).
% Paths at radius 5.8 m: left 120 deg, right 60 deg, S-bend (insert 15 m), compound omega; speeds 0.8, 1.0,
% 1.25, 2.0 m/s. Each row copies the unified template of the same path class (1.0 m/s copies the 1.25 m/s
% template) and changes only scenario_order (101..116), path_id, speed_mps, requested_duration_s
% (L/v + 30 s) and the path metadata fields.
root=char(root);
S=unified_scenes(root);
defs={"turn_left",struct('radius',5.8,'arcAngle',2*pi/3),"turn_left_R58_A120",4; ...
    "turn_right",struct('radius',5.8,'arcAngle',pi/3),"turn_right_R58_A60",7; ...
    "s_bend",struct('radius',5.8,'arcAngle',pi/2,'insert',15),"s_bend_R58_I15",13; ...
    "compound_omega",struct('radius',5.8),"compound_omega_L60_S3_R58",10};
speeds=[.8 1 1.25 2]; templateOffset=[0 1 1 2]; templateSpeed=[.8 1.25 1.25 2];
scenes=cell(16,1); templates=zeros(16,1);
for p=1:4
    path=reference_path_library(defs{p,1},defs{p,2});
    for k=1:4
        n=(p-1)*4+k; t=defs{p,4}+templateOffset(k); base=S.scenes{t}; a=base.row;
        assert(abs(a.speed_mps-templateSpeed(k))<1e-12,'PFCS:C1:Template','Template %d has an unexpected speed.',t);
        q=path;
        if isfield(base.path,'characterizationId'), q.characterizationId=defs{p,3}; end
        a.scenario_order=100+n; a.path_id=defs{p,3}; a.speed_mps=speeds(k);
        a.requested_duration_s=q.totalLength/speeds(k)+30;
        if hasField(a,'path_library_name'), a.path_library_name=string(defs{p,1}); end
        if hasField(a,'path_total_length_m'), a.path_total_length_m=q.totalLength; end
        if hasField(a,'path_segment_count') && isfield(q,'nSegments'), a.path_segment_count=q.nSegments; end
        d=base; d.row=a; d.path=q; scenes{n}=d; templates(n)=t;
    end
end
C=struct('scenes',{scenes},'templates',templates,'speeds',repmat(speeds,1,4), ...
    'initial_errors',struct('s',2,'ey',-.3,'ePsi',deg2rad(5)),'unified',S);
end

function yes=hasField(a,name)
if istable(a), yes=ismember(name,a.Properties.VariableNames); else, yes=isfield(a,name); end
end
