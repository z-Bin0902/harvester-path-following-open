function R=r2_scenes(root)
%R2_SCENES Twenty MPG teacher scenes 201..220 of docs/RL_BC_IMPROVE_R2_PROTOCOL.md (read-only, writes nothing).
% 201..216: radius 5.5 m paths (left 150 deg, right 120 deg, S-bend 90 deg insert 12 m, compound omega) at
% 0.8, 1.0, 1.25, 2.0 m/s; 217..220: the unified left, right, omega and S-bend paths at 1.0 m/s. Each row copies
% the unified template of the same path class (1.0 m/s copies the 1.25 m/s template) as in c1_scenes and changes
% only scenario_order, path_id, speed_mps, requested_duration_s (L/v + 30 s) and the path metadata fields.
root=char(root);
S=unified_scenes(root);
defs={"turn_left",struct('radius',5.5,'arcAngle',5*pi/6),"turn_left_R55_A150",4; ...
    "turn_right",struct('radius',5.5,'arcAngle',2*pi/3),"turn_right_R55_A120",7; ...
    "s_bend",struct('radius',5.5,'arcAngle',pi/2,'insert',12),"s_bend_R55_I12",13; ...
    "compound_omega",struct('radius',5.5),"compound_omega_L60_S3_R55",10};
speeds=[.8 1 1.25 2]; templateOffset=[0 1 1 2]; templateSpeed=[.8 1.25 1.25 2];
scenes=cell(20,1); templates=zeros(20,1);
for p=1:4
    path=reference_path_library(defs{p,1},defs{p,2});
    for k=1:4
        n=(p-1)*4+k; t=defs{p,4}+templateOffset(k);
        [scenes{n},templates(n)]=copyScene(S,t,templateSpeed(k),200+n,path,defs{p,3},defs{p,1},speeds(k));
    end
end
classes=["turn_left","turn_right","compound_omega","s_bend"]; base=[4 7 10 13];
for k=1:4
    t=base(k)+1; u=S.scenes{t};
    [scenes{16+k},templates(16+k)]=copyScene(S,t,1.25,216+k,u.path,string(u.row.path_id),classes(k),1.0);
end
R=struct('scenes',{scenes},'templates',templates,'initial_errors',struct('s',2,'ey',.4,'ePsi',0),'unified',S);
end

function [d,t]=copyScene(S,t,templateSpeed,order,path,pathId,libraryName,speed)
base=S.scenes{t}; a=base.row;
assert(abs(a.speed_mps-templateSpeed)<1e-12,'PFCS:R2:Template','Template %d has an unexpected speed.',t);
q=path;
if isfield(base.path,'characterizationId'), q.characterizationId=pathId; end
a.scenario_order=order; a.path_id=pathId; a.speed_mps=speed;
a.requested_duration_s=q.totalLength/speed+30;
if hasField(a,'path_library_name'), a.path_library_name=string(libraryName); end
if hasField(a,'path_total_length_m'), a.path_total_length_m=q.totalLength; end
if hasField(a,'path_segment_count') && isfield(q,'nSegments'), a.path_segment_count=q.nSegments; end
d=base; d.row=a; d.path=q;
end

function yes=hasField(a,name)
if istable(a), yes=ismember(name,a.Properties.VariableNames); else, yes=isfield(a,name); end
end
