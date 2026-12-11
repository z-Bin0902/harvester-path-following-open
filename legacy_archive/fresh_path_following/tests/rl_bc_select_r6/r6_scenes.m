function R=r6_scenes(root)
%R6_SCENES Validation set V2 of docs/RL_BC_SELECT_R6_PROTOCOL.md (read-only, writes nothing).
% v2{1..9}: radius 5.6 m left 135 deg, right 135 deg and S-bend (90 deg, insert 12 m) at 0.8 m/s (1..3, scenario
% 531..533), 1.25 m/s (4..6, 534..536) and 2.0 m/s (7..9 = the R5 validation scenes v{1..3}, 521..523), start
% (s 2, 0, 0). Low-speed rows copy the unified template of the same path class and speed as in r2_scenes/r5_scenes.
root=char(root);
S=unified_scenes(root); R5=r5_scenes(root);
init=struct('s',2,'ey',0,'ePsi',0);
vdefs={"turn_left",struct('radius',5.6,'arcAngle',3*pi/4),"turn_left_R56_A135",[4 5]; ...
    "turn_right",struct('radius',5.6,'arcAngle',3*pi/4),"turn_right_R56_A135",[7 8]; ...
    "s_bend",struct('radius',5.6,'arcAngle',pi/2,'insert',12),"s_bend_R56_I12",[13 14]};
speeds=[.8 1.25];
v2=cell(9,1);
for k=1:2
    for p=1:3
        n=(k-1)*3+p; path=reference_path_library(vdefs{p,1},vdefs{p,2});
        d=copyScene(S,vdefs{p,4}(k),530+n,path,vdefs{p,3},vdefs{p,1},speeds(k));
        v2{n}=struct('scene',d,'init',init,'speed_mps',speeds(k),'label',sprintf('%s %.2f m/s',vdefs{p,3},speeds(k)));
    end
end
for p=1:3
    e=R5.v{p}; e.speed_mps=2.0; v2{6+p}=e;
end
R=struct('v2',{v2},'r5_v',{R5.v},'unified',S);
end

function d=copyScene(S,t,order,path,pathId,libraryName,speed)
base=S.scenes{t}; a=base.row;
assert(abs(a.speed_mps-speed)<1e-12,'PFCS:R6:Template','Template %d has an unexpected speed.',t);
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
