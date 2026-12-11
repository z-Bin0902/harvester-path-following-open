function R=r5_scenes(root)
%R5_SCENES Scenes of docs/RL_BC_TURNIN_R5_PROTOCOL.md (read-only, writes nothing).
% teacher{1..15} (501..515): the R2 radius-5.5 m left 150 deg, right 120 deg and S-bend (90 deg, insert 12 m) paths at
% 2.0 m/s with leadIn 3.2/2.7/2.2/1.7/1.2 m, start (s 2, 0, 0). v{1..3} (521..523): validation paths radius 5.6 m left
% 135 deg, right 135 deg and S-bend (90 deg, insert 12 m) at 2.0 m/s, start (s 2, 0, 0). Rows copy the unified
% template of the same path class at 2.0 m/s as in r2_scenes and change only scenario_order, path_id, speed,
% requested_duration_s (L/v + 30 s) and the path metadata fields.
root=char(root);
S=unified_scenes(root);
init=struct('s',2,'ey',0,'ePsi',0);
defs={"turn_left",struct('radius',5.5,'arcAngle',5*pi/6),"turn_left_R55_A150",6; ...
    "turn_right",struct('radius',5.5,'arcAngle',2*pi/3),"turn_right_R55_A120",9; ...
    "s_bend",struct('radius',5.5,'arcAngle',pi/2,'insert',12),"s_bend_R55_I12",15};
leadIns=[3.2 2.7 2.2 1.7 1.2];
teacher=cell(15,1); n=0;
for p=1:3
    for j=1:numel(leadIns)
        n=n+1; o=defs{p,2}; o.leadIn=leadIns(j);
        path=reference_path_library(defs{p,1},o);
        id=sprintf('%s_LI%02d',defs{p,3},round(10*leadIns(j)));
        d=copyScene(S,defs{p,4},500+n,path,string(id),defs{p,1},2.0);
        teacher{n}=struct('scene',d,'init',init,'lead_in_m',leadIns(j),'bend_start_m',leadIns(j), ...
            'label',sprintf('%s 2.00 m/s leadIn %.1f m (start %+.1f m to bend)',id,leadIns(j),leadIns(j)-2));
    end
end
vdefs={"turn_left",struct('radius',5.6,'arcAngle',3*pi/4),"turn_left_R56_A135",6; ...
    "turn_right",struct('radius',5.6,'arcAngle',3*pi/4),"turn_right_R56_A135",9; ...
    "s_bend",struct('radius',5.6,'arcAngle',pi/2,'insert',12),"s_bend_R56_I12",15};
v=cell(3,1);
for p=1:3
    path=reference_path_library(vdefs{p,1},vdefs{p,2});
    d=copyScene(S,vdefs{p,4},520+p,path,vdefs{p,3},vdefs{p,1},2.0);
    v{p}=struct('scene',d,'init',init,'label',sprintf('%s 2.00 m/s',vdefs{p,3}));
end
R=struct('teacher',{teacher},'v',{v},'unified',S);
end

function d=copyScene(S,t,order,path,pathId,libraryName,speed)
base=S.scenes{t}; a=base.row;
assert(abs(a.speed_mps-speed)<1e-12,'PFCS:R5:Template','Template %d has an unexpected speed.',t);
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
