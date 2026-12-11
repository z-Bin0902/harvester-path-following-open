function R=r4_scenes(root)
%R4_SCENES Teacher scenes of docs/RL_BC_COVERAGE_R4_PROTOCOL.md (read-only, writes nothing).
% mirror{1..6} (301..306): unified straight_L60 at 0.8/1.25/2.0 m/s from (+0.4 m, 0) and (-0.4 m, 0), the two runs of
% a speed sharing one scene row. teacher{1..24} (311..334): straight_L60 and the R2 s_bend_R55_I12 path at
% 0.8/1.0/1.25/2.0 m/s from starts A (-0.35 m, 0), B (-0.25 m, -4 deg), C (+0.25 m, +4 deg). Rows copy the unified
% template of the same path class (1.0 m/s copies the 1.25 m/s template) as in r2_scenes.
root=char(root);
S=unified_scenes(root); R2=r2_scenes(root);
init=@(ey,psiDeg)struct('s',2,'ey',ey,'ePsi',deg2rad(psiDeg));
mirror=cell(6,1); sp3=[.8 1.25 2]; tpl3=[1 2 3];
for k=1:3
    d=copyScene(S,tpl3(k),sp3(k),300+2*k-1,"straight_L60",sp3(k));
    mirror{2*k-1}=struct('scene',d,'init',init(.4,0),'label',sprintf('straight %.2f m/s (+0.4, 0)',sp3(k)));
    d.row.scenario_order=300+2*k;
    mirror{2*k}=struct('scene',d,'init',init(-.4,0),'label',sprintf('straight %.2f m/s (-0.4, 0)',sp3(k)));
end
starts={init(-.35,0),'A (-0.35, 0)'; init(-.25,-4),'B (-0.25, -4)'; init(.25,4),'C (+0.25, +4)'};
speeds=[.8 1 1.25 2]; tplStraight=[1 2 2 3]; tplSpeed=[.8 1.25 1.25 2];
teacher=cell(24,1); n=0;
for p=1:2
    for k=1:4
        for j=1:3
            n=n+1;
            if p==1
                d=copyScene(S,tplStraight(k),tplSpeed(k),310+n,"straight_L60",speeds(k));
            else
                d=R2.scenes{8+k}; d.row.scenario_order=310+n;
                assert(d.row.path_id=="s_bend_R55_I12" && abs(d.row.speed_mps-speeds(k))<1e-12,'PFCS:R4:Scene','Unexpected R2 scene.');
            end
            teacher{n}=struct('scene',d,'init',starts{j,1},'label',sprintf('%s %.2f m/s %s',d.row.path_id,speeds(k),starts{j,2}));
        end
    end
end
R=struct('mirror',{mirror},'teacher',{teacher},'unified',S);
end

function d=copyScene(S,t,templateSpeed,order,pathId,speed)
base=S.scenes{t}; a=base.row;
assert(abs(a.speed_mps-templateSpeed)<1e-12,'PFCS:R4:Template','Template %d has an unexpected speed.',t);
assert(string(a.path_id)==pathId,'PFCS:R4:Template','Template %d has an unexpected path.',t);
q=base.path;
a.scenario_order=order; a.speed_mps=speed; a.requested_duration_s=q.totalLength/speed+30;
d=base; d.row=a;
end
