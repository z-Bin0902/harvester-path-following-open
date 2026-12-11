function u=teacher_student_action(sensor,path,refCfg,rs,previousU)
% Training-only arbitration. Original MPC proposal is logged separately.
global PF_TRAIN_STUDENT
p=PF_TRAIN_STUDENT.policy;
state=[];
if rs(1)>.5
    state=struct('initialized',true,'sPrev',rs(2),'suspectCount',rs(3),'latchedInvalid',rs(4)>.5);
end
[x,ref,~,enabled]=rl_td3_preview_observation(sensor,path,state,refCfg,p.cfg,previousU,rs(5),rs(6)>.5);
assert(enabled && ref.refValid>.5);
a=double(extractdata(predict(p.actor,dlarray(single(x),'CB'))));
u=rl_td3_preview_action(a,previousU,p.cfg);
end
