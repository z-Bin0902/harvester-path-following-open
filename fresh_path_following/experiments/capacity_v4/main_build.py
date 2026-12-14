"""Reuse the original simulator including its navigation, terrain and score channels."""
from branch_build import V,one,write
x=(V/'feedback_trial.m').read_text()
x=one(x,'function result=feedback_trial','function result=capacity_trial')
x=one(x,'state.policy=feedback_v3.Policy(job.seed,variant);','''state.policy=capacity_v4.Policy(job.seed,variant);
        state.policy.stopResponse=job.stopResponse;
        state.policy.stopValue=job.stopValue;
        state.policy.refNom=job.refNom;''')
x=one(x,'for tick=1:n','resources=nan(n,10);\nfor tick=1:n')
x=x[:x.index('    if startsWith(mode,"snap")')]+x[x.index('    rawNav(tick,:)='):]
x=one(x,'audit(tick,:)=state.policy.audit;', 'resources(tick,:)=state.policy.resources;\n        audit(tick,:)=state.policy.audit;')
x=one(x,"save(fullfile(folder,'trajectory.mat'),","resources=resources(1:tick,:);\nsave(fullfile(folder,'trajectory.mat'),'resources','job',")
x=one(x,'        st.holdI=job.anti','''        controlled=nav(4);
        if research,controlled=controlled+st.policy.speedBias;end
        st.holdI=job.anti''')
x=x.replace('target-nav(4)','target-controlled')
write('capacity_trial.m',x)
