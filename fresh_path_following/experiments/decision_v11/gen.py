"""Regenerate isolated MATLAB trial and learning adapters, retaining shared plant and planners."""
from pathlib import Path
import os
H=Path(__file__).resolve().parent
P=Path(os.environ.get('P',H.parents[1]))
E=P/'experiments';M=E/'memory_v5';B=E/'latent_v10';A=H/'+joint11'
def sub(t,a,b,c):
    i=t.index(a);return t[:i]+c+t[t.index(b,i):]
t=(B/'trialwide.m').read_text().replace('trialwide','trial11')
t=sub(t,'mode=string','pattern=char','''mode=string(job.mode);variant=mode;
bare=ismember(mode,["fixed","mhe"]);
solo=ismember(mode,["rl","rlhold","rlmodel"]);research=~bare && ~solo;
''')
t=sub(t,'else\n    if research','names={','''elseif solo
    state.rl=joint11.Learner(job.seed,path,"adaptive");
    state.rl.learnValue=mode~="rlmodel";
else
    state.policy=joint11.Policy(job.seed,mode);
    state.policy.rl=joint11.Learner(job.seed,path,"adaptive");
    state.policy.rl.learnValue=mode~="novalue";
end
''')
t=t.replace("learner=state.policy.rl;",'''if solo,learner=state.rl;else,learner=state.policy.rl;end''').replace('memory_v5.Learner','joint11.Learner')
t=t.replace("paramsLog(tick,:)=[learner.model(:)' learner.weights(:)' state.policy.base.trackFit(:)' learner.speedFit(:)'];",'''paramsLog(tick,[1:34 37:44])=[learner.model(:)' learner.weights(:)' learner.speedFit(:)'];
        if research
            paramsLog(tick,35:36)=state.policy.base.trackFit(:)';
            checks(tick,1:8)=state.policy.checks;
            choices(tick,:)=state.policy.choices;
        end
        checks(tick,9:14)=[norm(learner.C,'fro'),norm(learner.offset,'fro'),norm(learner.speedGram,'fro'),...
            norm(learner.Gc,'fro'),norm(learner.weights),norm(learner.modelGram,'fro')];''')
t=t.replace('for tick=1:n','checks=nan(n,14);choices=nan(n,18);\nfor tick=1:n').replace("save(fullfile(folder,'trajectory.mat'),","checks=checks(1:tick,:);choices=choices(1:tick,:);\nsave(fullfile(folder,'trajectory.mat'),'checks','choices',")
t=sub(t,'        else\n            if j-1>budget','            [u,d]=','''        elseif solo
            % No MHE proposal or teacher. From t=0 use the same model and value planner as in the joint arm.
            rl=st.rl;rl.learning=j-1<=budget;
            a=rl.observe(nav,st.applied);[u,ok]=rl.propose(time);rl.commitApplied(u);
            wall=1000*toc(timer);
            z([9 10 14 15 20 21 27:32 34 35 37 56 61 62])=...
                [a.e a.h u 1 rl.epsR rl.sigma rl.transitions rl.modelVersion rl.valueVersion ...
                rl.ledger(1:3) ok 0 wall a.k(1) rl.learning wall];
        else
            st.policy.mid=st.mid;st.policy.integral=st.speedI;
''')
t=sub(t,'            if legacy','            z([9 10 13:15','')
t=t.replace("        fieldRow=field';",'''        if strcmp(job.cohort,'wave')
            % Plant-only, common time waveforms resolved along the vehicle heading.
            field(4)=field(4)+.020*sin(2*pi*time/9);
            field(5:6)=.045*sin(2*pi*time/13)*[cos(st.x(3));sin(st.x(3))];
        end
        fieldRow=field';''')
(H/'trial11.m').write_text(t)
a=(P/'src/+adaptive_shared/ShadowValueRL.m').read_text().replace('ShadowValueRL','Core')
a=a.replace('                self.speedGram=', '                if self.learning\n                    self.speedGram=').replace('                self.speedRhs=', '                    self.speedRhs=').replace('                self.speedHistory=[','                end\n                self.speedHistory=[').replace('if self.transitions>0','if self.learning&&self.transitions>0')
(A/'Core.m').write_text(a)
t=(M/'+memory_v5/Learner.m').read_text().replace('adaptive_shared.ShadowValueRL','joint11.Core')
t=t.replace('            if self.holdAll','''            if ~self.learning
                % Parameter freeze. State estimates and queries of the stored response still move.
                self.context=c;self.bank=self.C(1:6,:)+c*self.C(7:12,:);
                self.model=self.bank+self.offset;return
            end
            if self.holdAll''')
(A/'Learner.m').write_text(t)
