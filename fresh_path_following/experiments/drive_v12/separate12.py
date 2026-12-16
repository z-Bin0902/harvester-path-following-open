"""Generate off-policy diagnostics in an isolated MATLAB package. No change to official controller."""
from plan12 import *
if __name__=='__main__':
    issue('parts',[q for q in design() if q['cohort'] in ('soft','long','mirror')],['hold_fast','hold_slow','hold_slope','hold_value'])
    p=(H/'forktrial12.m').read_text().replace('forktrial12(','parttrial12(')
    p=p.replace('drive12.Policy(job.seed,"linked")','parts12.Policy(job.seed,"linked")')
    i=p.index('        switch mode');j=p.index('    truthForce(tick,:)',i)
    p=p[:i]+'''        state.policy.component=mode;
    end
'''+p[j:]
    (H/'parttrial12.m').write_text(p)
    (H/'partbatch12.m').write_text((H/'batch12.m').read_text().replace('batch12(','partbatch12(').replace('trial12(','parttrial12('))
    (H/'parts.sh').write_text((H/'launch.sh').read_text().replace('batch12(','partbatch12('))
    a=(H/'+drive12/Policy.m').read_text().replace('        judge\n','        judge\n        component=""\n')
    a=a.replace('            a=self.rl.observe(nav,last);', '''            oldOffset=self.rl.offset;
            if self.component=="hold_slow",self.rl.holdBank=true;end
            if self.component=="hold_value",self.rl.learnValue=false;end
            a=self.rl.observe(nav,last);
            if self.component=="hold_fast"
                self.rl.offset=oldOffset;
                self.rl.model=self.rl.bank+oldOffset;
            end
            ''').replace('isfinite(self.previousGap) && self.rl.learning','isfinite(self.previousGap) && self.rl.learning && self.component~="hold_slope"')
    (H/'+parts12').mkdir(exist_ok=True)
    (H/'+parts12/Policy.m').write_text(a)
