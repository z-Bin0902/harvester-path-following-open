import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from data10 import *
from lock10 import roads,schedule
def build():
    s=(H/'+horizon10/Policy.m').read_text()
    s=once(s,'                        [lambda,shift,self.lookup,velocity,self.latent]=horizon10.update(self,firstPlan);','''                        assert(self.variant9=="trust")
                        self.variant9="deep";
                        [lambda,shift,self.lookup,velocity,self.latent]=horizon10.update(self,firstPlan);
                        self.variant9="trust";
                        shift.support=cumprod(1./(1+shift.lev));''')
    s=once(s,'                        self.extended(1:16)=allV;','''                        tail=6:m;
                        chosenV(tail)=max(.3,min(3.4,allV(tail)+shift.support(tail)'.*(velocity(tail)'-allV(tail))));
                        self.extended(1:16)=allV;''')
    s=s.replace('horizon10.geometry','trust10.geometry')
    put('followup/+trust10/Policy.m',s)
    s=(H/'+horizon10/geometry.m').read_text()
    s=once(s,'        next=shift.map(:,:,t);','''        % Two independent paths to the same horizon, with the same command variables.
        if t<=5
            next=shift.map(:,:,t);
            anchor=next;
        else
            anchor=F*anchor+G*[U(t,:);old;one]+lambda(t)*offset'*[anchor;U(t,:);old;one];
            next=anchor+shift.support(t)*(shift.map(:,:,t)-anchor);
        end''')
    put('followup/+trust10/geometry.m',s)
    s=(H/'trialwide.m').read_text().replace('trialwide(','trialtrust(').replace('horizon10.Policy','trust10.Policy')
    put('followup/trialtrust.m',s)
    s=(H/'batchwide.m').read_text().replace('batchwide(','batchtrust(').replace("setup10(project,here);","setup10(project,here);addpath(fullfile(here,'followup'));")
    s=s.replace("if worker==1 && any(strcmp(manifest,{'short','long','mirror'}))","if worker==1 && strcmp(manifest,'confirm')")
    s=once(s,'    trialwide(t,folder);',"""    if strcmp(t.mode,'trust'),trialtrust(t,folder);else,trialwide(t,folder);end;""")
    put('followup/batchtrust.m',s)
    for k in ['short','long','mirror','load','opposite','sharp','review']:
        name='plus'+k
        qs=[]
        for q in jobs(k):
            if q['mode']=='deep':
                qs.append(dict(q,cohort=name,mode='trust',source=k))
        writejobs(name,qs)
    rs=roads(16700001);ss=[2503103,2530409,2561181]
    schedule('confirm',rs,ss,['ABA','BAB','AHA'],['direct','deep','trust'])
    files=[*(H/'followup').rglob('*.m'),H/'followup/build.py',H/'followup/protocol.md',H/'registered.json',H/'challenge_sha.json',*H.glob('plus*.json'),H/'confirm.json']
    d={str(f.relative_to(H)):sha(f) for f in sorted(files)}
    if '--create' in sys.argv:
        assert not (H/'runs/confirm').exists() and not list((H/'runs').glob('plus*'))
        with (H/'followup/frozen.json').open('x') as f:json.dump(d,f,indent=2)
    assert d==read(H/'followup/frozen.json')
    print('Verified follow-up',rs)
if __name__=='__main__':build()
