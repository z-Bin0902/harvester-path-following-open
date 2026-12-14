"""A second test on unused roots separates a change to the distance preview."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from lock8 import *
ROADS=[8394131,8517883,8613883,8730551];SEEDS=[1493219,1517887,1534421]
SHORT2=[8863283,8986589,9114221,9255331];SS2=[1576889,1598321,1624433]
ARMS=['rateSlip','local','sync']
def prepare81():
    for k in ['confirm','reversed']:
        schedule(k,ROADS,SEEDS,['ABABABABABA','BABABABABAB'],ARMS,k=='reversed')
    schedule('follow',SHORT2,SS2,['ABA','BAB'],ARMS)
    s=(H/'+lookup_v8/update.m').read_text().replace('[lam,shift,record]','[lam,shift,record,velocity]').replace('mode=ctrl.variant8;','velocity=[];mode=ctrl.variant8;')
    s=once(s,'mode=="local" || mode=="partial"','mode=="local" || mode=="sync" || mode=="partial"')
    s=once(s,'record=[ctx,M,V,S,h,Y,','velocity=.5*(V+[V(2:end),z(4)]);\\nrecord=[ctx,M,V,S,h,Y,'.replace('\\n','\n'))
    put('speed/+sync8/update.m',s)
    s=(H/'+lookup_v8/Policy.m').read_text().replace('        lookup=nan(1,32)','        lookup=nan(1,32)\n        trackSpeed=nan(1,10)')
    s=once(s,'[lambda,shift,self.lookup]=lookup_v8.update(self,plan,lambda,firstPlan);','''[lambda,shift,self.lookup,velocity]=sync8.update(self,plan,lambda,firstPlan);
                baseV=chosenV(1:5);
                if self.variant8=="sync"
                    h=self.lookup(21:25)';
                    chosenV(1:5)=max(.3,min(3.4,baseV+(velocity(:)-baseV)./(1+h)));
                end
                self.trackSpeed=[baseV',chosenV(1:5)'];''')
    put('speed/+sync8/Policy.m',s)
    s=(H/'trial8.m').read_text().replace('trial8(','trial81(').replace('lookup_v8.Policy','sync8.Policy')
    s=once(s,'lookup8=nan(n,32);','lookup8=nan(n,32);trackSpeed=nan(n,10);')
    s=once(s,'lookup8(tick,:)=state.policy.lookup;','lookup8(tick,:)=state.policy.lookup;trackSpeed(tick,:)=state.policy.trackSpeed;')
    s=once(s,'lookup8=lookup8(1:tick,:);','lookup8=lookup8(1:tick,:);trackSpeed=trackSpeed(1:tick,:);')
    s=once(s,"'stage1','lookup8'","'stage1','trackSpeed','lookup8'")
    put('speed/trial81.m',s)
    s=(H/'batch8.m').read_text().replace('batch8(','batch81(').replace('trial8(','trial81(').replace("'slip'),here);","'slip'),here,fullfile(here,'speed'));")
    s=once(s,'["long","mirror","confirm"]','["confirm","reversed"]')
    put('speed/batch81.m',s)
def verify81(create=False):
    fs=[*(H/'speed').rglob('*.m'),*(H/n for n in ['registered.json','speed/protocol.md','speed/study81.py','confirm.json','reversed.json','follow.json','speeds8.py'])]
    summary={str(f.relative_to(H)):sha(f) for f in sorted(fs)}
    dest=H/'speed/registered.json'
    if create:
        assert not any((H/'runs'/k).exists() for k in ('confirm','reversed','follow'))
        with dest.open('x') as f:json.dump(summary,f,indent=2)
    assert read(dest)==summary
    print('PASS V8.1 schedule and common velocity preview')
if __name__=='__main__':prepare81();verify81('--create' in sys.argv)
