"""Archive checks, register-level replay smoke test and common-core checks."""
from aggregate import *
from extra import execute
from urllib.parse import unquote
import tempfile,re
def smoke():
    for p in ('build.py','extra.py'):
        subprocess.run([sys.executable,'-B',p],cwd=H,check=True)
    for b,i,m in [('wide',63,'online'),('tight',1,'stop4'),('wide',65,'response'),('hold',2,'online'),('review',3,'evidence'),('fresh',1,'evidence'),('alternate',2,'online')]:
        q=next(q for q in read(b) if q['id']==i and q['mode']==m)
        d=load(b+'_cases');a=d[(d.id==i)&(d['mode']==m)].iloc[0]
        with tempfile.TemporaryDirectory(dir=H/'build') as t:
            job=dict(q,batch=t)
            (execute if 'alt' in q else run)(job)
            assert digest(raw(job))==a.sha256,(b,i,m)
            if q['probe']:assert digest(raw(job).with_suffix('.fork.csv'))==a.branch_sha256
        print('Replay OK',b,i,m)
def check():
    for name in ['protocol','supplement']:
        for line in (H/(name+'.sha256')).read_text().splitlines():
            h,p=line.split('  ',1)
            assert digest(H/p)==h,p
    for file in ['core.cpp','core.hpp','public.hpp','math.hpp','confidence.hpp']:
        s=(H/file).read_text()
        assert not re.search(r'\b(plant|brake|wheel|tracked|chassis|kind|soil|lag|phase|seed|stamp|steer|hydraulic|side|remainder|kg)\b',re.sub('//.*','',s.replace('std::remainder','')),re.I),file
    d=df();f=df('forks')
    assert len(d)==2124 and d.steps.sum()==4702969 and len(f)*6==29808
    assert len(df('turns'))==4*len(d)
    assert d.complete.sum()==2026 and not d.duplicated(['batch','id','mode']).any()
    assert d.cm.isna().equals(d.complete==0)
    assert d.gaps.sum()==11480 and d.active_gaps.sum()==461
    assert d.query("mode=='online' and batch=='hold'").active_gaps.sum()==224
    assert (d.query("mode=='online' and batch=='wide'").groupby('kind').retained.sum()==[96,84,5]).all()
    assert len(load('isolate'))==2592
    for b in studies:
        u=d[d.batch==b];assert len(u)==len(read(b))
        for q,r in zip(read(b),u.itertuples()):
            assert r.raw==str(raw(q).relative_to(H))
            if '--raw' in sys.argv:
                assert digest(raw(q))==r.sha256,r.raw
                if q['probe']:assert digest(raw(q).with_suffix('.fork.csv'))==r.branch_sha256
    if '--raw' in sys.argv:
        for r in load('isolate').drop_duplicates('raw').itertuples():
            assert digest(H/r.raw)==r.sha256
    if '--docs' in sys.argv:
        for name in ['结果报告','README','记录索引']:
            s=(H/(name+'.html')).read_text()
            for link in re.findall(r'(?:src|href)="([^"]+)"',s):
                if link.startswith(('#','https://')) or ('--raw' not in sys.argv and link.startswith('runs/')):continue
                assert (H/unquote(link.split('#')[0])).exists(),link
    print('OK',len(d),'runs',d.steps.sum(),'intervals',len(f)*6,'branch tests')
if __name__=='__main__':
    check()
    if '--replay' in sys.argv:smoke()
