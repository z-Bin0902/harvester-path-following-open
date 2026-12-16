"""Verify raw receipts, interfaces, counters, graphs and selected fresh replays."""
from aggregate import *
import tempfile,re
from urllib.parse import unquote
from supplement import execute,supplement
def smoke():
    subprocess.run([sys.executable,'-B','build.py'],cwd=H,check=True)
    supplement()
    for b,i,m in [('wide',51,'window'),('wide',52,'fixed'),('wide',53,'state'),('tight',15,'state'),('tight',2,'novalue'),('hold',2,'state'),('drift',2,'freeze'),('test_wide',0,'after'),('test_tight',1,'begin'),('new_alternate',44,'checked'),('new_drift',2,'checked')]:
        q=next(q for q in read(b) if q['id']==i and q['mode']==m)
        d=load(b+'_cases');a=d[(d.id==i)&(d['mode']==m)].iloc[0]
        with tempfile.TemporaryDirectory(dir=H/'build') as t:
            job=dict(q,batch=t)
            (execute if b in extra else run)(job)
            assert digest(raw(job))==a.sha256,(b,i,m)
            if q['probe']:assert digest(raw(job).with_suffix('.fork.csv'))==a.branch_sha256
        print('Replay OK',b,i,m,flush=True)
def verify():
    for name in ['protocol','supplement','diagnostics']:
        for line in (H/(name+'.sha256')).read_text().splitlines():
            h,p=line.split('  ',1)
            assert digest(H/p)==h,p
    for f in ['core.cpp','core.hpp','public.hpp','math.hpp','latent.hpp','observer.hpp','validation.hpp','replan.cpp']:
        s=(H/f).read_text()
        assert not re.search(r'\b(plant|brake|wheel|tracked|chassis|kind|soil|lag|seed|stamp|side|remainder|kg|register|bus|sim)\b',re.sub('//.*','',s.replace('std::remainder','')),re.I),f
    d=pd.concat([load(b+'_cases') for b in studies+extra],ignore_index=True)
    assert len(d)==3924 and d.steps.sum()==8913059 and d.complete.sum()==3798
    assert d.gaps.sum()==17330 and d.active_gaps.sum()==705
    assert not d.duplicated(['batch','id','mode']).any() and d.cm.isna().equals(d.complete==0)
    assert sum(len(load(b+'_forks')) for b in studies)*2==22386
    assert sum(len(load(b+'_turns')) for b in studies+extra)==4*len(d)
    for b in studies+extra:
        z=d[d.batch==b];assert len(z)==len(read(b))
        for q,r in zip(read(b),z.itertuples()):
            assert r.raw==str(raw(q).relative_to(H))
            if '--raw' in sys.argv:
                assert digest(raw(q))==r.sha256,r.raw
                if q['probe']:assert digest(raw(q).with_suffix('.fork.csv'))==r.branch_sha256
    for b in ['wide','tight','alternate','drift']:
        modes=['online','gate4'] if b in ['wide','tight'] else ['online']
        names=['complete','steps','elapsed','cm','retained','steady_cm','peak_cm']
        a=load(b+'_cases');v=load('test_'+b+'_cases')
        for m in modes:close(a[a['mode']==m][names].to_numpy(),v[v['mode']==m][names].to_numpy())
    for b,rows in [('diagnostic_files',2),('closed_files',32)]:
        y=load(b)
        assert len(y)==120 and y.rows.sum()==6641*rows
        if '--raw' in sys.argv:
            for r in y.itertuples():assert digest(H/r.raw)==r.sha256
    c=load('closed_stats');assert c.n.sum()==5597 and c.reversal.sum()==558
    x=load('closed');assert len(x)==6641
    for b in c.batch:
        y=x[(x.batch==b)&x.different]
        t=c[c.batch==b].iloc[0];close(y.change.mean(),t.delta)
        assert len(y)==t.n and (y.change>1).sum()==t.worse
    for r in load('performance').itertuples():
        y=d[(d.batch=='wide')&(d.kind==r.kind)]
        ids=y.groupby('id').complete.min().loc[lambda x:x>0].index
        assert len(ids)==r.common
        close(y[y.id.isin(ids)&(y['mode']==r.mode)].cm.mean(),r.cm)
    if '--docs' in sys.argv:
        for name in ('结果报告.html','README.html','记录索引.html'):
            html=(H/name).read_text()
            for link in re.findall(r'(?:href|src)="([^"]+)"',html):
                link=unquote(link.split('#')[0])
                if link and not (link.startswith('runs/') and '--raw' not in sys.argv):
                    assert (H/link).exists(),(name,link)
        for f in ['path','performance','conversion','value','learning','decision','forks']:
            assert (H/'figures'/(f+'.png')).stat().st_size>20000
    print('Verified',len(d),'runs,',d.complete.sum(),'finished,',d.steps.sum(),'intervals, 22386 action branches, 6641 plan and closed-loop pairs.')
if __name__=='__main__':
    verify()
    if '--smoke' in sys.argv:smoke()
