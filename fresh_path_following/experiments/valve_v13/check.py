"""Run from this directory. Use --raw on the machine with trajectories."""
from aggregate import *
import re
from urllib.parse import unquote
def check():
    for name in ['protocol','supplement','lock','minimum']:
        for line in (H/(name+'.sha256')).read_text().splitlines():
            digest,fn=line.split('  ',1)
            assert sig(H/fn)==digest,fn
    d=[]
    for b in batches:
        a=table(b+'_cases')
        assert len(a)==len(read(b)) and not a.duplicated(['id','mode']).any()
        assert a.cm.isna().equals(a.complete==0)
        assert (a.retained<=a.planned).all()
        for r,q in zip(a.itertuples(),read(b)):
            assert r.raw==str(file(q).relative_to(H))
            if '--raw' in sys.argv:assert sig(H/r.raw)==r.sha256,r.raw
        if a.planned.sum():
            t=table(b+'_turns')
            assert t.kept.sum()==a.retained.sum() and len(t)==a.planned.sum()
        d.append(a)
    df=pd.concat(d)
    assert len(df)==4792 and df.steps.sum()==7048854
    assert (df.stop!=4).all()
    assert table('lock_check').steps.sum()==2077705
    assert (table('minimum_cases').query("mode!='blind'").groupby('id').sha256.nunique()==1).all()
    b=table('locked_cases')
    y=pairs(b,'unscaled','unscaledhold')
    assert (y.lower.sum(),y.inside.sum(),y.retained.sum(),y.inside_ref.sum(),y.retained_ref.sum())==(39,6,191,0,142)
    z=table('matched').query("group=='all' and batch=='minimum' and versus=='blind'").iloc[0]
    assert z.lower==48
    assert table('input_audit').n.sum()==353170
    print('OK',len(df),'trajectories',int(df.steps.sum()),'control intervals',len(set(df.sha256)),'distinct hashes')
    if '--docs' in sys.argv:
        for fn in ['结果报告.html','README.html','记录索引.html']:
            x=(H/fn).read_text()
            for ref in re.findall(r'(?:src|href)="([^"]+)"',x):
                if ref.startswith(('https:','#')) or (ref.startswith('runs/') and '--raw' not in sys.argv):continue
                assert (H/unquote(ref.split("#")[0])).exists(),ref
        print('OK document links')
if __name__=='__main__':check()
