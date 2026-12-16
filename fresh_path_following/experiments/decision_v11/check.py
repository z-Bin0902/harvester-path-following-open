"""Verify the local archive or the published results without MATLAB."""
from pathlib import Path
import sys,hashlib,csv,json
H=Path(__file__).resolve().parent
def digest(f):
    with f.open('rb') as fh:return hashlib.file_digest(fh,'sha256').hexdigest()
def table(name):
    with (H/'summary'/(name+'.csv')).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def verify(raw):
    assert __debug__
    for file in ('protocol','extra','fork','wheel','results'):
        for line in (H/(file+'.sha256')).read_text().splitlines():
            s,p=line.split('  ',1);assert digest(H/p)==s,p
    cases=table('cases');turns=table('turns');forks=table('intervention')
    assert len(cases)==1056 and len(turns)==10848 and len(forks)==36
    assert sum(int(c['ticks']) for c in cases)==2421774
    assert sum(int(c['complete']) for c in cases)==876
    assert len({r['raw'] for r in cases+forks})==1092
    for m,n,done,kept in [('rl',72,48,408),('joint',72,72,816),('freeze',72,72,816),('rlhold',72,51,389),('mhe',72,36,288),('fixed',72,45,358)]:
        t=[v for v in cases if v['mode']==m and v['cohort']!='wheel']
        assert (len(t),sum(int(v['complete']) for v in t),sum(int(v['retained']) for v in t))==(n,done,kept)
    for r in table('effects'):
        if r['family']=='track' and r['reference'] in ('freeze','rlhold'):assert int(r['shared'])==int(r['lower'])
    if raw:
        for row in cases+forks:
            f=H/row['raw'];assert digest(f)==row.get('sha256',row.get('sha')),f
            o=json.loads(f.with_name('outcome.json').read_text())
            assert o['mode']==row['mode'] and o['seed']==int(row['seed']) and o['scene']==row['scene']
        for line in (H/'exam.sha256').read_text().splitlines():
            s,p=line.split('  ',1);assert digest(H/p)==s,p
    print('PASS',len(cases),'trips',len(turns),'turns',len(forks),'interventions', 'with raw' if raw else 'tables')
if __name__=='__main__':verify('--raw' in sys.argv)
