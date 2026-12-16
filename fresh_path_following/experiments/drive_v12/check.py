"""Verify the archived study with Python 3.11+, with or without the original local MAT files."""
from pathlib import Path
from html.parser import HTMLParser
from urllib.parse import unquote
import os,csv,json,sys,hashlib,statistics,math
H=Path(__file__).resolve().parent
def table(name):
    with (H/'summary'/(name+'.csv')).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def digest(f):
    with f.open('rb') as fh:return hashlib.file_digest(fh,'sha256').hexdigest()
def manifest(name):
    for row in (H/(name+'.sha256')).read_text().splitlines():
        expected,fn=row.split('  ',1);assert digest(H/fn)==expected,fn
class Links(HTMLParser):
    def __init__(self,raw):
        super().__init__();self.raw=raw;self.trajectories=set()
    def handle_starttag(self,tag,attrs):
        if tag not in ['img','a']:return
        dest=unquote(dict(attrs)['src' if tag=='img' else 'href'])
        if dest.startswith(('https://','#')):return
        if dest.startswith('runs/'):
            self.trajectories.add(dest)
            if not self.raw:return
        target=H/dest
        if dest.startswith('../') and not target.is_file() and 'P' in os.environ:
            target=Path(os.environ['P'])/'experiments'/dest[3:]
        assert target.is_file(),dest
def main(raw):
    assert __debug__
    for tag in ['registration','fork','parts','interaction','results']:manifest(tag)
    cases=table('cases');turns=table('turns');events=table('events')
    assert (len(cases),len(turns),len(events))==(720,8160,3360)
    assert sum(int(r['ticks']) for r in cases)==1788449
    assert len(table('common'))==360 and len(table('predictions'))==432
    assert sum(int(r['samples']) for r in table('predictions'))==15120
    assert all((r['complete']=='1')==bool(r['whole_cm']) for r in cases)
    for m,n,ret in [('linked',72,816),('freeze',72,816),('rl',45,345),('rlhold',46,345),('mhe',36,288),('fixed',39,295)]:
        g=[r for r in cases if r['mode']==m]
        assert len(g)==72 and sum(int(r['complete']) for r in g)==n and sum(int(r['retained']) for r in g)==ret
    perf={r['mode']:r for r in table('performance')};assert len(perf)==10
    for m,r in perf.items():
        g=[v for v in cases if v['mode']==m];assert len(g)==72
        assert sum(int(v['planned']) for v in g)==816
        common=[v for v in table('common') if v['mode']==m]
        assert len(common)==36 and {v['cohort'] for v in common}=={'hard','wave','mixed'}
        assert math.isclose(statistics.mean(float(v['whole_cm']) for v in common),float(r['cm']),rel_tol=1e-9)
    assert math.isclose(float(perf['linked']['full_cm']),.84549131364,rel_tol=1.e-9)
    c=[v for v in table('paired') if v['active']=='linked']
    assert sum(v['reference']=='freeze' and float(v['whole_cm'])<0 for v in c)==72
    assert sum(v['reference']=='separate' and float(v['whole_cm'])<0 for v in c)==70
    assert abs(statistics.mean(float(v['time_pct']) for v in c if v['reference']=='separate')-1.8783)<.0001
    a=table('factorial');assert len(a)==36
    assert [sum(int(r[m+'_stable']) for r in a) for m in ['normal','hold_fast','hold_slow','hold_both']]==[35,30,35,21]
    assert len(table('original72'))==144
    records=list(cases)
    for name,n in [('dev_cases',40),('risk_cases',40),('repeat_cases',48),('interventions',240),
                   ('parts_interventions',144),('combination_interventions',36)]:
        r=table(name);assert len(r)==n;records+=r
    links=Links(raw)
    for doc in ('结果报告','README','记录索引'):links.feed((H/(doc+'.html')).read_text())
    assert len({v['raw'] for v in records})==len(records)==1268
    assert links.trajectories=={v['raw'] for v in records}
    if raw:
        manifest('exam')
        for row in records:
            f=H/row['raw'];assert digest(f)==row['sha256'],f
            out=json.loads(f.with_name('outcome.json').read_text())
            for k in ('mode','cohort','seed','route','scene'):assert out[k]==(int(row[k]) if k in ('route','seed') else row[k]),f
            assert out['stop']==row.get('stop','EVENT20')
    print('PASS: 720 formal, 80 development, 48 repeat, 420 intervention, 1268 unique paths, 8160 formal turns, 15120 derivative checks', 'including MAT hashes' if raw else 'without MAT')
if __name__=='__main__':main('--raw' in sys.argv)
