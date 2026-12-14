"""Read-only study checks, standard library. --raw requires the original local drives."""
from inventory import ROOT,sha,rows
from register import verify,P
from collections import Counter
from html.parser import HTMLParser
from urllib.parse import unquote
import sys,json
def check(raw=False):
    if not __debug__:raise RuntimeError("Run without -O")
    verify()
    for folder in ['extended/locked.json','results_sha256.json']:
        for f,h in json.loads((ROOT/folder).read_text()).items():
            if sha(ROOT/f)!=h:raise ValueError(f)
    expected={'records':1104,'cases':1104,'turns':6624,'events':2208,'v4_replay':12,'retention':1200,
              'probe_curve':124800,'probe_events':2400,'forks':432,'long_cases':72,'long_records':72,
              'long_turns':1584,'long_visits':720,'segments':5040,'repeat_forks':240,'exit_forks':240,'raw_files':3372}
    for file,n in expected.items():assert len(rows(file))==n,file
    r=rows('records')
    assert sum(int(x['ticks']) for x in r)==1897722
    assert sum(int(x['ticks']) for x in rows('long_records'))==438947
    assert Counter(x['cohort'] for x in r)=={'pilot':112,'reverse':56,'design':48,'test':888}
    key=lambda x:(x['cohort'],x['pattern'],x['route'],x['seed'],x['mode'])
    for a,b in [('records','cases'),('long_records','long_cases')]:
        assert len(set(map(key,rows(a))))==len(rows(a)) and set(map(key,rows(a)))==set(map(key,rows(b)))
    assert min(float(x['duration_s']) for x in rows('long_cases'))>=900
    class Links(HTMLParser):
        def handle_starttag(self,tag,attrs):
            ref=dict(attrs).get('href' if tag=='a' else 'src','')
            if not ref or ref.startswith('#') or ('runs/' in ref and not raw):return
            dest=unquote(ref.split('#')[0])
            file=P/'experiments'/dest[3:] if dest.startswith('../') else ROOT/dest
            assert file.is_file(),file
    for name in ['结果报告','README','记录索引']:Links().feed((ROOT/(name+'.html')).read_text())
    print('PASS protocols, scheduled visits, score tables, figures, report and links')
    if raw:
        dat={r['path']:r['sha256'] for r in rows('raw_files')}
        assert set(dat)=={str(f.relative_to(ROOT)) for f in (ROOT/'runs').rglob('*') if f.is_file() and f.suffix in ['.mat','.json']}
        for file,digest in dat.items():
            if sha(ROOT/file)!=digest:raise ValueError(file)
        for z in rows('v4_replay'):assert sha(P/'experiments'/z['source'][3:])==z['sha256']
        print('PASS 2,100 MAT and 1,272 JSON files, 12 historical V4 sources')
if __name__=='__main__':check('--raw' in sys.argv)
