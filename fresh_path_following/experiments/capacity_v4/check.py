"""Read-only checks for the report and all local evidence. Python standard library only."""
from inventory import ROOT,rows,sha
from lock import locked,P
from pathlib import Path
from html.parser import HTMLParser
from urllib.parse import unquote
from collections import Counter
import json,sys
def check(raw=False):
    if not __debug__:raise RuntimeError('Use Python without -O')
    locked()
    for f,want in json.loads((ROOT/'results_sha256.json').read_text()).items():
        if sha(ROOT/f)!=want:raise ValueError(f)
    counts={'cases':864,'turns':5184,'events':1728,'records':864,'shifts':72,'payload':36,'experience':432,
            'experience_records':468,'conditional':96,'replication':16,'isolated_turns':360,'raw_files':2918}
    for f,n in counts.items():assert len(rows(f))==n,(f,n)
    records=rows('records')
    key=lambda x: (x['cohort'],x['route'],x['seed'],x['mode'])
    assert len(set(map(key,records)))==864 and set(map(key,records))==set(map(key,rows('cases')))
    assert sum(int(r['ticks']) for r in records)==1590018
    assert Counter(q['batch'] for q in records)=={'reuse':72,'development':108,'geometry':108,'servo':72,'holdout':504}
    assert Counter(r['mode'] for r in records if r['cohort']=='test')=={j['mode']:24 for j in json.loads((ROOT/'holdout.json').read_text())}
    def resolve(f):
        return P/'experiments'/f[3:] if f.startswith('../') else ROOT/f
    class VerifyLinks(HTMLParser):
        def handle_starttag(self, tag, attrs):
            url=dict(attrs).get('href' if tag=='a' else 'src')
            if not url or url.startswith('#') or ('runs/' in url and not raw):return
            f=unquote(url).split('#')[0];assert resolve(f).is_file(),f
    for name in ['结果报告.html','README.html','记录索引.html']:
        VerifyLinks().feed((ROOT/name).read_text())
    print('PASS main comparisons, fork counts, result snapshots and links')
    if raw:
        files={r['path']:r['sha256'] for r in rows('raw_files')};assert len(files)==2918
        for f,digest in files.items():
            assert f.startswith(('runs/','../feedback_v3/runs/')) and sha(resolve(f))==digest,f
        assert {str(f.relative_to(ROOT)) for f in (ROOT/'runs').rglob('*') if f.is_file() and f.suffix in ['.mat','.json']}=={x for x in files if x.startswith('runs/')}
        print('PASS 1,840 local and 72 reused MAT files and 1,006 JSON files')
if __name__=='__main__':check('--raw' in sys.argv)
