"""Read-only verification. No MATLAB, NumPy, permissions or toolboxes required."""
from inventory import ROOT,rows,sha
from html.parser import HTMLParser
from urllib.parse import unquote
from pathlib import Path
import json,re,sys,os
P=Path(os.environ.get('P',ROOT.parents[1]))
def read(f):return json.loads(f.read_text(encoding='utf-8'))
def local(name):
    return P/'experiments'/name[3:] if name.startswith('../') else ROOT/name
def check(raw=False):
    if not __debug__:raise RuntimeError('Run without -O')
    for m in ['registered.json','slip/registered.json','results_sha256.json']:
        for p,digest in read(ROOT/m).items():assert sha(local(p))==digest,p
    counts={'dev':180,'tune':100,'test':396,'longrun':48,'extra':252,'repeat':72}
    n=ticks=ok=over=good=turns=0;routes=[];seeds=[]
    ledger={r['path']:r['sha256'] for r in rows('raw_files')}
    key=lambda q:(int(q['route']),q['pattern'],int(q['seed']),q['mode'])
    for k,b in counts.items():
        schedule=read(ROOT/(k+'.json'));cases=rows(k+'_cases');files=rows(k+'_records');ts=rows(k+'_turns')
        expected=22 if k in ('longrun','repeat') else 6
        assert len(files)==len(cases)==len(schedule)==len(set(map(key,cases)))==b
        assert set(map(key,cases))==set(map(key,schedule))==set(map(key,files))
        assert len(ts)==b*expected and len(rows(k+'_events'))==b*(expected//2-1)
        if k!='tune':
            for bag,name in [(routes,'route'),(seeds,'seed')]:
                now={r[name] for r in schedule}
                assert all(not now.intersection(v) for v in bag)
                bag.append(now)
        for r in cases:
            n+=1;ok+=int(r['complete']);ticks+=int(r['ticks']);turns+=expected;good+=int(r['joint']);over+=int(r['over200'])
            assert int(r['joint'])<=int(r['retained'])<=expected and not int(r['fail'])
        for r in files:
            assert ledger[r['mat']]==r['sha256']
            assert ledger[r['mat'].replace('trajectory.mat','outcome.json')]==r['outcome_sha256']
    assert (n,ok,ticks,turns,good,over)==(1048,1048,2298919,8208,8208,23)
    sizes=dict(overruns=23,prefix=24,fork=264,matched=864,matched_records=48,dev_replay=20,action_records=48,repeat_action_records=72,actions=66084,repeat_actions=98544,raw_files=2330)
    for k,count in sizes.items():
        with (ROOT/'summary'/f'{k}.csv').open('rb') as f:assert sum(1 for _ in f)==count+1,k
    for k in ['prefix','matched_records','action_records','repeat_action_records']:
        for r in rows(k):assert ledger[r['mat']]==r['sha256']
    assert len(list((ROOT/'figures').glob('*.png')))==8 and len(list((ROOT/'summary').glob('*.csv')))==107
    assert len(ledger)==2330
    def link(ref):
        if not ref or ref.startswith('#') or (ref.startswith('runs/') and not raw):return
        f=local(unquote(ref.split('#')[0]));assert f.is_file(),f
    class Links(HTMLParser):
        def handle_starttag(self,tag,attrs):
            if tag in ['img','a']:link(dict(attrs).get('href' if tag=='a' else 'src',''))
    for n in ['结果报告','README','记录索引']:
        Links().feed((ROOT/(n+'.html')).read_text())
        if (ROOT/(n+'.md')).exists():
            for url in re.findall(r'\]\(([^)\n]+)\)',(ROOT/(n+'.md')).read_text()):link(url)
    print('PASS V7 and V7.1 manifests, 1048 trips, 8208 turns, 2298919 ticks, 164628 action branches, 107 CSVs, figures and links')
    if raw:
        assert set(ledger)=={str(f.relative_to(ROOT)) for f in (ROOT/'runs').rglob('*') if f.suffix in ['.mat','.json']}
        for p,h in ledger.items():assert sha(ROOT/p)==h,p
        for r in rows('dev_replay'):assert sha(local(r['old']))==r['sha256']
        for r in rows('prefix'):assert sha(P/'experiments/action_v6'/r['old'])==r['old_hash']
        print('PASS 1258 MAT, 1072 JSON, 20 previous trips and 24 historical prefixes')
if __name__=='__main__':check('--raw' in sys.argv)
