"""Verify this local archive with the Python standard library. Do not use -O."""
from inventory import ROOT,sha,rows
import json,os,re,sys
from pathlib import Path
from html.parser import HTMLParser
from urllib.parse import unquote
P=Path(os.environ.get('P',ROOT.parents[1])).resolve()
def read(n):return json.loads((ROOT/n).read_text(encoding='utf-8'))
def local(name):return P/'experiments'/name[3:] if name.startswith('../') else ROOT/name
def check(raw=False):
    if not __debug__:raise RuntimeError('Run without -O')
    for manifest in ['registered.json','speed/registered.json','review_sha256.json','results_sha256.json']:
        for name,digest in read(manifest).items():assert sha(local(name))==digest,name
    ledger={r['path']:r['sha256'] for r in rows('raw_files')}
    assert len(ledger)==2540 and sum(p.endswith('.mat') for p in ledger)==1520
    counts=dict(dev=56,cycles=28,test=168,long=168,mirror=72,stress=180,follow=72,confirm=72,reversed=72,review=132)
    ok=n=ticks=turns=good=over=queries=0;routes=set();seeds=set()
    for k,b in counts.items():
        schedule=read(k+'.json');cases=rows(k+'_cases');files=rows(k+'_records')
        def key(z):return (z.get('origin',k),int(z['route']),z['pattern'],int(z['seed']),z['mode'])
        assert len(files)==len(schedule)==len(cases)==len(set(map(key,cases)))==b
        assert list(map(key,files))==list(map(key,schedule))==list(map(key,cases))
        if k not in ['mirror','stress','reversed','review']:
            rs={s['route'] for s in schedule};ss={s['seed'] for s in schedule}
            assert not (routes&rs or seeds&ss)
            routes.update(rs);seeds.update(ss)
        t0=turns
        for r,f,q in zip(cases,files,schedule):
            n+=1;ok+=int(r['complete']);ticks+=int(r['ticks']);good+=int(r['joint']);over+=int(r['over200'])
            expected=22 if len(q['pattern'])==11 else 6;turns+=expected
            assert int(r['joint'])<=int(r['retained'])<=int(r['planned_exits'])==expected
            assert not int(r['fail']) and not int(r['over_hot']) and int(f['ticks'])==int(r['ticks'])
            assert f['mat']==f"runs/{k}/{q['scene']}/{q['seed']}/{q['mode']}/trajectory.mat"
            assert ledger[f['mat']]==f['sha256'] and ledger[f['mat'].replace('trajectory.mat','outcome.json')]==f['outcome_sha256']
            if k=='review':assert f['matched'] in ledger
        assert len(rows(k+'_turns'))==turns-t0 and len(rows(k+'_events'))==(turns-t0)//2-b
        if k in ['long','mirror','confirm','reversed']:
            records=rows(k+'_question_records')
            assert len(records)==b
            for r in records:
                assert ledger[r['mat']]==r['sha256'] and int(r['n'])==8*int(r['starts'])
                queries+=int(r['n'])
    assert (n,ok,ticks,turns,good,over,queries)==(1020,1020,3731098,13480,13480,23,1012000)
    assert len(routes)==20 and len(seeds)==14
    for k,count in dict(matched=1008,matched_records=48,velocity_records=48,mirror_links=72,reversed_links=72,dev_replay=8,cycles_replay=4,lag_trips=36,repeat=48,overruns=17,review_overruns=6).items():
        assert len(rows(k))==count,k
    for k in ['matched_records','velocity_records']:
        for r in rows(k):assert ledger[r['mat']]==r['sha256']
    assert sum(int(r['n']) for r in rows('velocity'))==15694
    assert all(r['row']=='1' for r in rows('overruns')+rows('review_overruns'))
    assert len(list((ROOT/'figures').glob('*.png')))==14 and len(list((ROOT/'summary').glob('*.csv')))==150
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
    print('PASS V8 and V8.1 manifests, 1020 trips, 13480 turns, 3731098 ticks, 1012000 action branches, 150 CSVs, 14 figures and links')
    if raw:
        assert set(ledger)=={str(f.relative_to(ROOT)) for f in (ROOT/'runs').rglob('*') if f.suffix in ['.mat','.json']}
        for p,h in ledger.items():assert sha(ROOT/p)==h,p
        for k in ['dev','cycles']:
            for r in rows(k+'_replay'):assert sha(local(r['old']))==r['sha256']
        print('PASS 1520 MAT, 1020 JSON and 12 previous trips')
if __name__=='__main__':check('--raw' in sys.argv)
