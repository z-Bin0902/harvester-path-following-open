"""Verify this local archive with the Python standard library. Do not use -O."""
from inventory import ROOT,sha,rows
import json,os,re,sys
from pathlib import Path
from html.parser import HTMLParser
from urllib.parse import unquote
P=Path(os.environ.get('P',ROOT.parents[1])).resolve()
def read(n):return json.loads((ROOT/n).read_text(encoding='utf-8'))
def local(name):return P/name[6:] if name.startswith('../../') else P/'experiments'/name[3:] if name.startswith('../') else ROOT/name
def check(raw=False):
    if not __debug__:raise RuntimeError('Run without -O')
    for manifest in ['registered.json','results_sha256.json']:
        for name,digest in read(manifest).items():assert sha(local(name))==digest,name
    ledger={r['path']:r['sha256'] for r in rows('raw_files')}
    assert len(ledger)==1304 and sum(p.endswith('.mat') for p in ledger)==848
    counts=dict(dev=48,short=96,long=96,mirror=96,stress=120)
    ok=n=ticks=turns=good=over=queries=0;routes=set();seeds=set()
    for k,b in counts.items():
        schedule=read(k+'.json');cases=rows(k+'_cases');files=rows(k+'_records')
        def key(z):return (z['scene'],int(z['route']),z['pattern'],int(z['seed']),z['mode'])
        assert len(files)==len(schedule)==len(cases)==len(set(map(key,cases)))==b
        assert list(map(key,files))==list(map(key,schedule))==list(map(key,cases))
        if k not in ['mirror','stress']:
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
            assert ledger[f['mat']]==f['sha'] and ledger[f['mat'].replace('trajectory.mat','outcome.json')]==f['outcome']
            queries+=int(f['checked'])
        assert len(rows(k+'_turns'))==turns-t0 and len(rows(k+'_events'))==(turns-t0)//2-b
        if k in ['long','mirror','short']:
            assert len(rows(k+'_bench'))==(b if k=='short' else b//2)*101
    assert (n,ok,ticks,turns,good,over,queries)==(456,456,1837499,6576,6576,13,29309)
    assert len(routes)==10 and len(seeds)==8
    for k,count in dict(links=96,dev_replay=8,prefix_files=96,contrast_files=96,forecast=18034,response=576,fork_files=96,fork=2304,exit_files=48,exits=576,split_files=48,split=1152).items():
        assert len(rows(k))==count,k
    for k in ['prefix','contrast','fork','exit','split']:
        for r in rows(k+'_files'):assert ledger[r['mat']]==r['sha256']
    assert sum(int(r['n']) for r in rows('contrast_files'))==18087
    assert sorted(int(r['row']) for r in rows('dev_overruns')+rows('short_overruns'))==[1]*12+[21]
    assert len(list((ROOT/'figures').glob('*.png')))==12 and len(list((ROOT/'summary').glob('*.csv')))==77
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
    print('PASS V9 manifests, 456 trips, 6576 turns, 1837499 ticks, 108363 action branches, 4032 closed-loop branches, 77 CSVs, 12 figures and links')
    if raw:
        assert set(ledger)=={str(f.relative_to(ROOT)) for f in (ROOT/'runs').rglob('*') if f.suffix in ['.mat','.json']}
        for p,h in ledger.items():assert sha(ROOT/p)==h,p
        for r in rows('dev_replay'):assert sha(local(r['old']))==r['sha']
        for r in rows('prefix_files'):assert sha(local(r['source']))==r['old_sha']
        print('PASS 848 MAT, 456 JSON and 96 referenced V8.1 trajectories')
if __name__=='__main__':check('--raw' in sys.argv)
