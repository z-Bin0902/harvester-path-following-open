"""Offline archive check. Requires only the Python standard library, without -O."""
from inventory import ROOT,sha,rows
import json,os,re,sys,math
from pathlib import Path
from html.parser import HTMLParser
from urllib.parse import unquote
P=Path(os.environ.get('P',ROOT.parents[1])).resolve()
def read(n):return json.loads((ROOT/n).read_text(encoding='utf-8'))
def local(name):return P/name[6:] if name.startswith('../../') else P/'experiments'/name[3:] if name.startswith('../') else ROOT/name
def check(raw=False):
    if not __debug__:raise RuntimeError('Run without -O')
    for manifest in ['registered.json','challenge_sha.json','followup/frozen.json','reserve/frozen.json','recovery/frozen.json','results_sha256.json']:
        for name,digest in read(manifest).items():assert sha(local(name))==digest,name
    ledger={r['path']:r['sha256'] for r in rows('raw_files')}
    assert len(ledger)==3288 and sum(p.endswith('.mat') for p in ledger)==1728
    counts=dict(dev=72,refine=72,span=72,short=144,load=72,long=120,mirror=120,opposite=24,stress=96,review=60,sharp=96,confirm=108,
        plusshort=24,plusload=12,pluslong=24,plusmirror=24,plusopposite=12,plusstress=48,plusreview=60,plussharp=24,
        hardtest=72,safeconfirm=24,safesharp=12,safelong=12,safemirror=12,retest=96,redohardtest=24,redolong=12,redomirror=12)
    ok=n=ticks=turns=good=over=queries=0;routes=set();seeds=set()
    for k,b in counts.items():
        schedule=read(k+'.json');cases=rows(k+'_cases');files=rows(k+'_records')
        def key(z):return (z['scene'],int(z['route']),z['pattern'],int(z['seed']),z['mode'])
        assert len(files)==len(schedule)==len(cases)==len(set(map(key,cases)))==b
        assert list(map(key,files))==list(map(key,schedule))==list(map(key,cases))
        if k in ['long','short','sharp','confirm','hardtest','retest']:
            rs={s['route'] for s in schedule};ss={s['seed'] for s in schedule}
            assert not (routes&rs or seeds&ss) and len(rs)==4 and len(ss)==3
            routes.update(rs);seeds.update(ss)
        t0=turns
        for r,f,q in zip(cases,files,schedule):
            n+=1;ok+=int(r['complete']);ticks+=int(r['ticks']);good+=int(r['joint']);over+=int(r['over200'])
            expected=22 if len(q['pattern'])==11 else 6;turns+=expected
            assert int(r['joint'])<=int(r['retained'])<=int(r['planned_exits'])==expected
            assert int(f['ticks'])==int(r['ticks'])
            assert int(r['stable'])==int(bool(r['peak620']) and float(r['peak620'])<=5+1e-10)
            assert (r['complete']=='1')==(r['stop']=='END')
            assert f['mat']==f"runs/{k}/{q['scene']}/{q['seed']}/{q['mode']}/trajectory.mat"
            assert ledger[f['mat']]==f['sha'] and ledger[f['mat'].replace('trajectory.mat','outcome.json')]==f['outcome']
            queries+=int(f['checked'])
        assert len(rows(k+'_turns'))==turns-t0 and len(rows(k+'_events'))==(turns-t0)//2-b,k
        if (ROOT/'summary'/(k+'_exam.csv')).exists():
            a=rows(k+'_exam');assert len(rows(k+'_bench'))==len(a)*101
            assert all(int(r['n'])==156 and (not r['steps'] or abs(float(r['steps'])-5*float(r['sec']))<1e-8) for r in a)
    assert n==1560 and turns==17424 and len(routes)==24 and len(seeds)==18
    assert [n,ok,ticks,turns,good,over,queries]==[sum(int(i[k]) for i in rows('totals')) for k in ['n','complete','ticks','planned_exits','joint','over200','checked']]
    assert len(rows('overruns'))==over and len(rows('branches'))==48*7 and len(rows('response'))==13200
    for k,b in [('probe_files',84),('branch_files',48)]:
        assert len(rows(k))==b
        for r in rows(k):assert ledger[r['mat']]==r['sha256']
    assert sum(int(r['n']) for r in rows('probe_files'))==6351
    assert len(rows('sharp_levels'))==60
    groups={(r['group'],r['mode']):r for r in rows('groups')}
    pairs=rows('pairs')
    for group in ['long','mirror','retest_AHA','retest_ABA','confirm_AHA','confirm_ABA','hardtest_AHA','hardtest_ABA']:
        for mode in (['deep','trust'] if group.startswith(('long','mirror','confirm')) else ['trust','reserve','recover'] if group.startswith('retest') else ['trust','reserve']):
            a,b=groups[group,mode],groups[group,'direct'];p=[v for v in pairs if v['group']==group and v['base']=='direct' and v['mode']==mode]
            assert len(p)==int(a['n'])==int(b['n'])
            for c in ['last_out_cm','last_second','new6','rms620','whole_RMS_cm']:
                if a[c] and all(r[c] for r in p):assert abs(float(a[c])-float(b[c])-sum(float(r[c]) for r in p)/len(p))<1e-7
    def link(ref):
        if not ref or ref.startswith('#') or (ref.startswith('runs/') and not raw):return
        f=local(unquote(ref.split('#')[0]));assert f.is_file(),f
    class Links(HTMLParser):
        def handle_starttag(self,tag,attrs):
            if tag in ['img','a']:link(dict(attrs).get('href' if tag=='a' else 'src',''))
    for f in ['结果报告','README','记录索引']:
        Links().feed((ROOT/(f+'.html')).read_text())
        if (ROOT/(f+'.md')).exists():
            for url in re.findall(r'\]\(([^)\n]+)\)',(ROOT/(f+'.md')).read_text()):link(url)
    print('PASS V10 protocols and links.',n,'trials,',ok,'completed,',turns,'scheduled turns,',good,'joint,',ticks,'ticks,',queries,'sampled forecasts,',over,'overruns, 31755 action branches, 336 closed-loop branches.')
    if raw:
        assert set(ledger)=={str(f.relative_to(ROOT)) for f in (ROOT/'runs').rglob('*') if f.suffix in ['.mat','.json']}
        for p,h in ledger.items():assert sha(ROOT/p)==h,p
        print('PASS 1728 MAT and 1560 JSON files')
if __name__=='__main__':check('--raw' in sys.argv)
