"""Static checks and optional raw-file audit without MATLAB, NumPy or network."""
from inventory import ROOT,sha,rows
from lock6 import verify,P
from html.parser import HTMLParser
from urllib.parse import unquote
import sys,json
def check(raw=False):
    if not __debug__:raise RuntimeError("Run without -O")
    verify()
    for f in ['transfer/frozen.json','speed/frozen.json','results_sha256.json']:
        for file,h in json.loads((ROOT/f).read_text()).items():
            assert sha(ROOT/file)==h,file
    n=ticks=ok=0
    for k,target in dict(pilot=108,drive=96,design=144,adapt=72,longrun=72,test=648,recheck=18,transfer=48,timing=72,speedtest=168,continued=24).items():
        cases=rows(k+'_cases');files=rows(k+'_records');turns=rows(k+'_turns')
        m=22 if k in ['transfer','longrun','continued'] else 6
        assert len(cases)==len(files)==target and len(turns)==m*target
        key=lambda z:(z['pattern'],str(z['route']),str(z['seed']),z['mode'])
        expected=json.loads((ROOT/('speed' if k in ['speedtest','timing','continued'] else '')/(k+'.json')).read_text())
        assert len(expected)==target and set(map(key,cases))==set(map(key,files))==set(map(key,expected)) and len(set(map(key,cases)))==target
        for r in cases:
            assert int(r['retained'])<=m and int(r['planned_exits'])==m
            if r['mode']=='joint':assert int(r['complete'])==1 and int(r['joint'])==m
            ok+=int(r['complete']);ticks+=int(r['ticks']);n+=1
    assert (n,ticks,ok)==(1470,3172149,1461)
    for k,num in [('forks',384),('streams',192),('action_predictions',31542),('confirmation_action',63048),('confirmation_trials',48),('timing_overruns',31),('pilot_replay',18),('raw_files',3462)]:
        with (ROOT/'summary'/f'{k}.csv').open('rb') as f:assert sum(1 for line in f)-1==num,k
    assert all(t['tick']=='1' for t in rows('timing_overruns'))
    class Links(HTMLParser):
        def handle_starttag(self,tag,attrs):
            ref=dict(attrs).get('href' if tag=='a' else 'src','')
            if not ref or ref.startswith('#') or ('runs/' in ref and not raw):return
            dest=unquote(ref.split('#')[0])
            file=P/'experiments'/dest[3:] if dest.startswith('../') else ROOT/dest
            assert file.is_file(),file
    for name in ['结果报告','README','记录索引']:Links().feed((ROOT/(name+'.html')).read_text())
    print('PASS locked protocols, 1,470 trips, 3,172,149 control rows, forecasts, links and figures')
    if raw:
        data={r['path']:r['sha256'] for r in rows('raw_files')}
        assert set(data)=={str(f.relative_to(ROOT)) for f in (ROOT/'runs').rglob('*') if f.is_file() and f.suffix in ['.mat','.json']}
        for file,h in data.items():assert sha(ROOT/file)==h,file
        for z in rows('pilot_replay'):assert sha(P/'experiments'/z['old'][3:])==z['sha256']
        print('PASS 1,968 MAT and 1,494 JSON files, 18 historical matched runs')
if __name__=='__main__':check('--raw' in sys.argv)
