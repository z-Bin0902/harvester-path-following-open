"""Small portable case viewer for the report. Original .mat links resolve in the local checkout."""
from common import *
import base64,zlib
from itertools import groupby
def build():
    sets=[];scores=tab('cases').set_index('raw')
    for path,block in groupby(jobs(),name):
        group={};start=None
        for q in block:
            f=file(q);raw=str(f.relative_to(H));s=scores.loc[raw]
            d=mat(f,'trace','reference','gates');t=d['trace'];g=d['gates']
            if not start:
                k=18 if len(g)==22 else 2 if len(g)==6 else 0
                start=float(g[k,0]-4);stop=float(g[k,3]+12)
                r=d['reference'];ref=r[(r[:,0]>=start)&(r[:,0]<stop)][::5,1:3]
            p=t[(t[:,1]>=start)&(t[:,1]<=stop)]
            a=np.c_[p[:,1],p[:,4:6],100*p[:,2],p[:,40]]
            group[q['mode']]=[raw, None if not s.complete else round(s.whole_cm,3),int(s.retained),int(s.planned),
                np.round(a,3).tolist(),round(s.duration_s,1)]
        sets.append(dict(co=q['cohort'],id=q['scene'],seed=q['seed'],turn=k+1,ref=np.round(ref,3).tolist(),arms=group))
    assert len(sets)==96
    dataset=dict(cases=sets,keys=scene,arms=names,palette=colors)
    packed=base64.b64encode(zlib.compress(json.dumps(dataset,separators=(',',':'),ensure_ascii=False).encode(),9)).decode()
    (H/'逐场对照.html').write_text((H/'viewer.template').read_text().replace('DATA_STREAM',packed))
    with (H/'记录索引.html').open('w') as f:
        f.write('<!doctype html><html lang=zh-CN><meta charset=utf-8><title>原始记录索引</title><style>'+(H/'style.css').read_text()+'</style><h1>本机原始轨迹</h1><p><a href="结果报告.html">图文报告</a>　<a href="逐场对照.html">逐场对照</a>　原始记录保存在本机 runs。中止用停止原因标识。</p>')
        for table in ('cases','intervention'):
            f.write('<h2>'+('闭环控制器' if table=='cases' else '同状态分叉')+'</h2>')
            for r in tab(table).itertuples():
                f.write(f'<div><a href="{r.raw}">{scene[r.cohort]}　{r.scene}　{r.seed}　{names[r.mode]}</a>　{getattr(r,"stop","暂缓升速")}</div>')
        f.write('</html>')
if __name__=='__main__':build()
