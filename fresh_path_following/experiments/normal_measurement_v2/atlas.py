"""Local, script-free curve atlas. One section per run, one set of axes per event."""
import html
import math
import numpy as np

THEME = """
*{box-sizing:border-box}body{margin:auto;padding:22px 24px 60px;max-width:1260px;color:#18344a;background:white;font:16px/1.6 system-ui,-apple-system,'PingFang SC',sans-serif;font-variant-numeric:tabular-nums}a{color:#075f8f;text-decoration-thickness:1px;text-underline-offset:3px}h1{font-size:26px;line-height:1.35;margin:5px 0 8px}h2{font-size:21px;margin:28px 0 5px}h3{font-size:18px;margin:2px 0 6px}p{margin:.5em 0}.muted,small{color:#455f73}small{font-size:14px}section,article{scroll-margin-top:15px}article{padding:19px 0;border-bottom:1px solid #ccdce5;break-inside:avoid}article:target{background:#fbf8f0}section>h2{border-top:3px solid #204961;padding-top:13px}.panels{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:12px}.panels svg{width:100%;height:auto;display:block}svg text{fill:#365369;font-size:12px}svg .head{font-weight:600;fill:#18344a;font-size:14px}.idx{display:flex;flex-wrap:wrap;gap:6px 12px;margin:8px 0}.idx a{font-size:14px}.h{color:#a03630}.b{color:#007466}.n{color:#546775}table{border-collapse:collapse;width:100%;font-size:15px}th,td{padding:7px;border-bottom:1px solid #dce5eb;text-align:center}th{background:#f2f6f7}code{font:13px/1.5 ui-monospace,monospace;overflow-wrap:anywhere}.nav{display:flex;gap:12px;flex-wrap:wrap;justify-content:space-between}.nav a{font-size:14px}strong.now{color:#0b6893}strong.wait{color:#b44b18}.guide{margin:10px 0 6px;color:#486070;font-size:14px}@media(max-width:920px){.panels{grid-template-columns:1fr;max-width:525px;margin:auto}body{padding:14px}table{font-size:13px}th,td{padding:5px 2px}h1{font-size:22px}}@media print{.idx,.nav a{display:none}article{break-inside:avoid}.panels{grid-template-columns:repeat(3,1fr);max-width:none}}
"""
NOW,HOLD,GRAY,GRID = '#0b6893','#bc5118','#526d80','#d9e4ea'
def text(x,y,s,a='middle',cls=''):
    return f'<text x="{x:.1f}" y="{y:.1f}" text-anchor="{a}" class="{cls}">{s}</text>'
def line(x,y,u,v,c=GRID):
    return f'<line x1="{x:.1f}" y1="{y:.1f}" x2="{u:.1f}" y2="{v:.1f}" stroke="{c}" stroke-width=".9"/>'
def path(xs,ys,c,dash='',width=2.25,step=False):
    q=[]
    for i,(x,y) in enumerate(zip(xs,ys)):
        if i>0 and step:
            q.append(f'H{x:.2f}V{y:.2f}')
        else:
            q.append(('M' if i==0 else 'L')+f'{x:.2f},{y:.2f}')
    style=f' stroke-dasharray="{dash}"' if dash else ''
    return f'<path d="{"".join(q)}" fill="none" stroke="{c}" stroke-width="{width}"{style} stroke-linejoin="round"/>'
def circle(x,y,c,r=3):
    return f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{r}" fill="{c}" stroke="white" stroke-width="1"/>'
def svg(head,content):
    return f'<svg role="img" aria-label="{head}" viewBox="0 0 360 222">'+text(10,19,head,'start','head')+content+'</svg>'
def ticks(a,b,n):
    s=(b-a)/n; m=10**math.floor(math.log10(s)); unit=min([i*m for i in [1,2,2.5,5,10] if i*m>=s-1e-10])
    return np.arange(math.ceil(a/unit),math.floor(b/unit)+1)*unit
def series(z,v,cut,auth=False):
    i=round(5*v.start_s)
    pre=z.iloc[i-5:i]
    dt=cut.dt_s.to_numpy()
    history=100*pre.alpha.to_numpy() if auth else 100*pre.ey.to_numpy()
    u=cut.now_alpha.to_numpy()*100 if auth else cut.now_cm.to_numpy()
    a=cut.hold_alpha.to_numpy()*100 if auth else cut.hold_cm.to_numpy()
    if auth: lo,hi=-4,104
    else:
        data=np.r_[u,a,history,0,v.measured_cm]
        pad=.10*max(np.ptp(data),.1)
        lo,hi=min(data)-pad,max(data)+pad
    def fx(t):return 44+300*(t+1)/4.2
    def fy(value):return 185-154*(value-lo)/(hi-lo)
    s=f'<rect x="{fx(0):.2f}" y="31" width="{fx(1)-fx(0):.2f}" height="154" fill="#faefdb"/>'
    for t in [-1,0,1,2,3.2]:
        s+=line(fx(t),31,fx(t),185,'#7b919d' if t in (0,1) else GRID)+text(fx(t),201,f'{t:g}')
    for n in ([0,25,50,75,100] if auth else ticks(lo,hi,5)):
        s+=line(44,fy(n),344,fy(n),GRID if n else '#869ba6')+text(38,fy(n)+4,f'{n:g}','end')
    s+=text(194,219,'相对触发时刻（s）')
    s+=path(fx(np.arange(-5,1)*.2),fy(np.r_[history,history[-1] if auth else u[0]]),GRAY,width=1.7,step=auth)
    for y,c,d in [(u,NOW,''),(a,HOLD,'6 3')]:
        x=dt if not auth else np.r_[0,dt]
        vals=y if not auth else np.r_[history[-1],y]
        s+=path(fx(x),fy(vals),c,d,2.0,auth)
        s+=circle(fx(dt[-1]),fy(y[-1]),c,2.7)
    if not auth:
        x,y=fx(0),fy(v.measured_cm)
        s+=f'<path d="M{x:.1f},{y-4:.1f}l4,4 -4,4 -4,-4z" fill="white" stroke="#18344a" stroke-width="1.6"/>'
    return svg('实际 RL 转向权（%）' if auth else '实际带符号横偏（cm）',s)

# Adapted from the local withdrawal_diagnosis/复现/atlas.py. Both branches now include true XY.
import pandas as pd
from scipy.io import loadmat
from study import HERE,COHORTS
def xy(ref,cut):
    mask=(ref[:,0]>=min(cut.now_s_m.min(),cut.hold_s_m.min())-.18)&(ref[:,0]<=max(cut.now_s_m.max(),cut.hold_s_m.max())+.18)
    x,y=ref[mask,1:3].T
    u=np.r_[x,cut.now_x_m,cut.hold_x_m];v=np.r_[y,cut.now_y_m,cut.hold_y_m]
    scale=min(276/np.ptp(u),136/np.ptp(v))
    def fx(x):return 194+scale*(x-(u.min()+u.max())/2)
    def fy(y):return 108-scale*(y-(v.min()+v.max())/2)
    s=''
    for j in ticks(u.min(),u.max(),4):
        s+=line(fx(j),31,fx(j),185)+text(fx(j),201,f'{j:g}')
    for j in ticks(v.min(),v.max(),4):
        s+=line(44,fy(j),344,fy(j))+text(39,fy(j)+4,f'{j:g}','end')
    s+=path(fx(x),fy(y),'#b1bfcd',width=3.4)
    s+=path(fx(cut.now_x_m),fy(cut.now_y_m),NOW,width=2.3)+path(fx(cut.hold_x_m),fy(cut.hold_y_m),HOLD,'5 3',2.3)
    s+=circle(fx(cut.now_x_m.iloc[0]),fy(cut.now_y_m.iloc[0]),'#18344a',3.6)+text(194,219,'X（m）')
    return svg('割台实际 XY · 横 X 纵 Y，等比例（m）',s)
def atlas():
    base=HERE/'summary';events=pd.read_csv(base/'withdrawals.csv');curves=pd.read_csv(base/'withdrawal_curves.csv')
    events['id']=[f'N{n:03}' for n in range(1,len(events)+1)]
    def label(q):return '立即有害' if q.harm else '立即有益' if q.help else '小差异'
    def grade(q):return 'h' if q.harm else 'b' if q.help else 'n'
    def rid(r,s):return f'R{r}-{s}'
    h=['<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>正常测量 · 双履带降权分叉</title><style>'+THEME+'</style><body id="top">',
       '<small>双履带大失配　/　正常测量　/　V2 持续更新　/　关闭微探测</small><h1>360 次降权的两条实走轨迹</h1>',
       '<p>点选路线和种子，再按弯号或时间查看。Δ 为立即降权减暂缓 1 s 的实际横偏 RMS，各取 3.2 s 内含两端共 17 点。Δ &gt; 1 cm 计立即有害，Δ &lt; −1 cm 计立即有益。其余计小差异。序号与逐事件表的数据行一致。</p>',
       '<p>左图浅灰色为参考，圆点是分叉起点。中图向路径左侧为正，菱形为当拍测量。灰线为前 1 s 的共同历史。右图显示实发权限。各事件的坐标范围随数据调整。</p>',
       '<p>当两种首拍混合命令有差别，基线减 RL 的首拍候选差与前三拍计划平均差异号时，标记暂缓。标记仅使用发令前信息。整趟验证见<a href="结果报告.html">实验报告</a>。</p>']
    guide='<p class="guide"><strong class="now">蓝实线 · 立即降权</strong>　<strong class="wait">橙虚线 · 暂缓 1 s</strong>　浅橙色为暂缓目标生效的 5 拍。</p>'
    for c,(routes,seeds) in COHORTS.items():
        h.append('<h2>'+('配对组 · 192 次' if c=='paired' else '新路线组 · 168 次')+'</h2><table><tr><th>路线 / 种子</th>'+''.join(f'<th>{s}</th>' for s in seeds)+'</tr>')
        for r in routes:
            h.append(f'<tr><th>{r}</th>'+''.join(f'<td><a href="#{rid(r,s)}">{len(a)} 次</a></td>' for s,a in events[events.route==r].groupby('seed'))+'</tr>')
        h.append('</table>')
    for (r,s),group in events.groupby(['route','seed']):
        uid=rid(r,s);rel=f'runs/{group.cohort.iloc[0]}/r{r}_shock/{s}/online/trajectory.mat'
        data=loadmat(HERE/rel,simplify_cells=True,variable_names=['trace','names','reference'])
        z=pd.DataFrame(data['trace'],columns=data['names'])
        h.append(f'<section id="{uid}"><h2>路线 {r}　种子 {s}　·　{len(group)} 次</h2><div class="nav"><a href="{rel}">原始 trajectory.mat</a><a href="#top">返回路线目录 ↑</a></div><code>{rel}</code><div class="idx">')
        for q in group.itertuples():
            h.append(f'<a href="#{q.id}" class="{grade(q)}">{q.id} · 弯 {q.turn} · {q.start_s:.1f} s · {label(q)}</a>')
        h.append('</div>')
        for q in group.itertuples():
            cut=curves[(curves.route==r)&(curves.seed==s)&(curves.start_s==q.start_s)]
            assert len(cut)==17
            decision='标记暂缓' if q.marked else '未标记'
            h.append(f'<article id="{q.id}"><div class="nav"><h3>{q.id}　{r} / {s}　第 {q.turn} 弯　{q.start_s:.1f} s　<span class="{grade(q)}">{label(q)}　Δ {q.delta_cm:+.2f} cm</span></h3><div><a href="#{uid}">本趟事件</a>　<a href="#top">目录 ↑</a></div></div>')
            h.append(f'<p>{decision}　·　首拍差 {q.gap1_m_s:+.4f} m/s　·　前三拍平均差 {q.gap3mean_m_s:+.4f} m/s　·　立即 / 暂缓 RMS 为 {q.now_RMS_cm:.2f} / {q.hold_RMS_cm:.2f} cm</p>')
            h.append(guide+'<div class="panels">'+xy(data['reference'],cut)+series(z,q,cut)+series(z,q,cut,True)+'</div></article>')
        h.append('</section>')
    (HERE/'分叉图册.html').write_text(''.join(h)+'</body></html>')
if __name__=='__main__':atlas()
