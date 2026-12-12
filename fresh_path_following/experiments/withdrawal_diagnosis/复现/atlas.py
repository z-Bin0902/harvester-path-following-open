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
def xy(z,g,r,v,cut):
    start,_,_,end=g[v.turn-1]
    act=z[z.station.between(start-.3,end+.3)]
    pts=r[(r[:,0]>=start-.3)&(r[:,0]<=end+.3)][::3,1:3]
    xy=act[['x','y']].to_numpy()
    both=np.vstack([xy,pts])
    mid=(both.min(0)+both.max(0))*.5
    k=min(285/np.ptp(both[:,0]),140/np.ptp(both[:,1]))
    def fx(m):return 193+(m-mid[0])*k
    def fy(m):return 108-(m-mid[1])*k
    s=''
    for n in ticks(mid[0]-145/k,mid[0]+145/k,5):
        s+=line(fx(n),31,fx(n),185)+text(fx(n),202,f'{n:g}')
    for n in ticks(mid[1]-76/k,mid[1]+76/k,4):
        s+=line(40,fy(n),346,fy(n))+text(34,fy(n)+4,f'{n:g}','end')
    s+=path(fx(xy[:,0]),fy(xy[:,1]),'#7897a9',width=2.6)
    s+=path(fx(pts[:,0]),fy(pts[:,1]),'#18344a','4 3',1.05)
    s+=path(fx(cut.x_now_m),fy(cut.y_now_m),NOW,width=3.5)
    s+=circle(fx(cut.x_now_m.iloc[0]),fy(cut.y_now_m.iloc[0]),NOW,4.5)
    return svg('主线割台 XY · 等比例，横 X 纵 Y（m）',s)
def series(z,v,cut,auth=False):
    i=v.trace_row-1
    pre=z.iloc[i-5:i]
    dt=cut.dt_s.to_numpy()
    history=100*pre.alpha.to_numpy() if auth else 100*pre.ey.to_numpy()
    u=cut.alpha_now.to_numpy()*100 if auth else cut.ey_now_cm.to_numpy()
    a=cut.alpha_hold.to_numpy()*100 if auth else cut.ey_hold_cm.to_numpy()
    if auth: lo,hi=-4,104
    else:
        data=np.r_[u,a,history,0,v.meas_ey_cm]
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
        x,y=fx(0),fy(v.meas_ey_cm)
        s+=f'<path d="M{x:.1f},{y-4:.1f}l4,4 -4,4 -4,-4z" fill="white" stroke="#18344a" stroke-width="1.6"/>'
    return svg('实际 RL 转向权（%）' if auth else '实际带符号横偏（cm）',s)

def create(out,v2,events,curves,traces):
    from os.path import relpath
    from urllib.parse import quote
    def typename(l):return {1:'有害',-1:'有益',0:'小差异'}[l]
    def cl(l):return {1:'h',-1:'b',0:'n'}[l]
    def runid(r,s):return f'R{r}-{s}'
    guide='<p class="guide"><strong class="now">蓝实线 · 立即降权</strong>　<strong class="wait">橙虚线 · 暂缓 1 s</strong>　灰线为共同历史，菱形为当拍测量横偏，浅色区间为暂缓约束期。</p>'
    h=['<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>双履带 · 195 个同状态分叉</title><style>'+THEME+'</style><body id="top">',
       '<small>收获机路径跟踪　/　V2　/　E4 · forecast</small><h1>195 个同状态分叉的实走曲线</h1>',
       '<p>选一趟查看弯号和触发时刻。每个事件的 Δ 为立即降权减暂缓 1 s 的实际横偏 RMS，观察 3.2 s，含两端共 17 点。Δ &gt; 1 cm 计立即有害，Δ &lt; −1 cm 计立即有益。其余计小差异。</p>',
       '<p>左图灰蓝线为主线实走，深色虚线为参考，圆点和蓝段标出触发位置与随后 3.2 s。暂缓分支只存了横偏和权限。中图向路径左侧为正，右图逐拍保持，0 s 前补画了 1 s 历史。各图纵轴按数据取值。</p>',
       '<p>“标记”是回看这批记录后提出的候选筛选条件。首拍混合命令不同时，若纵向和侧向速度读数均沿用上一拍，或基线与 RL 的首拍命令差和前三拍计划平均差异号，则标记暂缓。未标记时沿用主线。图中两条曲线始终来自原始实走数据。</p>',guide,
       '<p><a href="#F009">同弯有益 F009</a>　<a href="#F011">同弯有害 F011</a>　<a href="#F072">最大收益 F072</a>　<a href="#F180">最大损失 F180</a>　<a href="#F117">误报 F117</a></p>',
       '<table><tr><th>路线 / 种子</th>'+''.join(f'<th>{s}</th>' for s in sorted(events.seed.unique()))+'</tr>']
    for r,group in events.groupby('route'):
        h.append(f'<tr><th>{r}</th>'+''.join(f'<td><a href="#{runid(r,s)}">{len(sub)} 次</a></td>' for s,sub in group.groupby('seed'))+'</tr>')
    h.append('</table><p><small>原始记录根目录</small><br><code>'+html.escape(relpath(v2, out))+'</code></p>')
    for (r,s),group in events.groupby(['route','seed']):
        folder=runid(r,s)
        raw=v2/group.mat_relative.iloc[0]
        h.append(f'<section id="{folder}"><h2>路线 {r}　种子 {s}　·　{len(group)} 次</h2><div class="nav"><a href="{quote(relpath(raw, out))}">打开原始 trajectory.mat</a><a href="#top">返回路线目录 ↑</a></div>')
        h.append('<code>'+html.escape(group.mat_relative.iloc[0])+'</code><div class="idx">')
        for u in group.itertuples():
            h.append(f'<a href="#{u.id}" class="{cl(u.label)}">{u.id} · 弯 {u.turn} · {u.t0_s:.1f} s · {typename(u.label)}</a>')
        h.append('</div>')
        z,g,ref=traces[r,s]
        for u in group.itertuples():
            cut=curves[curves.id==u.id]
            sign='标记暂缓' if u.flag else '沿用主线'
            h.append(f'<article id="{u.id}"><div class="nav"><h3>{u.id}　{r} / {s}　弯 {u.turn}　{u.t0_s:.1f} s　<span class="{cl(u.label)}">{typename(u.label)}　Δ {u.delta_cm:+.2f} cm</span></h3><div><a href="#{folder}">本趟事件</a>　<a href="#top">目录 ↑</a></div></div>')
            h.append(f'<div>RMS　{u.now_cm:.2f} / {u.hold_cm:.2f} cm　　绝对峰值　{u.now_peak_cm:.2f} / {u.hold_peak_cm:.2f} cm　　当拍 RL 权限　{100*u.alpha_now:g}% / {100*u.alpha_hold:g}%</div>'+guide)
            h.append('<div class="panels">'+xy(z,g,ref,u,cut)+series(z,u,cut)+series(z,u,cut,True)+'</div>')
            h.append(f'<p><b>{sign}</b>　两方案首拍命令差 {u.cmd_gap_mps:+.4f} m/s　·　速度同时重复 {"是" if u.speed_repeat else "否"}　·　基线减 RL 首拍 {u.gap1_mps:+.4f}，前三拍平均 {u.gap3_mean_mps:+.4f} m/s</p><small>MATLAB 从 1 起算　trace / audit 第 {u.trace_row} 行　·　retreatForks 第 {u.fork_row}–{u.fork_row+16} 行</small></article>')
        h.append('</section>')
    h.append('<p><a href="#top">回到路线目录 ↑</a></p></body></html>')
    (out/'分叉图册.html').write_text('\n'.join(h),encoding='utf-8')
