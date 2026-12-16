"""Local index to all evaluated trajectories. HTML links are relative to this experiment."""
from aggregate import *
descs=dict(field='四弯初试，渐进制动与方向盘',fast='四弯提速，渐进制动与方向盘',delay='附加时延',granularity='渐进制动的计时步长',wheellane='轮式缓弯和双移线',literature='渐进制动的低速工况',extra='渐进制动，追加起点',strong='制动力加倍',repeat='渐进制动，初试复核',pulse='渐进制动的离散时长',locked='单侧锁止，四弯主比较',lockfast='单侧锁止，提速',lockgrid='单侧锁止的计时步长',lockdelay='单侧锁止的时延',minimum='短脉冲失效',locklit='单侧锁止的低速工况')
names=dict(twist='超螺旋滑模转向适配',pursuit='几何纯追踪',fixed='固定响应预测规划',valvepd='车速补偿与航向比例微分适配',
           response='只学转向响应',freeze='转向学习 60 秒后停止更新',currentcontext='转向持续学习，按当前车速重算',online='转向持续学习响应与价值',
           colearn='电流与转向联合规划，乘车速',cofreeze='乘车速联合规划，60 秒后停止学习',conow='乘车速联合规划，按当前车速重算',comodel='乘车速联合规划，只学响应',
           unscaled='电流与转向时长联合规划，持续学习',unscaledhold='联合规划，60 秒后停止学习',unscaledmodel='联合规划，只持续学习车辆响应',unscalednow='联合规划，按当前车速重算',
           proportional='联合规划，转向模型乘车速',p_hold='转向模型乘车速，60 秒后停止学习',discrete='离散时长序列规划，持续学习',discretehold='离散时长序列规划，60 秒后停止学习',discretenow='离散时长序列规划，按当前车速重算',discretemodel='离散时长序列规划，只学响应',blind='按 20 毫秒发令，40 毫秒起有效',grid40='按 40 毫秒发令，40 毫秒起有效',control40='按 40 毫秒发令，无额外限制')
scenes=dict(hard='硬地加载',soft='软地加载',load='加载',sine='S 形',lane='双移线',straight='直线')
if __name__=='__main__':
    parts=['<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>收获机 · 原始轨迹</title><style>'+(H/'style.css').read_text()+'</style><body><a href="结果报告.html">返回报告</a><h1>本机逐趟轨迹与成绩</h1><p>点击控制器名称打开原始记录。可展开一组后在页内搜索路线编号。每格为全程横偏均方根，单位 cm。未完程用终止原因标记。实车标定尚缺，以下均为仿真。</p>']
    for b in ['locked','minimum','lockfast','lockgrid','lockdelay','locklit']+[n for n in batches if not n.startswith('lock') and n!='minimum']:
        d=table(b+'_cases')
        parts.append(f'<details><summary>{descs[b]}　·　{len(d)} 趟</summary><a href="summary/{b}_cases.csv">逐趟成绩</a>')
        for k,a in d.groupby('id'):
            q=a.iloc[0];kind='轮式方向盘' if q.kind=='wheel' else '履带开关'
            parts.append(f'<h3>{k:03d}　{kind}　{scenes[q.scene]}　{q.speed:g} m/s</h3><div class="raw">{q.path}　种子 {q.seed}　延时 {q.lag*1000:.0f} 毫秒')
            if q.kind=='track' and b!='minimum':parts.append(f'　时长步长 {q.q} 毫秒')
            parts.append('<ul>')
            for r in a.itertuples():
                val=f'{r.cm:.3f} cm' if r.complete else {2:'越界',3:'超时',4:'积分失败'}[r.stop]
                parts.append(f'<li><a href="{r.raw}">{names[r.mode]}</a>　{val}　·　{r.seconds:.1f} s</li>')
            parts.append('</ul></div>')
        parts.append('</details>')
    (H/'记录索引.html').write_text('\n'.join(parts+['</body></html>'])+'\n')
