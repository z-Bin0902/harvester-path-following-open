from fig12 import *
from html import escape
def interaction():
    x=pd.concat([table('parts_interventions'),table('combination_interventions')])
    arms=['hold_fast','hold_slow','hold_both']
    active=x[x['mode'].isin(arms)]
    norm=active[active['mode']=='hold_both'].set_index(ID)
    subjects=norm.index;stat=pd.DataFrame(index=subjects)
    for col in ['early','peak','steady','latepeak','stable']:
        stat['normal_'+col]=norm['normal_'+col]
        for arm in arms:
            s=active[active['mode']==arm].set_index(ID)
            close(s.loc[subjects,'normal_'+col],norm['normal_'+col])
            stat[arm+'_'+col]=s.loc[subjects,'fork_'+col]
        stat['interaction_'+col]=stat['hold_both_'+col]+stat['normal_'+col]-stat['hold_fast_'+col]-stat['hold_slow_'+col]
    assert len(stat)==36
    write('factorial',stat.reset_index())
    print(stat.filter(regex='steady$|stable$').mean().round(5))
    names=['近期和长期都更新','只锁住近期转向修正','只锁住长期转向映射','近期和长期都锁住']
    f=frame('暂停转向更新能救回一次偏离，却让更多软地起点失去精度','只改变转向响应参数是否更新。五状态驱动预测、价值和车速估计仍在学习。图中每一行都从各自相同的历史重新出发。',5.5)
    gs=f.add_gridspec(1,2,top=.689,bottom=.23,left=.251,right=.977,wspace=.24)
    co=[colors['linked'],'#ad4a2d','#8262A2','#346EA5']
    row=stat.loc[('mirror','r26002560',26002560,4511111)]
    for j in range(2):
        a=f.add_subplot(gs[j]);k='peak' if not j else 'stable'
        vals=[row[m+'_'+k] if not j else stat[m+'_'+k].sum() for m in ['normal']+arms]
        a.set(xlim=(0,72 if not j else 44),yticks=[],ylim=(3.52,-.52))
        a.set_title('异常点首 6 秒峰值，越小越好' if not j else '软地 6–20 秒持续达标，越多越好',pad=10,loc='left')
        for i,v in enumerate(vals):
            if not j:a.text(-.04,i,names[i],transform=a.get_yaxis_transform(),va='center',ha='right',fontsize=12.5)
            a.barh(i,v,color=co[i],height=.51)
            a.text(v+(1.3 if not j else .9),i,f'{v:.2f}' if not j else f'{v:.0f}/36',fontsize=12,weight='bold',color=co[i],va='center')
        a.set_xticks([0,10,20,30,40,50,60] if not j else [0,9,18,27,36])
        a.set_xlabel('割台最大绝对横偏（cm）' if not j else '进入软地后持续达标的起点数')
    finish(f,'factorial','左图取镜像长路 26002560、种子 4511111。右图含短程、原向长路和镜像长路各 12 趟，每趟连续 71 个采样点都在 ±5 cm 内才达标。')
def index():
    names={**labels,'hold_rl':'停止强化学习及调速斜率更新','hold_drive':'停止添加驱动样本','hold_mean':'取消带速修正',
           'change_ref':'改用平均需求调速','hold_fast':'锁住近期转向修正','hold_slow':'锁住长期转向映射','hold_both':'同时锁住近期与长期转向参数',
           'hold_value':'锁住价值权重','hold_slope':'锁住调速斜率','integrated':'联合规划，常规带速惩罚','smooth':'联合规划，四倍带速惩罚',
           'agile':'联合规划，四分之一带速惩罚','peakrisk':'按最大转向需求预减速'}
    out=['<!DOCTYPE html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>收获机原始记录</title><style>'+ (H/'style.css').read_text()+'</style><body>',
         '<h1>双履带收获机 · 本机原始记录</h1><p>点击控制方式查看对应的 MATLAB 轨迹。正式、复查、开发和诊断均按路线与种子排列。诊断仅运行至加载后 20 秒。<a href="结果报告.html">返回报告</a></p>']
    for file,cap in [('cases','正式闭环'),('repeat_cases','已见起伏路线复查'),('dev_cases','带速惩罚开发'),('risk_cases','预减速方式开发'),
                     ('interventions','首条新响应分叉'),('parts_interventions','拆分四组更新'),('combination_interventions','长期和近期同时停止更新')]:
        t=table(file)
        out.append(f'<h2>{cap} · {len(t)} 条</h2>')
        for co,q in t.groupby('cohort'):
            out.append(f'<details><summary>{scene[co]} · {len(q)} 条</summary><div class="grid"><table><tr><th>路线</th><th>种子</th><th>控制方式及轨迹文件</th><th>全程均方根或诊断期 6–20 秒均方根（cm）</th></tr>')
            for _,row in q.sort_values(['route','seed','mode']).iterrows():
                v=row.get('whole_cm',row.get('fork_steady'));val=f'{v:.4f}' if np.isfinite(v) else '未完程'
                out.append(f'<tr><td>{row.route}</td><td>{row.seed}</td><td><a href="{escape(row.raw)}">{escape(names[row["mode"]])}</a></td><td>{val}</td></tr>')
            out.append('</table></div></details>')
    (H/'记录索引.html').write_text('\n'.join(out+['</body></html>']))
if __name__=='__main__':interaction();index()
