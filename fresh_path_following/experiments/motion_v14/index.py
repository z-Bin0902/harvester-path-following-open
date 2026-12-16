from score import *
batches={'wide':'较缓的连续四弯','tight':'原尺度急弯','straight':'延后第一次掉头','hold':'暂停发送命令','fast':'提高目标速度','review':'宽弯复核与按预测误差组合','review_tight':'急弯复核与按预测误差组合','fresh':'追加路线与新车辆参数','alternate':'同一批新起点，更换下层转换'}
methods={'fixed':'固定低阶模型，从不学习','online':'持续学习车辆响应与后续代价','response':'只持续学习车辆响应','stop4':'4 秒后停止学习','stop12':'12 秒后停止学习','stop60':'60 秒后停止学习','early':'首拍起直接用学习模型','evidence':'按近期预测误差组合两种响应模型'}
if __name__=='__main__':
    html=['<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>统一上位机 · 原始轨迹</title><style>'+(H/'style.css').read_text()+'</style><body><a href="结果报告.html">返回图文报告</a><h1>原始轨迹与同状态分叉</h1><p>点击控制器名称打开本机数据。每趟横偏均方根以 cm 表示，未完程显示原因。编号只在同批次内有效。分叉在实走状态副本上模拟，不写回控制器。</p>']
    for b,label in batches.items():
        x=load(b+'_cases')
        html.append(f'<details><summary>{label}　{len(x)} 趟</summary><a href="summary/{b}_cases.csv">逐趟成绩</a> · <a href="summary/{b}_turns.csv">逐弯</a> · <a href="summary/{b}_forks.csv">同状态预测</a>')
        for j,d in x.groupby('id'):
            r=d.iloc[0];kind=['后轮转向轮式','差速双履带','单侧制动双履带'][r.kind]
            soil='加载与换软地' if r.soft else '硬地加载'
            html.append(f'<h3>{j:03d}　{kind}　{soil}</h3><div class="raw">{r.path}　种子 {r.seed}　延迟 {r.lag:.2f} s　速度目标 {r.ref:g} m/s<ul>')
            for t in d.itertuples():
                case=f'{t.cm:.3f} cm' if t.complete else {2:'越界',3:'超时',4:'积分失效'}[t.stop]
                links=''
                if t.probe:
                    links=f' · <a href="{t.raw[:-4]}.fork.csv">同状态分叉</a>'
                    if t.kind==2 and t.mode=='online' and b in ('wide','tight','fresh'):
                        links+=f' · <a href="{t.raw[:-4]}.isolate.csv">转换拆分</a>'
                html.append(f'<li><a href="{t.raw}">{methods[t.mode]}</a>　{case}　{t.elapsed:.1f} s{links}</li>')
            html.append('</ul></div>')
        html.append('</details>')
    (H/'记录索引.html').write_text('\n'.join(html+['</body></html>'])+'\n')
