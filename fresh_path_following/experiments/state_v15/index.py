from score import *
batches={'wide': '较缓的连续四弯', 'tight': '原尺度急弯', 'straight': '推迟第一次掉头', 'hold': '漏发保持', 'fast': '目标提速', 'fresh': '追加路线与种子', 'alternate': '滞回转换', 'drift': '速度耦合与漂移', 'test_wide': '较缓四弯的时段隔离和复核', 'test_tight': '急弯的时段隔离和复核', 'test_alternate': '滞回转换复核', 'test_drift': '速度耦合与漂移复核', 'new_fresh': '新参数下的累积转换', 'new_alternate': '新参数下的滞回转换', 'new_drift': '新参数下的漂移转换'}
methods={'fixed': '固定参数模型预测控制', 'window': '移动窗估计加模型预测控制', 'online': '平滑响应与价值持续学习，4 秒起用', 'adaptive': '平滑响应与价值持续学习，按证据调权', 'state': '隐状态响应与价值持续学习，按证据调权', 'gate4': '隐状态响应与价值持续学习，4 秒起用', 'novalue': '隐状态响应持续学习，关闭价值学习', 'freeze': '隐状态响应与价值学满 60 秒停更', 'begin': '仅前 4 秒按证据调权', 'after': '仅 4 秒后按证据调权', 'checked': '隐状态预测先复核再参与规划，4 秒起用平滑响应'}
if __name__=='__main__':
    html=['<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>统一上位机 · 原始轨迹</title><style>'+(H/'style.css').read_text()+'</style><body><a href="结果报告.html">返回图文报告</a><h1>原始轨迹与同状态分叉</h1><p>点击控制器名称打开本机数据。每趟横偏均方根以 cm 表示，未完程显示原因。编号只在同批次内有效。分叉在实走状态副本上模拟，不写回控制器。</p>']
    for b,label in batches.items():
        x=load(b+'_cases')
        html.append(f'<details><summary>{label}　{len(x)} 趟</summary><a href="summary/{b}_cases.csv">逐趟成绩</a> · <a href="summary/{b}_turns.csv">逐弯</a> · <a href="summary/{b}_forks.csv">同状态预测</a>')
        if not x.probe.any():html[-1]=html[-1].rsplit(" · ",1)[0]
        for j,d in x.groupby('id'):
            r=d.iloc[0];kind=['后轮转向轮式','差速双履带','单侧制动双履带'][r.kind]
            soil='加载与换软地' if r.soft else '硬地加载'
            html.append(f'<h3>{j:03d}　{kind}　{soil}</h3><div class="raw">{r.path}　种子 {r.seed}　延迟 {r.lag:.2f} s　速度目标 {r.ref:g} m/s<ul>')
            for t in d.itertuples():
                case=f'{t.cm:.3f} cm' if t.complete else {2:'越界',3:'超时',4:'积分失效'}[t.stop]
                links=''
                if t.probe:
                    links=f' · <a href="{t.raw[:-4]}.fork.csv">同状态分叉</a>'
                if t.kind==2 and t.mode=='checked' and b in ('test_wide','test_tight','new_fresh','new_alternate','new_drift'):
                    links+=f' · <a href="{t.raw[:-4]}.plans.csv">原计划</a> · <a href="{t.raw[:-4]}.closed.csv">闭环分叉</a>'
                html.append(f'<li><a href="{t.raw}">{methods[t.mode]}</a>　{case}　{t.elapsed:.1f} s{links}</li>')
            html.append('</ul></div>')
        html.append('</details>')
    (H/'记录索引.html').write_text('\n'.join(html+['</body></html>'])+'\n')
