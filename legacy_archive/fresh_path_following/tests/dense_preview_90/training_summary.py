"""Generate a sealed-training summary with no access to the final evaluation."""
import json
from pathlib import Path
from training_data import OUT, PREV, digest,store
import numpy as np


def read(path):
    return json.loads(path.read_bytes())


def summarize():
    sparse=PREV/'training'
    lock=read(OUT/'candidate_lock.json')
    net=read(OUT/'candidate_network.json')
    bc=read(OUT/'weights/bc.json')
    original=read(sparse/'candidate_network.json')
    nparams=lambda p:sum(int(np.asarray(w).size) for w in p.values())
    p=read(OUT/'development_selection.json')
    sparse_arms=read(OUT/'matched_three_audit.json')['development_cost']
    output=OUT/'REPORT.md'
    ss=list((OUT/'scores').glob('*.json'))
    data=[read(f) for f in ss]
    train=[(f.name,r) for f,r in zip(ss,data) if f.name.startswith('rl')]
    dev=[(f.name,r) for f,r in zip(ss,data) if f.name.startswith('development')]
    assert len(train)==84 and len(dev)==24 and lock['selected_development_cost']==p['scores'][lock['checkpoint']]['cost']
    assert digest(OUT/'candidate.mat')==lock['candidate_sha256'] and digest(OUT/'candidate_network.json')==lock['network_sha256']
    assert nparams(net)==5697 and nparams(original)==5057
    assert np.all(np.max(np.abs(np.array(net['w1'])),axis=0)[9:]>0)
    assert read(OUT/'matched_imitation_audit.json')['weight_bitwise_equal']
    rows=['| 检查点 | 三点 | 十三点 |','|---|---:|---:|']
    for name,cost in sparse_arms.items():rows.append(f'| {name} | {cost:.4f} | {p["scores"][name]["cost"]:.4f} |')
    report=f"""# 预瞄点数对照的训练记录

两支策略都从同一个 M-s04 镜像投影网络出发。原有输入、教师动作、样本顺序和随机抽样一致。十三点网把原有三个曲率权重放回 0.4、1.2、2.6 s 对应列，十个新增列以零权重开始。在历史训练、教师、纠偏和历史留出数据共 37,155 个时刻上，两者起始转向输出逐条完全一致。

两支各用 30,008 条历史训练样本、3,230 条直接教师样本、3,233 条纠偏样本，另有 684 条历史留出样本。600 次 Adam 更新每次按 64、96、96 条分组取样。三点拥有 5,057 个独立网络参数，十三点拥有 5,697 个。对照重跑三点的全部 600 步得到逐位相同的冻结模仿权重。十三个未来曲率都按公开路径和当时可用速度取样。

每个策略随后在相同六个训练场景、以相同随机方向搜索 12 个增益。六轮每轮评估中心和六个有符号增益组合，各在两个场景运行，合计 84 场。十三点的新增输入共享原三个预瞄增益按时间线性插值得到的对数增益。每场代价等于转弯横向 RMS（弧段加出弯后 6 秒）加上稳定段 RMS 的 0.32 倍与上线段 RMS 的 0.018 倍，三项均以厘米计。若违反完成或安全条件，代价为 1000。跨场得分取平均代价的 60% 加最大值的 40%，越低越好。

**独立开发评分**

{chr(10).join(rows)}

十三点在六轮中接受了 {lock['reward_updates']} 次真实闭环奖励更新，按预先固定的六个开发场景得分锁定 **{lock['checkpoint']}**。十三点训练场次有 {sum(int(r['safe']) for _,r in train)}/84 通过完成与限幅检查，开发场次为 {sum(int(r['safe']) for _,r in dev)}/24。三点归档 108 个场次全部重新汇总，六轮择优和逐轮归档权重均与原记录一致，开发选中 R06。冻结哈希、全部单场结果、样本审计和参数文件保存在同目录。

本表只用于训练选模。论文的左右弯、三阶段精度由锁定后的独立测试给出。
"""
    if output.exists():assert output.read_text()==report
    else:output.write_text(report)

if __name__=='__main__':summarize()
