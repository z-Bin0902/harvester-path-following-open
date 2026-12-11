"""Write the report from the scored MATLAB runs, including all planned denominators."""
import csv
import json
from pathlib import Path
from readout import OUT,road


def read(path):
    with path.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))


def fmt(a):return f'{float(a):.2f}' if a not in (None,'') else '—'


def table(cols,rows):
    lines=['| '+' | '.join(cols)+' |','|'+'|'.join(['---']+['---:']*(len(cols)-1))+'|']
    return '\n'.join(lines+['| '+' | '.join(map(str,r))+' |' for r in rows])


def publish():
    scores=OUT/'scores';groups=read(scores/'主试验汇总.csv');detail=read(scores/'逐场成绩.csv')
    all_turns=read(scores/'逐弯成绩.csv');envs=read(scores/'环境拆分.csv')
    shaped=read(OUT/'geometry_check/等长连接段对照.csv');q={(r['turns'],r['mode'],r['arm']):r for r in groups}
    def values(r):
        return [r['complete']+'/'+r['runs'],r['accepted']+'/'+r['runs'],fmt(r['rms_cm']),fmt(r['arc_cm']),r['retained']+'/'+r['planned']]
    modes={'base':'基础车，硬地','mechanical':'机械失配，硬地','adverse':'机械失配及恶劣环境',
           'soil_only':'地面与负载变化，导航良好','nav_only':'硬地，导航退化'}
    arms={'io':'输入输出学习，全程更新','io20':'输入输出学习，仅前 20 秒更新','online':'原轮式算法，差速接口，全程更新',
          'freeze20':'原轮式算法，差速接口，仅前 20 秒更新','geometry':'固定几何跟踪'}
    cols=['道路与车辆','完程','整趟达标','全程 RMS（cm）','长弧 RMS（cm）','持续回带出口']
    primary=q['6','adverse','io'];reg=json.loads((OUT/'protocol.json').read_text())
    parts=['# 未知双履带收获机在长路线与恶劣环境下的路径跟踪',
       '**硬地上，从随机起步的输入输出学习器在机械参数改变后，仍有 12/12 趟满足六次掉头的全部要求。加入泥地、横坡、时变载荷和间歇定位失锁后，仍有 12/12 趟完程，但整趟达标降为 0/12。** 连续长路上的主要失分出现在长弧横偏和出弯后的持续回带。',
       '## 路线加长以后，割台跟踪怎样',
       '每种工况使用四条新路线、每条三个随机种子。短路线为 218–229 m，连续两个 Ω。长路线为 740–794 m，共六个 Ω，后段改变掉头半径、行长与换向过渡，并加入三个 S 形连接段。控制器只在每趟起点随机初始化，弯间一直保留车辆与学习状态。各组目标速度 2.0 m/s。[路线与场景登记](protocol.json) · [参考路径和每个弯的里程](roads/)',
       table(cols,[[f'{n} 个 Ω · '+modes[m],*values(q[n,m,'io'])] for n in ('2','6') for m in ('base','mechanical','adverse')]),
       '整趟达标要求完程，全程和每个中间长圆弧的割台横向 RMS 均 ≤15 cm，且每一个完整掉头出口都在 6 秒观察窗内回到 ±5 cm，最后一次入带后至少保持 1 秒并持续到窗末。命令约束、控制器回退也进入整趟判定。表内 RMS 先按每一完程趟的所有对应真值样本计算，再在完程趟间等权平均。出口分母始终包含全部计划出口。新学习器在三类长路上的实际前向速度均值分别为 1.999、1.999 和 1.998 m/s。[360 趟主试验及 16 趟环境拆分逐场成绩](scores/逐场成绩.csv) · [各掉头 RMS、峰值与回带时间](scores/逐弯成绩.csv)',
       '![六个连续掉头的割台轨迹与有符号横偏](figures/六次掉头的实际割台轨迹与横向误差.png)',
       '### 相同里程下，只改变连接段',
       '补充对照保留六个掉头、拐弯里程和车辆条件，仅将三个 S 形连接段换成等长直线。此处只在硬地比较，以保持地面输入一致。所有 24 对车辆均有相同的早期轨迹。',
       table(['车辆','连接段','连接段 RMS（cm）','全程 RMS（cm）','整趟达标','出口回带'],
             [[modes[r['mode']],'S 形' if r['layout']=='S' else '等长直线',fmt(r['connector_rms_cm']),fmt(r['rms_cm']),r['accepted']+'/'+r['runs'],r['retained']+'/'+r['planned']] for r in shaped]),
       '在这些硬地路线上，S 弯增加了约 1 cm 的连接段横偏，整趟通过数保持不变。[等长配对试验逐场记录](geometry_check/逐场.csv)',
       '## 恶劣环境下，误差出在哪里',
       '新学习器走完的 12 趟六 Ω 中，有 8 趟全程 RMS 仍在 15 cm 以内。72 个长圆弧中有 10 个超过 15 cm，72 个出口全部观察完整，其中只有 35 个持续回带。12 趟里没有一趟能让六个出口全部达标。短路线的两个出口较少，恶劣环境下仍有 2/12 趟达标。[各掉头原始成绩](scores/逐弯成绩.csv)',
       '![六个掉头各自的长弧精度与持续回带次数](figures/逐弯精度与持续回带.png)']
    ex=json.loads((OUT/'figures/示例选择.json').read_text());g=str(ex['road']);sd=str(ex['seed']);no=str(ex['turn'])
    select={r['arm']:r for r in all_turns if (r['road'],r['turns'],r['seed'],r['mode'],r['turn'])==(g,'6',sd,'adverse',no)}
    a=select['io'];b=select['io20']
    parts+= ['图例取预先登记的第一条新路与第一个种子，在该趟中选长弧 RMS 最大的掉头。'
              +f"第 {no} 弯持续学习时，长弧 RMS 为 {fmt(a['long_rms_cm'])} cm，完整掉头最大绝对偏差为 {fmt(a['peak_cm'])} cm。离开完整掉头 {fmt(a['return_s'])} 秒后持续回带。只学前 20 秒的同场车辆长弧 RMS 为 {fmt(b['long_rms_cm'])} cm，出口未持续回带。[持续更新的逐拍原始记录](runs/r{g}_6/adverse/io/{sd}/run.mat) · [20 秒后固定的同场记录](runs/r{g}_6/adverse/io20/{sd}/run.mat)",
              '![长弧偏离与完整掉头出口后的 6 秒](figures/困难长弧与六秒回带.png)',
              '### 地面与导航分别改变时',
              '固定机械失配车辆，在四条六 Ω 路线上分别使用同一个登记种子。地面组同时改变左右附着、滚阻、坡面和载荷。导航组同时改变噪声、偏置和定位失锁。四行均为同四条完整路线，每行 24 个计划出口。',
              table(cols,[[modes[r['mode']],*values(r)] for r in envs if r['arm']=='io']),
              '地面与导航分别改变时，持续回带都由 24/24 降到 18/24，两者叠加后为 11/24。实车标定前，这些数值只对应本次设定的地面、负载和测量范围。[环境拆分汇总](scores/环境拆分.csv) · [原始记录](diagnostic/)',
              '## 同一辆车，持续学习带来什么',
              '输入输出学习器每 0.2 秒观测一次当前车的响应，每 2 秒提交一次更新。只学前 20 秒组与持续学习组共用前 100 个转移，并继续按同样的频率规划动作。恶劣工况下，持续更新把出口回带从 17/72 增到 35/72，全程 RMS 从 11.90 降到 10.94 cm。长弧 RMS 均值从 16.86 变为 17.21 cm，超过 15 cm 的弧数从 15 个降到 10 个，两种指标对大误差的权重不同。',
              table(['六 Ω 工况','方法',*cols[1:]],[[modes[m],arms[k],*values(q['6',m,k])] for m in ('base','mechanical','adverse') for k in ('io','io20','online','freeze20','geometry')]),
              '原轮式算法保持权重、代价和每 2 秒更新的规则，接入履带速度差后，在恶劣六 Ω 上有 10/12 趟完程，14/72 个出口持续回带。新学习器在当前位置直接拟合实测横摆、割台侧向速度及履带差速的下一拍变化。两者同时改变预测器和规划实现，成绩评估的是完整方案。[上一轮同一策略设置](policy.json) · [本轮实现](../../tests/dualtrack/TrackController.m)',
              '## 双履带模型与未知信息边界',
              '建立了独立的十状态平面收获机模型。两侧驱动力分别滞后和饱和，带速受惯量和地面反力约束。两条履带的四个接地点分别根据纵向滑移、横向擦地及法向载荷给出地面力，进而产生前向、侧向与横摆运动。新控制器只有已发命令、两条带速、割台导航、陀螺和公开路径，不读取车辆尺寸、质量、液压时间常数、地面参数或真值。闭环试验从随机策略起步，全部模型系数修正从零开始。[打开 Simulink 模型](../../open_dualtrack_harvester.m) · [动力学方程、信号定义与运行方法](../../docs/DUAL_TRACK_MODEL.md)',
              '![双履带结构与控制信号](figures/双履带结构与控制器信息边界.png)',
              '同一示例路线还保存了两侧带速指令与编码器读数。根据每个时刻已获得的测量重建输入输出回归，逐拍预测下一拍横摆角速度，再与下一拍读数比较。[提前一拍预测数值](scores/示例横摆提前一拍预测.csv) · [预测参数复核](example_prediction_check.json)',
              '![两条履带实测响应与横摆预测](figures/双履带运动与在线预测.png)',
              '试验中的质量、液压和土壤参数是虚拟车辆设定。真实履带收获机的田间实测也观察到滑移引起的转向半径变化，本文使用该机制构造压力试验。没有用这些论文中的车辆数据标定本模型。[履带收获机田间研究](https://www.sciencedirect.com/science/article/pii/S153751102100218X) · [履带底盘转向试验](https://doi.org/10.3390/agriculture14010065)',
              '## 复核与原始记录',
              '360 趟主试验与 16 趟环境拆分中，有 52 趟触发偏离终止，均留在分母内。所有已执行命令中，约束超限、控制回退和数值异常均为 0。逐拍下发与车辆输入最大差为 0。180 对长短路线在第二弯出口后 6 秒或共同提前终止前的状态、测量和命令相同。144 对持续和限时学习在最初 20 秒完全一致。此外，从已测导航和编码器离线重放五种控制策略，指令逐拍一致。含硬地和恶劣工况的两组 Simulink 独立回放中，状态、导航与接地量的最大数值差为 1.12×10⁻¹⁶ 以内。[物理校验](physics_check.json) · [逐对与执行器校验](score_verification.json) · [Simulink 回放](replay_check.json) · [MATLAB 全部主试验原始记录](runs/) · [24 趟等长连接段补充记录](geometry_check/runs/)',
              '## 总结',
              '近乎未知的双履带车辆可以在本车数据上学会硬地长路线跟踪。对本轮四条留出路线，机械失配时六 Ω 达标 12/12。加上恶劣地面与导航退化后仍可全部完程，但能同时保住六个长弧和六个出口的整趟为 0/12。当前边界是退化环境下的精度和回带可靠性。']
    (OUT/'结果报告.md').write_text('\n\n'.join(parts)+'\n')


if __name__=='__main__':publish()
