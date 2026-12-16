from pathlib import Path
import os,sys
here=Path(__file__).resolve().parent
prev=Path(os.getenv('P',here.parents[1]))/'experiments/decision_v11'
sys.path.insert(0,str(prev))
from common import *
import score11 as scorer
H=here;S=H/'summary';F=H/'figures'
main=['linked','freeze','rl','rlhold','mhe','fixed']
dual=['linked','freeze','split','separate','meanrisk','kinematic']
allm=main+dual[2:]
labels=dict(linked='带速与转向联合规划（持续学习）',freeze='带速与转向联合规划（60 秒后停止学习）',
        rl='独立强化学习转向（持续学习）',rlhold='独立强化学习转向（60 秒后停止学习）',
        mhe='滚动估计转向参数的模型预测控制',fixed='固定转向参数的模型预测控制',
        split='预留转向余量、带速独立调节',separate='目标恒为 2 m/s、带速独立调节',
        meanrisk='按平均转向需求联合规划',kinematic='仅保留带速对进度的影响')
colors.update(linked='#007d72',freeze='#3665b1',separate='#aa4e25',split='#6945a0',meanrisk='#ac7311',kinematic='#4c6a83')
def manifest(batch):
    return read(H/(batch+'.json'))
def path(q):
    return H/'runs'/q['group']/q['cohort']/q['scene']/str(q['seed'])/q['mode']/'trajectory.mat'
def write(k,x):
    a=pd.DataFrame(x);a.to_csv(S/(k+'.csv'),index=False,encoding='utf-8-sig',float_format='%.12g');return a
def table(k):return pd.read_csv(S/(k+'.csv'))
def phases(d):
    t=d['trace'];s=t[:,1];e=t[:,2]*100;g=d['gates'];ref=d['reference']
    f=np.interp(s,ref[:,0],ref[:,4]);turn=((s[:,None]>=g[:,0])&(s[:,None]<g[:,3])).any(1)
    out=((s[:,None]>=g[:,2])&(s[:,None]<g[:,3])).any(1);straight=(~turn)&(abs(f)<1e-9)
    return dict(full=rms(e),straight=rms(e[straight]),turn=rms(e[turn]),out=rms(e[out]),p95=np.percentile(abs(e),95),
                peak=peak(e),after6=rms(e[30:]),max_after6=peak(e[30:]),over5=sum(abs(e)>5),n=len(t),straight_n=sum(straight),ngates=len(g))
