"""Figures for the six-round online value audit, using unsmoothed checkpoint statistics."""
import json
import h5py
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
from measure import ARCHIVE,OUT,CARS,ARMS,matrix,test_folder,realized_returns

ROWS=json.loads((OUT/'by_round.json').read_text())
FONT='/System/Library/Fonts/Supplemental/Arial Unicode.ttf'
font_manager.fontManager.addfont(FONT)
plt.rcParams.update({'font.family':font_manager.FontProperties(fname=FONT).get_name(),'font.size':11,
                     'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False,'axes.titlelocation':'left',
                     'axes.titlepad':8,'axes.edgecolor':'#74828a','xtick.color':'#34444d','ytick.color':'#34444d',
                     'axes.labelcolor':'#293a43','legend.frameon':False})
FIG=OUT/'figures';FIG.mkdir(exist_ok=True)
STY={'independent':dict(color='#086f91',ls='-',marker='o'),'shared':dict(color='#ab542b',ls=(0,(4,2)),marker='s')}
LABEL={'independent':'各自学习价值函数','shared':'两车共享价值函数'}
def lines(ax,v,col):
    for arm in ARMS:
        rows=[x for x in ROWS if x['arm']==arm and x['vehicle']==v and x[col] is not None]
        ax.plot([x['round'] for x in rows],[x[col] for x in rows],lw=1.7,ms=4.6,label=LABEL[arm],**STY[arm])
def tidy(ax):
    ax.grid(axis='y',lw=.65,color='#dfe4e8');ax.set_axisbelow(True)
    ax.margins(x=.05)
def save(fig,name):
    fig.savefig(FIG/name,dpi=155,pad_inches=.12,bbox_inches='tight');plt.close(fig)
def comparison():
    fig,axes=plt.subplots(2,2,figsize=(10.2,6.65),layout='constrained')
    for i,v in enumerate(CARS):
        a,b=axes[:,i]
        lines(a,v,'fixed_drift_percent')
        a.set(title=v+' · 同一批状态上的价值变化',ylabel='相对上一轮的 RMS 变化（%）',xlabel='已完成训练轮数',xticks=range(2,7),ylim=(0,52))
        lines(b,v,'mean_forecast_RMSE');b.set(title=v+' · 在两条留出路上预测未来 80 秒',ylabel='回报预测误差 RMSE',xlabel='已完成训练轮数',xticks=range(7),ylim=(0,30))
        tidy(a);tidy(b)
    handles=[Line2D([],[],label=LABEL[k],lw=1.7,ms=5,**STY[k]) for k in ARMS]
    fig.legend(handles=handles,loc='outside upper center',ncol=2)
    save(fig,'相同状态的价值变化与同路预测误差.png')
def losses():
    fig,(fit,td)=plt.subplots(1,2,figsize=(10.5,4.15),layout='constrained')
    styles=[('双履带','independent','#076b87','-','o'),('轮式','independent','#6960a0','-','^'),
            ('双履带','shared','#aa552f',(0,(4,2)),'s'),('轮式','shared','#6f6125',(0,(4,2)),'d')]
    for v,arm,c,ls,m in styles:
        part=[x for x in ROWS if x['arm']==arm and x['vehicle']==v]
        if arm=='independent' or v=='双履带':
            q=[x for x in part if x['fit_J'] is not None]
            fit.plot([x['round'] for x in q],[x['fit_J'] for x in q],c=c,ls=ls,marker=m,lw=1.5,ms=4.5,label=(v+'各自学习' if arm=='independent' else '两车共用一个拟合目标'))
        td.plot([x['round'] for x in part],[x['mean_TD_RMSE'] for x in part],c=c,ls=ls,marker=m,lw=1.5,ms=4.5,
                label=v+('各自学习' if arm=='independent' else '共享'))
    fit.set(title='各训练轮结束时的实际拟合损失',ylabel='加权均方误差 + 岭惩罚',xlabel='已完成训练轮数',xticks=range(1,7),ylim=(0,120))
    td.set(title='同两条留出路上的 12 步预测残差',ylabel='TD 误差 RMS',xlabel='已完成训练轮数',xticks=range(7),ylim=(0,12))
    for ax in (fit,td):tidy(ax);ax.legend(loc='upper left',fontsize=8.7)
    save(fig,'实际拟合损失与留出TD误差.png')
def trace():
    road=278017;folder=test_folder(1,'independent',6,road)
    with h5py.File(ARCHIVE/'roads'/str(road)/'geometry.mat') as f:gates=f['gates'][()].T[:2]
    fig,axes=plt.subplots(2,1,figsize=(9.9,5.8),sharex=True,layout='constrained')
    for i,ax in enumerate(axes):
        data=matrix(folder,i,['station_m','V','cost'])
        G,_=realized_returns(data[:,2]);s=data[:len(G),0];y=data[:len(G),1]
        use=(s>=gates[0,0]-28)&(s<=gates[1,3]+20)
        ax.plot(s[use],y[use],c='#086f91',ls='-',lw=1.15,label='行驶当拍估计的 V')
        ax.plot(s[use],G[use],c='#ac5529',ls=(0,(4,1.5)),lw=1.8,label='随后 80 秒实际折扣回报')
        for j,g in enumerate(gates):
            ax.axvspan(g[0],g[3],color='#dbe1e9',alpha=.55,lw=0)
            ax.text((g[0]+g[3])/2,.98,f'第 {j+1} 个 Ω',transform=ax.get_xaxis_transform(),ha='center',va='top',fontsize=9,color='#52616a')
        ax.set(ylabel='价值 / 折扣回报',title=CARS[i]+' · 各自学习');tidy(ax)
        ax.margins(y=.13)
    fig.legend(*axes[0].get_legend_handles_labels(),loc='outside upper center',ncol=2,fontsize=10)
    axes[-1].set(xlabel='沿参考路径的里程（m）',xlim=(gates[0,0]-28,gates[1,3]+20))
    save(fig,'两个掉头的价值预测与随后实际回报.png')
if __name__=='__main__':comparison();losses();trace()
