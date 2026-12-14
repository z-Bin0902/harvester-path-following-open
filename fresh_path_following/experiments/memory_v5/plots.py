"""Chinese report figures, generated only from saved raw trajectories and audited score tables."""
from data5 import *
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
from matplotlib import font_manager
fonts={f.name for f in font_manager.fontManager.ttflist}
cjk=next((n for n in ['Hiragino Sans GB','PingFang SC','Noto Sans CJK SC','Microsoft YaHei','WenQuanYi Zen Hei'] if n in fonts),'sans-serif')
mpl.rcParams.update({'font.family':['DejaVu Sans',cjk],'axes.unicode_minus':False,'font.size':10.8,'axes.titlesize':12.5,
    'axes.titleweight':'bold','axes.titlelocation':'left','axes.labelsize':10.5,'legend.fontsize':10.5,'axes.spines.right':False,
    'axes.spines.top':False,'axes.edgecolor':'#b3c4cb','axes.labelcolor':'#304456','text.color':'#183444','xtick.color':'#445d6d',
    'ytick.color':'#445d6d','axes.grid':True,'axes.axisbelow':True,'grid.color':'#e0eaec','grid.linewidth':.7,
    'legend.frameon':False,'xtick.labelsize':10,'ytick.labelsize':10,'lines.linewidth':2,'figure.facecolor':'white'})
F.mkdir(exist_ok=True)
ink='#153951';blue='#2D66A5';green='#008474';red='#BE502B';gold='#AF7408';gray='#637E90';purple='#835795'
def head(f,title,sub,names=(),colors=(),styles=()):
    h=f.get_figheight();f.text(.065,1-.28/h,title,fontsize=17.5,weight='bold',color=ink,va='top')
    f.text(.066,1-.75/h,sub,fontsize=10.7,color=gray,va='top')
    if names:
        styles=styles or ['-']*len(names)
        f.legend([Line2D([0],[0],color=c,lw=2.5,ls=ls) for c,ls in zip(colors,styles)],names,loc='upper left',
                 bbox_to_anchor=(.058,1-1.02/h),ncol=len(names),borderpad=0,handlelength=2.5,columnspacing=1.9)
def export(fig,name,note):
    fig.text(.066,.19/fig.get_figheight(),note,fontsize=9.6,color=gray,va='bottom')
    fig.savefig(F/(name+'.png'),dpi=172,facecolor='white');plt.close(fig)

methods=['v4','anchor','adaptive'];colors=[red,green,blue];labels=['V4 持续遗忘','V5 保留起步模型','V5 持续写回']
def paths():
    f,axs=plt.subplots(3,2,figsize=(12.6,9.1),gridspec_kw={'height_ratios':[2.35,1,1]})
    f.subplots_adjust(top=.80,left=.083,right=.969,wspace=.23,bottom=.115,hspace=.45)
    head(f,'重回硬地时，割台怎样进入同一个弯','两例均取第 5 弯。上排 XY 等比例，下面按各自驶过的路径里程对齐。横偏向行进方向左侧为正。',
        ['参考线',*labels[:2]],[gray,*colors[:2]],['--','-','-'])
    for col,(r,s,why) in enumerate([(1094117,351061,'改善幅度居中'),(1132741,381937,'唯一长弧回退')]):
        ax=axs[:,col];d=get('test',r,s,'ABA','anchor');g=d['gates'][4];ref=d['reference']
        mask=(ref[:,0]>=g[0]-2)&(ref[:,0]<=g[3]+2)
        ax[0].set_title(f'{why}    {r}  /  {s}',pad=7)
        ax[0].set_aspect('equal',adjustable='box');ax[0].plot(*ref[mask,1:3].T,color=gray,lw=1.9,ls='--',zorder=6)
        ax[0].set_xlabel('X（m）',labelpad=0);ax[0].set_ylabel('Y（m）')
        for one in ax[1:]:
            one.axvspan(g[1]-g[0],g[2]-g[0],color='#eef3f7',zorder=-2)
            one.axvline(1.6,ls=':',lw=1.7,color=purple);one.set_xlim(-2,g[3]-g[0]+2)
        ax[1].axhspan(-5,5,color='#d9eee5',zorder=-1)
        for m,c in zip(methods[:2],colors):
            t=get('test',r,s,'ABA',m)['trace'];i=(t[:,1]>=g[0]-2)&(t[:,1]<=g[3]+2);x=t[i,1]-g[0]
            ax[0].plot(t[i,4],t[i,5],color=c,lw=2.7 if m=='v4' else 1.9);ax[1].plot(x,t[i,2]*100,color=c)
            ax[2].plot(x,t[i,15],color=c)
        ax[1].set_ylabel('带符号横偏（cm）');ax[2].set_ylabel('带速半差指令（m/s）')
        ax[2].set_xlabel('距掉头起点（m）')
    export(f,'paths','竖虚线为切换里程，蓝灰底为长弧，绿色为 ±5 cm。右例长弧 RMS 从 4.105 升到 4.136 cm。')
def paired():
    z=tab('pairs');z=z[(z.left=='anchor')&(z.right=='v4')]
    f,axs=plt.subplots(2,2,figsize=(12.5,8.5),sharey=True)
    f.subplots_adjust(left=.12,right=.97,wspace=.14,hspace=.44,top=.838,bottom=.14)
    head(f,'回到原地面后的改善更一致','各点为同一路线、同一种子下 V5 与 V4 的长弧 RMS 之差。点在竖线左侧表示 V5 更准，深色短线为路线均值。')
    for axes,p,desc in zip(axs,['ABA','BAB'],[['首次转入软地重载','回到硬地轻载'],['首次转入硬地轻载','回到软地重载']]):
        for ax,m,title in zip(axes,['arc3','arc5'],desc):
            q=z[(z.pattern==p)&(z.metric==m)].pivot(index='route',columns='seed',values='diff')
            y=np.arange(len(q));ax.axvline(0,color=gray,lw=1.3)
            for off,num in zip([-.15,0,.15],q.columns):
                v=q[num];ax.scatter(v,y+off,c=np.where(v<0,green,red),s=22,zorder=4)
            ax.scatter(q.mean(axis=1),y,color=ink,marker='|',s=165,lw=2.4,zorder=5)
            ax.set_yticks(y,q.index);ax.set_ylim(7.55,-.55);ax.set_title(f'{title}    {(q<0).sum().sum()}/24 趟改善',pad=8)
            ax.set_xlim(min(-1,q.min().min()-.45),max(.65,q.max().max()+.4))
            ax.set_xlabel('长弧 RMS 差（cm）')
    export(f,'routes','每组 8 条路线、每路线 3 个噪声与起点种子。两种顺序共享路线，不能合并当成 16 条独立路线。')
def retention():
    q=tab('memory_groups');q=q[q.history=='v4']
    f,axs=plt.subplots(1,2,figsize=(12.9,5.9));f.subplots_adjust(top=.69,wspace=.25,left=.154,right=.95,bottom=.196)
    head(f,'同样的动作历史，原来的动力学还记得多少','把 V4 的全部实发命令和响应分别交给各辨识器。用独立的 1 s 动作窗口考查原地面，排除各自开法不同的影响。',['第一次换地前','即将返回原地面时'],[blue,gold])
    for ax,p,title in zip(axs,['ABA','BAB'],['原地面为硬地轻载','原地面为软地重载']):
        m=['v4','dual','short','adaptive','anchor'];h=q[q.pattern==p].set_index('mode').loc[m];y=np.arange(len(h))
        ax.hlines(y,h.before,h.after,color='#a9bfca',lw=2.5)
        ax.scatter(h.before,y,s=70,c=blue,zorder=4);ax.scatter(h.after,y,s=32,c=gold,zorder=5)
        for j,w in enumerate(h.after):ax.text(w+.38,j,f'{w:.2f}',va='center',fontsize=10)
        ax.set_xlim(0,max(h.after.max()+2,11.7));ax.set_ylim(4.5,-.5)
        ax.set_yticks(y,['V4','不分工况','长期也遗忘','持续写回','保留起步模型'] if p=='ABA' else ['']*5)
        ax.set_title(title,pad=10);ax.set_xlabel('预测横向位移误差 RMS（cm）')
    export(f,'memory','每项 24 趟，长期模型按考试窗首测量取用，不加短期修正。固定模型的前后两点重合由设计保证。')
def curves():
    q=tab('probe_groups');q=q[(q.history=='own')&(q.sec<=10)]
    f,axs=plt.subplots(2,2,figsize=(12.8,8.1));f.subplots_adjust(top=.77,left=.079,right=.966,wspace=.23,hspace=.41,bottom=.12)
    head(f,'从当拍部署的模型看，能力恢复需要多久','换地之后每 0.2 s 取一次当前模型，用独立的转向序列检验未来 1 s 横向位移。曲线为 24 趟的平均 RMS。',labels,colors)
    for axes,p,titles in zip(axs,['ABA','BAB'],[['第一次转入软地重载','回到硬地轻载'],['第一次转入硬地轻载','回到软地重载']]):
        for ax,ev,title in zip(axes,['new','back'],titles):
            ax.axhspan(0,5,color='#e2f2eb',zorder=-1);ax.axhline(5,color=gray,lw=1,ls='--')
            for m,c in zip(methods,colors):
                a=q[(q.pattern==p)&(q.event==ev)&(q['mode']==m)]
                ax.plot(a.sec,a.dy,color=c)
            ax.set_title(title,pad=5);ax.set_xlim(0,10);ax.set_ylim(bottom=0)
            ax.set_xlabel('换地后时间（s）');ax.set_ylabel('预测误差（cm）')
    export(f,'adaptation','绿底为预测 RMS ≤5 cm。每一趟单独检查连续 1 s 达标。此处衡量未参与学习的动作，实际割台横偏另计。')


def long_plot():
    h=tab('long_curves');h=h[h.kind=='new']
    f,axs=plt.subplots(3,2,figsize=(12.3,10.1));f.subplots_adjust(top=.814,hspace=.49,wspace=.23,left=.085,right=.97,bottom=.095)
    head(f,'第五次遇到新地面，记忆改善能否带来控制收益','每趟连续 11 对弯。只看起步后才遇到的地面，每种方向 4 条新路线 × 3 个新种子，每点 12 趟。',labels,colors)
    for col,(p,title) in enumerate([('ABABABABABA','先硬后软，考查软地'),('BABABABABAB','先软后硬，考查硬地')]):
        for j,(key,tag) in enumerate([('recall_cm','长期模型预测'),('first','首弯长弧'),('pair','整对弯')]):
            ax=axs[j,col];ax.set_title(title+'  ·  '+tag,pad=7)
            for m,c in zip(methods,colors):
                a=h[(h.pattern==p)&(h['mode']==m)]
                ax.plot(a.visit,a[key],color=c,marker='o',ms=5)
            ax.set_xticks(range(1,6));ax.set_xlim(.85,5.15);ax.set_ylim(bottom=0);ax.set_ylabel('预测误差（cm）' if not j else '横偏 RMS（cm）')
            if j==2:ax.set_xlabel('第几次遇到该地面')
    export(f,'repeat','每次换地前用同样的独立动作读取长期模型。实际控制还会受短期修正、规划、速度和执行器约束影响。')
def forks():
    z=tab('fork_groups');f,axs=plt.subplots(2,2,figsize=(12.6,7.6));f.subplots_adjust(top=.807,wspace=.34,hspace=.45,left=.142,right=.95,bottom=.134)
    head(f,'从相同的车辆和控制器状态重新开一次','第一条命令完全相同。只换响应模型的读取或更新方式，后续动作逐拍重新求解。每一项均为 24 个分叉。')
    for row,(p,names) in enumerate([('ABA',['初到软地','返回硬地']),('BAB',['初到硬地','返回软地'])]):
        for col,no in enumerate([3,5]):
            ax=axs[row,col];m=['live','read','fixed','write','recent'][:4+col]
            a=z[(z.pattern==p)&(z.turn==no)].set_index('mode').loc[m];y=np.arange(len(m))
            ax.barh(y,a.arc,height=.56,color=[green,blue,red,purple,gold][:len(m)]);ax.set_title(names[col],pad=6)
            for k,x in enumerate(a.arc):ax.text(x+.32,k,f'{x:.2f}',va='center',fontsize=10)
            ax.set_yticks(y,['保留并修正','仅查长期模型','固定切换当拍','全部历史重拟合','近 60 s 重拟合'][:len(m)])
            ax.set_ylim(len(m)-.5,-.5);ax.set_xlim(0,22);ax.set_xlabel('长弧 RMS（cm）');ax.axvline(11.5,color=gray,lw=1,ls=':')
    export(f,'forks','竖虚线为长弧 11.5 cm 要求。最后两种重拟合方案均保留短期修正。分叉只覆盖当弯与出口窗。')
def second():
    z=tab('repeat_groups')
    f,axs=plt.subplots(1,2,figsize=(12.8,6.3));f.subplots_adjust(left=.156,right=.948,top=.699,bottom=.19,wspace=.18)
    head(f,'第二个弯为何回退','长时试验最后一次经过两种工况时，在第二个弯前分叉。每个方向的 12 趟合并后，每个地面各 24 个入弯状态。',
         ['长弧','完整掉头'],[blue,green])
    for ax,p,title in zip(axs,['B','A'],['软地重载','硬地轻载']):
        modes=['live','latest','early','read','earlyread'];a=z[z.target==p].set_index('mode').loc[modes]
        y=np.arange(len(a));ax.set_title(title,pad=6)
        for v,delta,c in [('arc',-.165,blue),('turn_cm',.165,green)]:
            ax.barh(y+delta,a[v],color=c,height=.3)
            for k,x in enumerate(a[v]):ax.text(x+.2,k+delta,f'{x:.2f}',va='center',fontsize=9)
        ax.set_yticks(y,['持续写回','最新模型＋修正','起步模型＋修正','最新模型单用','起步模型单用'] if p=='B' else ['']*5)
        ax.set_ylim(4.55,-.55);ax.set_xlim(0,a[['arc','turn_cm']].values.max()*1.2);ax.set_xlabel('割台横偏 RMS（cm）')
    export(f,'second','各分支共用进入弯道前的车辆、价值与控制状态。仅第 1 种会在该弯中改写长期系数。')


def exit_plot():
    f,axs=plt.subplots(3,2,figsize=(12.6,9.4),gridspec_kw={'height_ratios':[1,1,1.3]})
    f.subplots_adjust(top=.797,left=.085,right=.97,bottom=.101,wspace=.22,hspace=.35)
    names=['最新模型＋短期修正','最新模型单用','起步模型＋短期修正'];cs=[red,blue,green]
    head(f,'同一状态下，转向指令何时反向','长弧结束前约 6.4 m 分叉，冻结长期系数。各自按测得的参考曲率从正变负的位置对齐，竖虚线为零点。',names,cs)
    a=tab('reversal');w=a[a['mode']=='latest'].sort_values('turnout')
    for col,(idx,tag) in enumerate([(11,'最新模型加修正，转出误差居中'),(23,'最新模型加修正，转出误差最大')]):
        r=w.iloc[idx];ax=axs[:,col]
        ax[0].set_title(f"{tag}   {r.route} / {r.seed}",fontsize=11.5,pad=10)
        for p in ax:
            p.axvline(0,color=gray,ls='--',lw=1.3);p.axhline(0,color=gray,lw=.7);p.set_xlim(-5.4,7.25)
        for m,c in zip(['latest','read','early'],cs):
            h=a[(a.route==r.route)&(a.seed==r.seed)&(a.pattern==r.pattern)&(a['mode']==m)].iloc[0]
            d=load(H/h.mat);z=d['Z'];x=z[:,1]-d['g'][2]-h.zero_ref_m
            for i,(y,units) in enumerate([(z[:,15],'半差指令（m/s）'),(z[:,41],'实际横摆率（rad/s）'),(100*z[:,2],'带符号横偏（cm）')]):
                ax[i].plot(x,y,color=c,lw=1.9);ax[i].set_ylabel(units)
        ax[2].set_xlabel('相对曲率变号点的里程（m）')
    export(f,'exit','左、右两例按同一种方案的转出 RMS 排序选取。最新模型单用时，24/24 组半差更早变号，24/24 组转出 RMS 降低。')



def transfer_plot():
    f,axs=plt.subplots(1,2,figsize=(12.4,5.75))
    f.subplots_adjust(top=.695,bottom=.195,left=.078,right=.966,wspace=.27)
    head(f,'同一份长期知识，短期修正何时有帮助','左图把两种模型放在完全相同的状态与实发命令上检验。右图从同一个起点重新开过软地转出段。',['长期模型单用','长期模型加短期修正'],[blue,red])
    b=tab('forecast_groups');ax=axs[0]
    for m,c,dx in [('read',blue,-.18),('latest',red,.18)]:
        v=b[b['mode']==m].set_index('part').loc[['arc','cross','out']].dy_cm
        ax.bar(np.arange(3)+dx,v,width=.34,color=c)
        for j,u in enumerate(v):ax.text(j+dx,u+.15,f'{u:.2f}',ha='center',fontsize=10)
    ax.set_ylim(0,10);ax.set_xticks(range(3),['长弧内','跨过曲率零点','转出段内'])
    ax.set_ylabel('1 s 横向位移预测误差（cm）');ax.set_title('相同历史下的预测误差',pad=9)
    ax=axs[1];d=tab('reversal').pivot(index=['pattern','route','seed'],columns='mode',values='turnout').sort_values('latest')
    for _,y in d.iterrows():ax.plot([0,1],[y['read'],y.latest],color='#8ca7b6',lw=1.25)
    for j,(key,c) in enumerate([('read',blue),('latest',red)]):ax.scatter(np.full(len(d),j),d[key],s=21,color=c,zorder=4)
    ax.set_xticks([0,1],['单用   13.21 cm','加修正   19.38 cm']);ax.set_ylim(bottom=0);ax.set_xlim(-.24,1.24)
    ax.set_title('24/24 组转出误差升高',pad=9);ax.set_ylabel('转出段横偏 RMS（cm）')
    export(f,'transfer','每条连线是同一入弯状态的两条实际分支。长弧内、跨零点和转出段窗口会重叠，统计单位始终是 24 个工况。')
if __name__=='__main__':
    paths();paired();retention();curves();forks();long_plot();second();exit_plot();transfer_plot()

