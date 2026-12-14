"""Chinese report figures, generated only from saved raw trajectories and audited score tables."""
from data9 import *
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



COL=dict(sync=blue,pure=gold,history=purple,direct=green,smooth=red,body=gray)
NAMES=dict(sync='V8.1',pure='仅直接调用',history='仅加一拍历史',direct='V9',smooth='历史平滑',body='状态增量')
ALL=['sync','pure','history','direct']
def get(k,r,s,p,m):
    return load(path(dict(cohort=k,scene='r'+str(r)+'_'+p+('_mirror' if k=='mirror' else ''),mode=m,seed=s)))
def compare(k='short',r=10300340,s=1820183,name='short',ms=('sync','pure','history','direct')):
    old=(k=='archive');heading='首次换地的割台轨迹与响应' if not old else '同一右弯，不同初始扰动和测量噪声'
    sub=('V8.1 已见路线 8613883，软到硬。' if old else f'路线 {r}，种子 {s}。')+'上排为等比例割台实际 XY，下方按首次换地的时刻对齐。'
    fig,axes=plt.subplots(4,2,figsize=(12,10.4),gridspec_kw={'height_ratios':[1.65,1,1,1]})
    fig.subplots_adjust(left=.09,right=.97,bottom=.1,hspace=.59,wspace=.21,top=.81)
    if old:ms=['sync']
    head(fig,heading,sub,['参考路径']+[NAMES[m] for m in ms],[gray]+[COL[m] for m in ms],['--']+['-']*len(ms))
    for j in range(2):
        a=axes[:,j];p=['ABA','BAB'][j] if k=='short' else ['ABABABABABA','BABABABABAB'][j]
        for m in ms:
            if old:
                sc=[1493219,1517887][j]
                q=next(q for q in jobs('prefix') if q['origin']=='reversed' and q['route']==8613883 and q['seed']==sc and q['pattern'][0]=='B')
                d=load(src(q));a[0].set_title(f'种子 {sc}   /   '+['持续在带','短时越界'][j])
            else:
                d=get(k,r,s,p,m);a[0].set_title(['硬地轻载 → 软地重载','软地重载 → 硬地轻载'][j]+('   /   镜像' if k=='mirror' else ''))
            start=switches(d['job'],d)[0];t=d['trace'][start:start+101];v=t[:,1]-t[0,1];tm=np.arange(len(t))*.2;col=COL[m]
            if m==ms[0]:
                g=d['reference'];ds=g[:,0]-t[0,1];a[0].plot(*g[(ds>=0)&(ds<=16),1:3].T,color=gray,lw=1.25,ls='--',zorder=5)
            a[0].plot(*t[v<=16,4:6].T,color=col,lw=1.7)
            for ax,y in zip(a[1:],[t[:,2]*100,t[:,15],t[:,40]]):ax.plot(tm,y,color=col,lw=1.7)
        a[0].set_aspect('equal',adjustable='box');a[0].set_xlabel('X（m）');a[0].set_ylabel('Y（m）')
        a[1].axhspan(-5,5,color='#e1f2ec',zorder=-2)
        for ax,label in zip(a[1:],['割台横偏（cm）','实发半差（m/s）','车速（m/s）']):
            ax.set_xlim(0,12);ax.axvspan(5,6,color='#dbe6f4',zorder=-1);ax.set_ylabel(label);ax.set_xlabel('首次换地后时间（s）')
    export(fig,name,'图中左偏为正。绿色为 ±5 cm，蓝色为 5–6 s。持续性考核覆盖换地后 6–20 s，全窗评分另见分组表。')

def exits(k='long',name='exits',r=7337717,seed=1257803,p='ABABABABABA',modes=ALL):
    f,axes=plt.subplots(4,2,figsize=(12.4,10.5),gridspec_kw={'height_ratios':[1.72,1,1,1]})
    f.subplots_adjust(top=.807,wspace=.205,hspace=.53,bottom=.098,left=.085,right=.969)
    h=18+2*(p[0]=='B');side=['左','右'] if k not in ('mirror','reversed') else ['右','左']
    head(f,'末次进入软地，连续两弯的转出过程',f'路线 {r}，种子 {seed}。上排为等比例割台实际 XY，其余各排以长弧结束为零点。',['参考路径']+[NAMES[m] for m in modes],[gray]+[COL[m] for m in modes],['--']+['-']*len(modes))
    for j in range(2):
        a=axes[:,j]
        for m in modes:
            d=get(k,r,seed,p,m);t=d['trace'];b=d['gates'][h+j];ell=b[3]-b[2];s=t[:,1]-b[2]
            x=d['reference'];ds=x[:,0]-b[2];i=(s>=-6.4)&(s<=ell+5);l=(ds>=-6.4)&(ds<=ell+5)
            if m==modes[0]:a[0].plot(*x[l,1:3].T,ls='--',lw=1.35,color='#9cabb4',zorder=10)
            a[0].plot(*t[i,4:6].T,color=COL[m])
            for ax,y in zip(a[1:],[100*t[:,2],t[:,15],t[:,40]]):ax.plot(s[i],y[i],color=COL[m],lw=1.9)
        a[0].set_title('第'+['一','二'][j]+f'弯  ·  {side[j]}转  ·  全程第 {h+j+1} 弯');a[0].set_ylabel('Y（m）');a[0].set_xlabel('X（m）');a[0].set_aspect('equal',adjustable='box')
        a[1].axhline(0,color=gray,lw=.8)
        for ax,lab in zip(a[1:],['带符号横偏（cm）','实发速度半差（m/s）','车身纵速（m/s）']):
            ax.set_ylabel(lab);ax.set_xlim(-6.4,ell+5);ax.axvspan(0,ell,color='#e3ebf3',zorder=-2)
        a[3].set_xlabel('距长弧结束的站距（m）')
    export(f,name,'阴影只标出转出段。两弯的横偏纵轴分别缩放。上方轨迹重叠时，以带符号横偏核对厘米级差异。')

def performance():
    g=tab('groups').set_index(['cohort','group','mode'])
    fig,axes=plt.subplots(2,3,figsize=(13,8.1))
    fig.subplots_adjust(left=.077,right=.981,bottom=.117,top=.76,hspace=.55,wspace=.23)
    head(fig,'双履带控制器性能对比   /   换地适应与连续两弯转出',
        '柱长为逐趟割台横偏 RMS 的均值（cm），越短越好。上排每法 12 趟，下排原向、镜像各 24 趟。四种方法均从冷启动在线学习。',
        ['V8.1   原融合','仅直接调用局部响应','仅加一拍历史','V9   历史 + 直接调用'],[COL[m] for m in ALL])
    panels=[('短程进软地   ·   0–6 s',[('short','B','new6','首 6 s')]),
            ('短程进软地   ·   6–20 s',[('short','B','rms620','持续段')]),
            ('镜像回硬地   ·   6–20 s',[('mirror','A','rms620','持续段')])]
    for metric,title in [('whole_RMS_cm','连续 22 弯   ·   全程'),('last_out_cm','末次软地   ·   第一弯转出'),('last_second','末次软地   ·   第二弯转出')]:
        panels.append((title,[(k,'all',metric,t) for k,t in zip(['long','mirror'],['原向','镜像'])]))
    for i,(ax,(title,groups)) in enumerate(zip(axes.flat,panels)):
        vals=[];loc=[];ticks=[];cs=[]
        for j,(k,l,col,label) in enumerate(groups):
            for h,m in enumerate(ALL):
                v=g.loc[k,l,m];assert v.n==12*len(groups)
                vals.append(v[col]);loc.append(j*5+h);cs.append(COL[m])
                if i<3:ticks.append(['V8.1','直接','历史','V9'][h])
        ax.barh(loc,vals,height=.68,color=cs)
        if i==2:ax.set_xlim(0,max(vals)*1.7)
        else:ax.set_xlim(0,max(vals)*1.31)
        for j,(x,y,c) in enumerate(zip(vals,loc,cs)):
            s=f'{x:.3f}'
            if i==2:s+=f'  ·  {int(g.loc[k,l,ALL[j]].stay620)}/12'
            ax.text(x+ax.get_xlim()[1]*.023,y,s,va='center',color=c,fontsize=10.4,weight='bold')
        if ticks:ax.set_yticks(loc,ticks)
        else:ax.set_yticks([1.5,6.5],['原向','镜像']);ax.axhline(4,color='#cbdbe1',lw=.8)
        ax.invert_yaxis();ax.set_title(title,pad=12);ax.grid(False,axis='y')
        ax.xaxis.set_major_locator(MaxNLocator(4,min_n_ticks=3));ax.set_xlabel('横偏 RMS（cm）')
    export(fig,'performance','右上角的分数为 6–20 s 内全部 71 个测点在 ±5 cm 的趟数。下排两次转出分别从长弧结束计至完整掉头结束，镜像与原向共用车辆及噪声。')

def paired():
    x=tab('changes').query("base=='sync' and method=='direct' and cohort in ['long','mirror']")
    fig,axes=plt.subplots(2,3,figsize=(12.7,8.1))
    fig.subplots_adjust(left=.094,right=.987,bottom=.136,top=.761,wspace=.26,hspace=.57)
    head(fig,'同路线、同种子的逐对变化','每点为一对 V9 减 V8.1 的割台横偏 RMS（cm）。负值表示改善。每横组 3 个种子，转出另含两种地面顺序。',
         ['1712951','1746277','1783027'],[blue,gold,purple])
    for u,k in enumerate(['long','mirror']):
        for j,(ax,metric,name) in enumerate(zip(axes[u],['rms620','last_out_cm','last_second'],['回硬地 6–20 s','软地第一弯转出','软地第二弯转出'])):
            z=x[x.cohort==k];z=z if j else z[z.group=='A'];rs=sorted(z.route.unique())
            maxv=max(abs(z[metric]))*1.16
            ax.set_xlim(-maxv,maxv);ax.axvspan(-maxv,0,color='#e4f3ed');ax.axvline(0,color=gray,lw=1)
            for i,s in enumerate(sorted(z.seed.unique())):
                for m,b in enumerate(['A','B']):
                    a=z[(z.seed==s)&(z.group==b)]
                    pos=np.array([rs.index(r) for r in a.route])+(i-1)*.22
                    ax.scatter(a[metric],pos,s=39,marker=['o','D'][m],color=[blue,gold,purple][i],edgecolor='white',linewidth=.55,zorder=3,alpha=.91)
            ax.set_yticks(range(4),rs);ax.set_ylim(3.5,-.5);ax.grid(False,axis='y')
            ax.xaxis.set_major_locator(MaxNLocator(5))
            ax.set_xlabel('RMS 变化（cm）');ax.set_title(['原向','镜像'][u]+'  ·  '+name+'   '+str(sum(z[metric]<0))+'/'+str(len(z)),fontsize=11.5,pad=12)
    export(fig,'paired','标题分数为改善对数。绿底为改善。圆点为先软后硬，菱形为先硬后软。每幅横轴独立缩放，原向与镜像按相同车辆配对。')

def learning():
    f,axs=plt.subplots(2,2,figsize=(12.4,8.4))
    f.subplots_adjust(top=.765,wspace=.22,hspace=.46,left=.082,right=.974,bottom=.13)
    head(f,'从换地到稳定跟踪，还需要多少秒','每格每法 12 趟，测量正常，0.2 s 交互一次。下排在每个时点另用 156 个独立试题起点检验 1 s 横向位移预测。',
         [NAMES[m] for m in ALL],[COL[m] for m in ALL])
    for i,(k,y,title) in enumerate([('short','B','短程进软地'),('mirror','A','镜像回硬地')]):
        a,b=axs[:,i];a.set_title(title+'   /   实际割台横偏');b.set_title(title+'   /   独立驾驶试题')
        x=tab(k+'_series');v=tab(k+'_bench')
        for m in ALL:
            z=x[(x['mode']==m)&(x.target==y)].groupby('sec').ey_cm.agg(rms)
            a.plot(z.index,z,color=COL[m],lw=2)
            q=v[(v['mode']==m)&(v.target==y)]
            if len(q):
                est=q.groupby('sec')[m].mean()
                b.plot(est.index,est,color=COL[m],lw=2)
        for ax,lab in zip([a,b],['逐时跨趟 RMS（cm）','试题 RMS 均值（cm）']):
            ax.set_xlim(0,20);ax.set_xlabel('首次换地后时间（s）');ax.set_ylabel(lab)
            ax.axvspan(6,20,color='#e6f3ef',zorder=-2);ax.axhline(5,color=red,lw=1.2,ls='--');ax.set_ylim(bottom=0)
    export(f,'learning','浅绿为 6–20 s。上排按时刻统计，不能替代逐趟全窗判定。下排使用各自的模型读法，镜像组只对两种主要方法进行复测。')


def mechanism():
    x=tab('fork_groups').query("target=='A' and offset==0")
    f,axs=plt.subplots(1,2,figsize=(12,5.5))
    f.subplots_adjust(top=.685,wspace=.32,left=.155,right=.975,bottom=.2)
    head(f,'同状态切换   /   改变左右履带的响应会怎样','旧路线 V8.1 首次回硬地。每方向 24 个相同起点。从换地当拍开始干预，左图越短越好，右图越长越好。',['左转','右转'],[blue,green])
    arms=['sync','repeat','history','direct','equalDrive','equalLag','swapLag']
    lab=['V8.1','多复算一次','仅加历史','V9','令右驱动增益为 1','两侧滞后取均值','互换两侧滞后']
    for j,(ax,col,title) in enumerate(zip(axs,['rms620','stable'],['6–20 s 横偏 RMS（cm）','全窗在 ±5 cm 内的趟数'])):
        for i,side in enumerate(['left','right']):
            z=x[x.side==side].set_index('method').loc[arms]
            loc=np.arange(len(z))+(i-.5)*.38
            ax.barh(loc,z[col],height=.355,color=[blue,green][i])
            for u,val in zip(loc,z[col]):
                ax.text(val+[.04,.45][j],u,f'{val:.2f}' if not j else str(int(val))+'/24',va='center',color=[blue,green][i],fontsize=9.6)
        ax.set_yticks(np.arange(len(z)),lab if not j else ['V8.1','多复算','仅历史','V9','改增益','同滞后','换滞后'])
        ax.set_xlim(0,[2.03,30][j]);ax.set_ylim(len(z)-.5,-.5);ax.set_title(title,pad=10)
        ax.grid(False,axis='y');ax.axhline(3.5,color='#b2c2ce',lw=1)
        if j:ax.set_xticks([0,6,12,18,24])
    export(f,'mechanism','分隔线上方只改变控制器，下方保持 V8.1、只改仿真车辆。交换左右滞后后，右弯的越界转移到了左弯。')

def sustained():
    g=tab('groups');g=g[g['mode'].isin(['sync','direct'])].set_index(['cohort','group','mode'])
    f,axs=plt.subplots(1,2,figsize=(12,6.6))
    f.subplots_adjust(top=.728,left=.173,right=.967,wspace=.31,bottom=.16)
    head(f,'换地后持续跟踪   /   平均误差与越界分开读','每个场景每法 4 条路线 × 3 个种子，比较首次变化后 6–20 s 的 71 个测点。左右分别为逐趟 RMS 均值和持续在带趟数。',['V8.1','V9'],[blue,green])
    items=[('short','B','短程进软地'),('long','B','原向进软地'),('mirror','B','镜像进软地'),('short','A','短程回硬地'),('long','A','原向回硬地'),('mirror','A','镜像回硬地'),
            ('stress','AAA','全硬地'),('stress','ACA','仅变侧向附着'),('stress','AHA','硬地加载'),('stress','BSB','软地卸载'),('stress','mix','空间混合')]
    for j,(ax,col,title) in enumerate(zip(axs,['rms620','stay620'],['横偏 RMS（cm）   /   越小越好','全窗在 ±5 cm 内   /   越多越好'])):
        for i,(k,g0,name) in enumerate(items):
            u,v=[g.loc[k,g0,m][col] for m in ('sync','direct')]
            ax.plot([u,v],[i-.105,i+.105],color='#a6bcc2',lw=1.6)
            for m,x,l in zip(['sync','direct'],[u,v],[i-.105,i+.105]):ax.scatter(x,l,s=46,c=COL[m],zorder=3,edgecolor='white',lw=.6)
            ax.text([2.15,12.95][j],i,(f'{u:.3f} → {v:.3f}' if j==0 else f'{int(u)} → {int(v)}'),ha='left',va='center',color=red if (v>u if j==0 else v<u) else ink,fontsize=10)
        ax.set_ylim(10.7,-.75);ax.set_yticks(range(len(items)),[p[2] for p in items] if not j else [str(i+1) for i in range(len(items))]);ax.grid(False,axis='y')
        ax.set_xticks([0,.5,1,1.5,2] if not j else [0,3,6,9,12]);ax.set_xlim((0,3.18) if not j else (0,16.3));ax.set_title(title,pad=10)
        for y in [2.5,5.5]:ax.axhline(y,color='#c8d8da',lw=1)
    export(f,'sustained','右图与左图逐行对应。数字为 V8.1 → V9，橙色标出回退。全硬地采用同一标记点。镜像与原向共享车辆，压力试验与短程共享车辆。')

def split():
    x=tab('split_groups').set_index(['cohort','stage','target','arm'])
    arms=['sync','speedOnly','sensitivity','nominal','oldSpeed','direct','repeat','directRepeat']
    labs=['V8.1','只换车速投影','只换动作灵敏度','保留旧灵敏度','保留旧车速投影','V9','V8.1 多复算一次','V9 多复算一次']
    f,axs=plt.subplots(1,3,figsize=(13.1,6.05))
    f.subplots_adjust(top=.71,bottom=.185,left=.171,right=.974,wspace=.19)
    head(f,'从同一状态出发   /   分开交换规划中的预测量','每组沿用 V8.1 的车辆状态、完整记忆、起点和噪声。各列为割台横偏 RMS 均值（cm），越短越好。虚线是 V8.1 基线。')
    for j,(ax,ix,col,name) in enumerate(zip(axs,[('long','early','B'),('long','first','B'),('mirror','second','B')],['early','mean_cm','mean_cm'],['原向进软地 0–6 s   ·   12 对','原向第一弯左转出   ·   24 对','镜像第二弯左转出   ·   24 对'])):
        vals=np.array([x.loc[(*ix,m),col] for m in arms])
        loc=np.arange(len(vals))
        cs=[blue,gray,purple,gold,gray,green,blue,green]
        ax.barh(loc,vals,color=cs,height=.62);ax.set_xlim(0,max(vals)*1.26)
        for i,y in enumerate(vals):ax.text(y+.024*max(vals),i,f'{y:.3f}',va='center',color=cs[i],fontsize=10)
        ax.axvline(vals[0],color=blue,ls='--',lw=1);ax.axhline(5.5,color='#ced9e1',lw=.8)
        ax.set_yticks(loc,labs if not j else []);ax.set_ylim(len(loc)-.5,-.5);ax.grid(False,axis='y');ax.set_title(name,fontsize=11.6,pad=12)
        ax.set_xlabel('横偏 RMS（cm）');ax.xaxis.set_major_locator(MaxNLocator(4))
    export(f,'split','“只换”以 V8.1 为起点。“保留旧”以 V9 为起点。左列从换地时开始干预，右两列在长弧结束前 6.4 m 分别开始。均为事后诊断。')

def main():
    compare('archive',name='old');compare()
    compare('long',9300212,1712951,'long')
    compare('mirror',9405060,1746277,'mirror')
    exits('mirror','exit_mirror',9510320,1783027,'BABABABABAB')
    exits('long','exit_long',9615343,1746277,'BABABABABAB')
    performance();learning();paired();sustained();mechanism();split()
if __name__=='__main__':main()
