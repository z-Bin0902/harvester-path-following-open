"""Chinese report figures, generated only from saved raw trajectories and audited score tables."""
from data7 import *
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

def paths(fork=True,extra=False):
    fig,axes=plt.subplots(4,2,figsize=(12.2,10.1),gridspec_kw={'height_ratios':[1.65,1,1,1]})
    fig.subplots_adjust(top=.80,wspace=.23,hspace=.5,left=.084,bottom=.111,right=.97)
    if fork:
        title='相同起点换地，主动调速改变了哪一段轨迹';labels=['V6.1','恢复标称偏好','相同均值恒定偏好'];modes=['live','nominal','mean']
        ref=4179529;seed=813137
    else:
        title='首次换地时的割台实际轨迹与误差';labels=['V6','V6.1','V7'];modes=['baseNom','joint','rate']
        ref=4611737;seed=887213
    if extra:
        title='不同动作判断方式下的首次换地'
        labels=['V6.1','V7','V7.1'];modes=['joint','rate','rateSlip'];ref=6180217;seed=1101181
    group='extra' if extra else 'test'
    head(fig,title,f'路线 {ref}，种子 {seed}。上排等比例显示割台 XY，其余以切换时刻为零点。左偏为正。',['参考路径']+labels,[gray,red,blue,green],['--','-','-','-'])
    for col,p in enumerate(['ABA','BAB']):
        a=axes[:,col]
        if fork:
            old=get('speedtest',ref,p,seed,'joint',V6);d=get('fork',ref,p,seed,'joint')
        else:old=get(group,ref,p,seed,'joint')
        r=old['reference'];k=old['cuts'][0];i=(r[:,0]>=k)&(r[:,0]<=k+16)
        a[0].set_title(['硬地轻载 → 软地重载','软地重载 → 硬地轻载'][col])
        a[0].plot(*r[i,1:3].T,color=gray,ls='--',zorder=8,lw=1.4)
        a[0].set_aspect('equal',adjustable='box');a[0].set_xlabel('X（m）');a[0].set_ylabel('Y（m）')
        for m,c in zip(modes,[red,blue,green]):
            if fork:t=d['Z'][:,:,list(d['labels']).index(m)]
            else:
                f=get(group,ref,p,seed,m);t=f['trace'][switches(f['job'],f)[0]:]
            i=t[:,1]-t[0,1]<=16;a[0].plot(*t[i,4:6].T,color=c)
            for ax,y in zip(a[1:],[t[:,2]*100,t[:,15],t[:,40]]):ax.plot(t[:,0]-t[0,0],y,lw=1.8,color=c)
        a[1].axhspan(-5,5,color='#d9eee5',zorder=-1)
        for ax,l in zip(a[1:],['横偏（cm）','转向半差（m/s）','实测纵速（m/s）']):
            ax.set_ylabel(l);ax.set_xlim(0,10);ax.axvspan(5,6,color='#e3ebf3',zorder=-2)
        a[3].set_xlabel('换地后时间（s）')
    export(fig,'fork' if fork else 'extra' if extra else 'paths','绿色带为 ±5 cm，蓝灰底为换地后第 5–6 s。' + ('恒定偏好取原分支前 31 个时点均值，仅作事后干预。' if fork else '同一起步条件，各分支独立从冷启动运行。'))

def last_exit():
    from lock7 import LROUTES,LSEEDS
    f,axes=plt.subplots(4,2,figsize=(12.3,10.6),gridspec_kw={'height_ratios':[1.6,1,1,1]})
    f.subplots_adjust(top=.81,wspace=.21,hspace=.5,left=.089,right=.97,bottom=.104)
    r=LROUTES[0];seed=LSEEDS[0]
    head(f,'连续作业的末次软地转出','预先按编号取首条路线与首个种子。图中站距从长弧结束起算，灰底为转出段。',['参考路径','V6.1','V7'],[gray,blue,red],['--','-','-'])
    for j,p in enumerate(['ABABABABABA','BABABABABAB']):
        a=axes[:,j];k=18+j*2
        a[0].set_title(f'{r}  /  {seed}     从'+['硬地','软地'][j]+f'出发，第 {k+1} 弯')
        d=get('longrun',r,p,seed,'joint');g=d['gates'][k];R=d['reference']
        i=(R[:,0]>=g[2]-5)&(R[:,0]<=g[3]+6);a[0].plot(*R[i,1:3].T,ls='--',color=gray,lw=1.5,zorder=10)
        a[0].set_aspect('equal',adjustable='box');a[0].set_xlabel('X（m）');a[0].set_ylabel('Y（m）')
        for mode,c in zip(['joint','rate'],[blue,red]):
            d=get('longrun',r,p,seed,mode);t=d['trace'];s=t[:,1]-g[2];i=(s>=-5)&(s<=g[3]-g[2]+6)
            a[0].plot(*t[i,4:6].T,color=c);L=d['supportLog']
            for ax,x in zip(a[1:],[t[:,2]*100,L[:,:5].mean(1),t[:,15]]):ax.plot(s[i],x[i],color=c,lw=1.9)
        a[1].axhspan(-5,5,color='#e1f4eb',zorder=-1);a[2].set_ylim(-.05,1.05)
        for ax,label in zip(a[1:],['横偏（cm）','近期修正权重','转向半差（m/s）']):
            ax.set_ylabel(label);ax.axvspan(0,g[3]-g[2],color='#e6edf4',zorder=-2);ax.set_xlim(-5,g[3]-g[2]+6)
        a[3].set_xlabel('距长弧末的站距（m）')
    export(f,'exit','上排等比例割台实际 XY。左偏为正。权重为提案前 5 步的短期模型修正均值，取值 0–1，不代表 RL 的转向占比。')

def compare_scores():
    f,axes=plt.subplots(2,2,figsize=(12.1,8.5))
    f.subplots_adjust(top=.763,left=.088,right=.976,bottom=.113,wspace=.19,hspace=.45)
    head(f,'简化模型改善了哪类动作的判断','追加连续复验，在相同的 V6.1 历史上评分。三个阶段分别有 1,140、1,499、2,841 个起点。',['V6.1 覆盖权重','V7','V7.1'],[gray,blue,green])
    h=tab('repeat_rank');a=tab('repeat_sign');b=tab('repeat_sign_proposal')
    for ax,t,metric,title in zip(axes.flat,[h,a,a,b],['accuracy','recall','reject','recall'],['有益与有害动作的配对排序正确率','五档动作中，有害动作的识别率','五档动作中，有益动作的误拒率（越低越好）','控制器提案中，有害动作的识别率']):
        t=t[t.history=='joint']
        if 'min_cm' in t:t=t[t.min_cm==0]
        t=t.set_index(['score','stage','target'])
        for ix,(score,c) in enumerate(zip(['weight','response','slip'],[gray,blue,green])):
            values=np.array([t.loc[(score,i,j),metric] for i,j in [('new','A'),('new','B'),('mature','B')]])*100
            pos=np.arange(3)+(ix-1)*.251
            ax.bar(pos,values,width=.224,color=c)
            for j,v in zip(pos,values):ax.text(j,v+2.3,f'{v:.1f}',ha='center',fontsize=9.8,color=c)
        ax.set_ylim(0,111);ax.set_yticks(np.arange(0,101,25));ax.set_xticks(range(3),['首次硬地','首次软地','末次软地'])
        ax.set_title(title);ax.set_ylabel('百分比（%）');ax.grid(axis='x',visible=False)
    export(f,'actions','有害指 1 s 后的横向位移预测绝对误差变大。异号对分母为 2,870 / 5,718 / 14,552。提案有害数为 184 / 466 / 1,787。')
def learning():
    f,axes=plt.subplots(2,2,figsize=(12.3,8.35))
    f.subplots_adjust(top=.768,left=.081,right=.97,bottom=.12,hspace=.46,wspace=.23)
    head(f,'初次适应速度与已经学到的知识分开看','追加留出。上排为每种方法、每个方向 12 趟的独立预测均值，下排分别检查记忆的取用和保留。',['V6.1','V7','V7.1'],[gray,blue,green])
    x=tab('extra_curve');x=x[x.event=='new']
    for ax,target,name in zip(axes[0],['A','B'],['首次硬地','首次软地']):
        for m,c in zip(['joint','rate','rateSlip'],[gray,blue,green]):
            t=x[(x.target==target)&(x['mode']==m)].groupby('sec').dy_cm.mean()
            ax.plot(t.index[:-1],t.values[:-1],color=c);ax.scatter(20,t.iloc[-1],color=c,s=36,edgecolor='white',lw=.6)
        ax.set_title(name+'，横向位移预测');ax.set_xlim(-.4,21);ax.axhline(5,ls='--',lw=1.3,color=red)
        ax.set_xticks([0,2,4,6,8,10,20]);ax.set_xlabel('换地后时间（s）');ax.set_ylabel('独立预测 RMS（cm）');ax.set_ylim(bottom=0)
        ax.axvspan(10.1,19.8,color='#eaf0f3',zorder=-1);ax.text(14.95,ax.get_ylim()[1]*.7,'未抽测',color=gray,ha='center')
    ax=axes[1,0];a=tab('extra_readout_groups').query("target=='B' and sec==20 and mode=='rateSlip'").iloc[0]
    ax.set_title('V7.1 初到软地 20 s，同一份记忆的四种读法')
    for i,(m,c) in enumerate(zip(['current','bank','retarget_fast','retarget'],[red,gold,blue,green])):
        val=a[m];ax.bar(i,val,color=c,width=.63);ax.text(i,val+.16,f'{val:.2f}   ({int(a["pass_"+m])}/12)',fontsize=9.5,ha='center',color=c)
    ax.set_xticks(range(4),['当拍全修正','仅长期','重查并加修正','重查仅长期']);ax.set_ylim(0,6.5);ax.set_ylabel('独立预测 RMS（cm）');ax.axhline(5,color=red,lw=1,ls='--');ax.grid(axis='x',visible=False)
    ax=axes[1,1];t=tab('visits').query("cohort=='repeat' and mode=='rateSlip' and event=='new'")
    for v,c,g,lab in [('B',red,'o','后来遇到软地'),('A',green,'s','后来遇到硬地')]:
        b=t[t.target==v];ax.plot(b.visit,b.long_cm,marker=g,color=c,label=lab)
        ax.text(4.90,b.long_cm.iloc[-1]+(.8 if v=='B' else -.9),f'{b.long_cm.iloc[-1]:.2f}',ha='center',color=c,fontsize=10)
    ax.legend();ax.set_title('V7.1 每次重入前，长期模型记得多少');ax.set_xticks(range(1,6));ax.set_xlabel('进入第二种地面的次数');ax.set_ylabel('独立预测 RMS（cm）');ax.set_ylim(-1,20)
    export(f,'learning','每 0.2 s 一次交互。红虚线为 5 cm。重查只使用各题起点的速度差，属于离线诊断。括号为第 20 s 的达标趟数。')


def example():
    from reduced import reduced
    from query6 import queries
    from risk6 import measured
    q=next(q for q in jobs('repeat') if q['route']==6737713 and q['pattern'].startswith('B') and q['mode']=='joint')
    d=load(raw(q));h=load(raw(q).with_name('actions.mat'));t=d['trace'];v=d['rawNav'];i=741;j=np.where(h['ix']==i+1)[0][0]
    U=h['plan'][j:j+1];idx=np.repeat(i,6)
    p,_,_,mass,lev=reduced(t,np.array([i]),U)
    _,L,D=measured(d,idx,U[0]);Q=queries(d,idx,U[0])['both']
    g=np.clip((p-L)*D/(D**2+np.finfo(float).eps*1e4),0,1)
    w=Q+(D**2/(D**2+1+lev))[:,None]*(g[:,None]-Q)
    f,axes=plt.subplots(3,2,figsize=(12.2,8.9))
    f.subplots_adjust(top=.78,left=.093,wspace=.24,hspace=.44,bottom=.11,right=.965)
    head(f,'同一拍换一个动作，近期知识的价值就会变','路线 6737713，种子 1180109。首次换到硬地后 3.4 s，V6.1 第 742 行，未来 1 s 的共同带速命令相同。',['长期预测','长期加全短期','V7.1 重算的修正权重','分支实发转向'],[blue,red,green,ink])
    for col,a in enumerate([2,4]):
        ax=axes[:,col];tt=np.arange(6)/5
        ax[0].set_title(['保持当前半差 · 近期修正有益','每拍加大半差 · 近期修正有害'][col])
        ax[0].step(tt,np.r_[t[i,11],U[0,a]],where='pre',lw=2,color=ink)
        ax[0].set_ylim(0,.78);ax[0].set_ylabel('半差（m/s）')
        branch=h['out'][j,a];psi=v[i,2]
        truth=100*((branch[:,1]-v[i,1])*np.cos(psi)-(branch[:,0]-v[i,0])*np.sin(psi))
        z=[]
        for m,c in enumerate([blue,red]):
            state=np.array([t[i,47],t[i,46],(t[i,53]-t[i,52])/2]);angle=0.;y=0.;ys=[];prev=t[i,11]
            fit=d['memoryLog'][i,:36].reshape(2,3,6)[:m+1].sum(0)
            for u in U[0,a]:
                nxt=state+fit@np.r_[state,u,prev,1];h1=angle+.1*(state[0]+nxt[0])
                y+=10*(t[i,51]*(np.sin(angle)+np.sin(h1))+state[1]*np.cos(angle)+nxt[1]*np.cos(h1))
                ys.append(y);prev=u;angle=h1;state=nxt
            e=np.r_[0,np.array(ys)-truth];close(ys[-1],L[a]+D[a]*m,1e-6);z.append(e[-1])
            ax[1].plot(tt,e,color=c,marker='o',ms=3.3)
            ax[1].text(1.02,e[-1],f'{e[-1]:+.2f}',va='center',color=c,fontsize=10)
        ax[1].axhline(0,color=gray,lw=.8);ax[1].set_ylim(-4.2,4.2);ax[1].set_ylabel('预测减真值（cm）')
        ax[2].plot(tt[1:],w[a],color=green,marker='o',ms=5)
        ax[2].set_ylabel('短期修正权重');ax[2].set_xlabel('分叉后的时间（s）')
        ax[2].set_ylim(-.04,1.1)
        for z0 in ax:z0.set_xlim(0,1.18);z0.set_xticks(tt)
    export(f,'example','中排是局部横向位移预测误差，区别于闭环横偏。V7.1 在右侧仍给出较高权重，漏判了这次有害修正。')
def pairs():
    f,axs=plt.subplots(2,2,figsize=(12.25,8.1))
    f.subplots_adjust(top=.77,left=.091,wspace=.22,hspace=.48,bottom=.13,right=.968)
    head(f,'同一批路线，两个转出方向的变化不一致','每点是一趟与同场 V6.1 的差。零线以下为改善。每组 4 条路线、3 个种子、2 种顺序，按路线分列。',['首次留出 V7','追加复验 V7','追加复验 V7.1'],[blue,purple,green])
    x=tab('changes').query("before=='joint' and cohort in ['longrun','repeat']")
    for ax,metric,lbl in zip(axs.flat,['last_out_cm','last_right_out','whole_RMS_cm','duration_s'],['末次软地第一弯转出','同一对弯的第二弯转出','22 弯全程横偏','单趟作业时间']):
        ax.set_title(lbl);ax.axhline(0,color=ink,lw=1);ax.grid(axis='x',visible=False)
        for j,(k,m,c) in enumerate([('longrun','rate',blue),('repeat','rate',purple),('repeat','rateSlip',green)]):
            a=x[(x.cohort==k)&(x['after']==m)].sort_values(['route','seed','pattern'])
            for i,(r,z) in enumerate(a.groupby('route')):
                loc=j*5+i
                ax.scatter(loc+np.linspace(-.28,.28,len(z)),z[metric],color=c,alpha=.78,s=19)
                ax.plot([loc-.36,loc+.36],[z[metric].mean()]*2,color=c,lw=2.7)
            ax.axvspan(j*5-.5,j*5+3.5,color=c,alpha=.042)
        ax.set_ylabel('时间差（s）' if metric=='duration_s' else 'RMS 差（cm）')
        ax.set_xticks([1.5,6.5,11.5],['留出 V7','复验 V7','复验 V7.1'])
    export(f,'paired','每条短横线是该路线 6 个配对的均差。两批分开比较，追加复验的 V7、V7.1 使用相同路线和种子。')
if __name__=='__main__':
    paths();paths(False);paths(False,True);last_exit();compare_scores();learning();example();pairs()

