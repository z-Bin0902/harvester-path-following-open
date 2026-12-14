"""Chinese report figures, generated only from saved raw trajectories and audited score tables."""
from data8 import *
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


NAMES={'joint':'V6.1','rate':'V7','rateSlip':'V7.1','query':'仅动态查询','refine':'仅重评','both':'动态查询＋重评','local':'V8','center':'重定基准','partial':'部分融合'}
COL={'joint':gold,'rate':gold,'rateSlip':blue,'query':purple,'refine':red,'both':'#287c90','local':green,'partial':'#752C67'}
NAMES['sync']='V8.1';COL['sync']=purple
def trajectory(k,r,seed,p,m):
    return get(k,r,p+('_mirror' if k in ('mirror','reversed') else ''),seed,m)
def windows(k='dev',route=6180217,seed=1101181,modes=('rateSlip','both','local'),name='dev'):
    f,axs=plt.subplots(4,2,figsize=(12.3,10),gridspec_kw={'height_ratios':[1.7,1,1,1]})
    f.subplots_adjust(left=.085,right=.97,top=.81,bottom=.1,hspace=.55,wspace=.24)
    head(f,'首次换地时的控制器性能对比',f'路线 {route}，种子 {seed}。割台实际 XY 等比例，下面三排由首次换地起计时。',['参考路径']+[NAMES[m] for m in modes],[gray]+[COL[m] for m in modes],['--']+['-']*len(modes))
    for j,p in enumerate(['ABA','BAB']):
        a=axs[:,j]
        for mode in modes:
            d=trajectory(k,route,seed,p,mode);t=d['trace'];start=switches(d['job'],d)[0]
            t=t[start:start+56];tm=t[:,0]-t[0,0];v=t[:,1]-t[0,1];i=v<=16;col=COL[mode]
            if mode==modes[0]:
                rr=d['reference'];s=rr[:,0]-d['cuts'][0];ind=(s>=0)&(s<=16);a[0].plot(*rr[ind,1:3].T,ls='--',color=gray,zorder=6,lw=1.25)
            a[0].plot(*t[i,4:6].T,color=col)
            for ax,y in zip(a[1:],[100*t[:,2],t[:,15],t[:,40]]):ax.plot(tm,y,color=col,lw=1.7)
        a[0].set_aspect('equal',adjustable='box');a[0].set_title(['硬地轻载 → 软地重载','软地重载 → 硬地轻载'][j]);a[0].set_ylabel('Y（m）');a[0].set_xlabel('X（m）')
        a[1].axhspan(-5,5,color='#dcefe6',zorder=-2)
        for ax,lab in zip(a[1:],['带符号横偏（cm）','实发速度半差（m/s）','车身纵速（m/s）']):
            ax.set_ylabel(lab);ax.set_xlim(0,10);ax.axvspan(5,6,color='#dfe9f5',zorder=-1)
        a[3].set_xlabel('换地后时间（s）')
    export(f,name,'左偏为正。绿带为 ±5 cm，蓝灰底为换地后第 5–6 s。正式回带从完整掉头结束时起算。')

def exits(k='long',name='exits',r=7337717,seed=1257803,p='ABABABABABA',modes=('joint','rateSlip','local')):
    f,axes=plt.subplots(4,2,figsize=(12.4,10.5),gridspec_kw={'height_ratios':[1.72,1,1,1]})
    f.subplots_adjust(top=.807,wspace=.205,hspace=.53,bottom=.098,left=.085,right=.969)
    h=18+2*(p[0]=='B');side=['左','右'] if k not in ('mirror','reversed') else ['右','左']
    head(f,'末次进入软地，连续两弯的转出过程',f'路线 {r}，种子 {seed}。上排为等比例割台实际 XY，其余各排以长弧结束为零点。',['参考路径']+[NAMES[m] for m in modes],[gray]+[COL[m] for m in modes],['--']+['-']*len(modes))
    for j in range(2):
        a=axes[:,j]
        for m in modes:
            d=trajectory(k,r,seed,p,m);t=d['trace'];b=d['gates'][h+j];ell=b[3]-b[2];s=t[:,1]-b[2]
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
def learning():
    f,axs=plt.subplots(2,2,figsize=(12.1,8.3))
    f.subplots_adjust(top=.765,wspace=.22,hspace=.47,left=.085,right=.975,bottom=.13)
    head(f,'软地的持续适应，分开看仿真轨迹与模型预测','硬地轻载进入软地重载。每个控制器 4 条路线 × 3 个种子，按距首次切换的时间对齐。',['V6.1','V7.1','V8'],[gold,blue,green])
    x=tab('test_series');q=x.query("pattern=='ABA'")
    for m in ['joint','rateSlip','local']:
        v=q[q['mode']==m];a=v.groupby('sec');ax=axs[0,0];ax.plot(a.ey_cm.mean().index,a.ey_cm.mean(),color=COL[m])
        ax=axs[0,1];ax.plot(a.ey_cm.mean().index,a.ey_cm.agg(rms),color=COL[m])
    for ax,title,lab in zip(axs[0],['实际横偏均值，左偏为正','每个时点跨 12 趟的横偏 RMS'],['横偏（cm）','横偏 RMS（cm）']):
        ax.set_title(title);ax.set_ylabel(lab);ax.axvspan(6,20,color='#e8f2f3',zorder=-2);ax.axvline(6,color=gray,lw=1,ls='--')
    x=tab('test_bench').query("target=='B'")
    for m in ['joint','rateSlip','local']:
        v=x[x['mode']==m].groupby('sec').frozen.mean()
        axs[1,0].plot(v.index,v,color=COL[m])
    v=x[x['mode']=='local'].groupby('sec')[['free_static','free_roll','free_local']].mean()
    for c,m,lab in zip([blue,red,green],v.columns,['仅起点重查','逐步重查与重评','再融入局部响应']):
        axs[1,1].plot(v.index,v[m],color=c,lw=1.9,label=lab)
    axs[1,1].legend(loc='upper right',fontsize=9.2)
    for ax,lab in zip(axs[1],['旧考试，用当拍固定系数评分','同一 V8 历史，比较三种查询方式']):
        ax.set_title(lab);ax.set_ylabel('1 s 横移预测 RMS（cm）');ax.axhline(5,color=gray,lw=1.15,ls='--');ax.set_ylim(bottom=0)
    for ax in axs.flat:
        ax.set_xlabel('换地后时间（s）');ax.set_xlim(0,20);ax.set_xticks([0,2,4,6,8,10,12,14,16,18,20])
    export(f,'learning','上排浅底为 6–20 s。下排每个时点先对 156 个独立起点求 RMS，再按趟平均。右下用相同的预计纵速，未读未来实测值。')


def performance():
    f,axes=plt.subplots(2,3,figsize=(12.6,7.95),sharey='row')
    f.subplots_adjust(top=.75,wspace=.12,hspace=.61,bottom=.132,left=.081,right=.977)
    head(f,'控制器性能对比   /   末次软地连续两弯与全程','割台横偏 RMS，越低越好。每组每法 4 条路线 × 3 个种子 × 2 种地面顺序，逐趟等权。原向先左转，镜像先右转。',
         ['V6.1  联合调速','V7.1  提案判断','V8  动态调用','V8.1  统一车速预览'],[gold,blue,green,purple])
    x=tab('groups')
    for i,(groups,ms,prefix) in enumerate([(('long','mirror'),['joint','rateSlip','local'],'首批'),(('confirm','reversed'),['rateSlip','local','sync'],'复验')]):
        d=x[x.cohort.isin(groups)].set_index(['cohort','mode'])
        for j,(name,metric) in enumerate(zip(['第一弯转出','第二弯转出','全程 22 弯'],['last_out_cm','last_second','whole_RMS_cm'])):
            ax=axes[i,j];ax.set_title(prefix+'   /   '+name,pad=11)
            ax.set_ylim(0,[2.7,5.25][i])
            for l,m in enumerate(ms):
                v=np.array([d.loc[k,m][metric] for k in groups])
                bars=ax.bar([0+.28*(l-1),1+.28*(l-1)],v,width=.248,color=COL[m])
                ax.bar_label(bars,fmt='%.2f',fontsize=9.8,padding=3,color=COL[m],weight='bold')
            ax.set_xticks([0,1],['原向','镜像']);ax.xaxis.grid(False)
            if not j:ax.set_ylabel('横偏 RMS（cm）')
    export(f,'performance','上下两排是先后锁定的不同路线，同排内配对比较。每根柱为 24 趟。镜像沿用车辆、起点扰动与噪声，不能当成新增的独立车辆。')
def adaptive():
    f,axes=plt.subplots(2,2,figsize=(12.3,8.1),sharex=True)
    f.subplots_adjust(top=.758,wspace=.205,hspace=.44,bottom=.129,left=.078,right=.973)
    modes=['rateSlip','local','sync']
    head(f,'首次换地后，控制器能否持续稳住割台','复验每格每法 12 趟，曲线为逐时刻跨趟横偏 RMS。图内数字为第 6–20 s 全部 71 个测点均在 ±5 cm 内的趟数。',
        [NAMES[m] for m in modes],[COL[m] for m in modes])
    for ax,k,p,ttl in zip(axes.flat,['follow','follow','confirm','reversed'],['ABA','BAB','ABABABABABA','ABABABABABA'],
                         ['短程  ·  硬地 → 软地','短程  ·  软地 → 硬地','连续原向  ·  硬地 → 软地','连续镜像  ·  硬地 → 软地']):
        x=tab(k+'_series');x=x[x.pattern==p];z=tab(k+'_hold');z=z[z.pattern==p]
        ax.set_title(ttl);ax.axvspan(6,20,color='#EAF3F1',zorder=-2);ax.axhline(5,color=gray,ls='--',lw=1)
        for j,m in enumerate(modes):
            v=x[x['mode']==m].groupby('sec').ey_cm.agg(rms)
            ax.plot(v.index,v,color=COL[m])
            t=z[z['mode']==m]
            ax.text(.985,.92-j*.108,f"{NAMES[m]}   {t.stable.sum()}/{len(t)}",transform=ax.transAxes,color=COL[m],weight='bold',ha='right',va='top',
                    fontsize=10,bbox=dict(boxstyle='round,pad=.17',fc='white',ec='none',alpha=.85))
        ax.set_ylabel('横偏 RMS（cm）');ax.set_xlabel('换地后时间（s）');ax.tick_params(labelbottom=True);ax.set_xlim(0,20);ax.set_ylim(0,max(6,ax.get_ylim()[1]));ax.set_xticks(np.arange(0,21,2))
    export(f,'adaptive','阴影为持续性考察时段。虚线为 5 cm，逐时刻的跨趟 RMS 不能替代逐趟判定。首次换地与末次软地转出分别计分。')


def paired():
    f,axs=plt.subplots(2,2,figsize=(12,8.4),sharex=True)
    f.subplots_adjust(top=.75,left=.089,right=.976,bottom=.12,hspace=.46,wspace=.24)
    head(f,'同一路线与种子，V8.1 的两弯会一起改善吗','每个点代表一趟相对 V8 的变化，负数表示横偏 RMS 减少。每条路线有 3 个种子、2 种起始地面。',['硬地出发','软地出发'],[blue,red])
    dat=tab('changes').query("before=='local' and after=='sync'")
    for i,k in enumerate(['confirm','reversed']):
        t=dat[dat.cohort==k].sort_values(['route','seed','pattern'])
        for j,col in enumerate(['last_out_cm','last_second']):
            ax=axs[i,j];ax.axhline(0,c=ink,lw=1.2)
            title=('复验原向' if not i else '复验镜像')+'  ·  第'+('一' if not j else '二')+'弯'
            ax.set_title(f'{title}  ·  {sum(t[col]<0)}/24 改善',pad=10)
            for l,(r,q) in enumerate(t.groupby('route')):
                if l%2==0:ax.axvspan(l-.46,l+.46,color='#eef4f6',zorder=-2)
                for b,(s,u) in enumerate(q.groupby('seed')):
                    ax.scatter([l+.24*(b-1)-.042,l+.24*(b-1)+.042],u[col],c=[blue,red],s=38,zorder=3,edgecolors='white',linewidths=.45)
            ax.set_xticks(np.arange(4),list(t.route.unique()));ax.tick_params(labelbottom=True)
            ax.xaxis.grid(False);ax.set_ylabel('RMS 差值（cm）');ax.set_xlim(-.55,3.55);ax.margins(y=.14)
    export(f,'paired','横轴为路线号。每组的三个点对从左至右依次对应种子 1493219、1517887、1534421。原向和镜像重复使用同一批种子。')

def recovery():
    f,axs=plt.subplots(2,2,figsize=(12.15,8.3))
    f.subplots_adjust(top=.758,wspace=.225,hspace=.40,bottom=.124,left=.085,right=.973)
    modes=['rateSlip','local','sync']
    head(f,'软地返回硬地，右弯中的短时越界','复验镜像，仅按 V8.1 在第 6–20 s 是否越界分组。实线为同组同一时点均值，阴影为第 6.2–6.6 s。',[NAMES[m] for m in modes],[COL[m] for m in modes])
    x=tab('lag')
    for j,title in enumerate(['8 趟持续在带','4 趟曾越界']):
        a=axs[:,j];a[0].set_title(title+'   /   带符号横偏')
        a[1].set_title(title+'   /   每拍转向命令增量')
        for m in modes:
            z=x[(x['mode']==m)&(x.miss==j)]
            if m=='sync':
                for _,r in z.groupby(['route','seed']):a[0].plot(r.sec,r.ey_cm,lw=1,color=COL[m],alpha=.23)
            t=z.groupby('sec')[['ey_cm','du']].mean()
            a[0].plot(t.index,t.ey_cm,color=COL[m]);a[1].plot(t.index,t.du,color=COL[m])
        a[0].axhline(5,ls='--',color=gray,lw=1);a[0].set_ylim(-3.5,7)
        a[1].axhline(-.105,ls='--',color=gray,lw=1);a[1].set_ylim(-.12,.13)
        for ax,lab in zip(a,['横偏（cm）','半差增量（m/s 每拍）']):
            ax.set_xlim(4,8);ax.set_xlabel('换地后时间（s）');ax.set_ylabel(lab);ax.axvspan(6.2,6.6,color='#e9eff5',zorder=-2)
    export(f,'recovery','紫色细线为 V8.1 各趟。虚线分别为 +5 cm 和每拍 -0.105 m/s 限制。分组使用事后结果，不能将图中的关联当作在线判据。')



def sustained():
    f,axes=plt.subplots(1,2,figsize=(12.5,6.85))
    f.subplots_adjust(top=.68,bottom=.145,wspace=.57,left=.172,right=.968)
    modes=['rateSlip','local','sync']
    head(f,'首次换地后 6–20 s   /   持续跟踪对比','每组每法 4 条路线 × 3 个种子。数字为全窗均在 ±5 cm 内的趟数，点的位置为逐趟横偏 RMS 的均值，越靠左越好。',
         [NAMES[m] for m in modes],[COL[m] for m in modes])
    for j,ax in enumerate(axes):
        ax.set_title(['硬地轻载 → 软地重载','软地重载 → 硬地轻载'][j],pad=13)
        labels=['新路线  ·  短程','新路线  ·  连续原向','新路线  ·  连续镜像','已见路线  ·  短程','已见路线  ·  连续原向','已见路线  ·  连续镜像']
        for l,k in enumerate(['follow','confirm','reversed','test','long','mirror']):
            p=('BAB' if j else 'ABA') if l%3==0 else ('BABABABABAB' if j else 'ABABABABABA')
            if l<3:
                a=tab(k+'_hold');a=a[a.pattern==p].groupby('mode').agg(e620=('e620','mean'),stay620=('stable','sum'))
            else:
                a=tab('review_groups');a=a[(a.origin==k)&(a.pattern==p)].set_index('mode')
            y=5-l
            for b,m in enumerate(modes):
                pt=y-.248*(b-1);v=a.loc[m,'e620'];n=int(a.loc[m,'stay620'])
                ax.hlines(pt,0,v,color=COL[m],lw=2.7,alpha=.58);ax.scatter(v,pt,s=28,color=COL[m])
                ax.text(v+.075,pt,f'{n}/12',ha='left',va='center',size=9.5,weight='bold',color=COL[m])
        ax.axhline(2.5,color='#7e919d',lw=1,ls='--');ax.set_yticks(np.arange(5,-1,-1),labels)
        ax.set_ylim(-.52,5.52);ax.set_xlim(0,2.55);ax.yaxis.grid(False);ax.set_xlabel('6–20 s 横偏 RMS（cm）')
    export(f,'sustained','虚线上方为独立复验，下方为 V8.1 对已见工况的复查。每趟检查 71 个测点。镜像与原向配对，回带考核另从完整掉头结束起算。')


if __name__=='__main__':
    m=('rateSlip','local','sync')
    performance();sustained();recovery();adaptive();paired();windows()
    windows('test',7847203,1394191,('joint','rateSlip','local'),'paths')
    windows('follow',8863283,1576889,m,'short')
    exits();exits('mirror','mirror')
    exits('confirm','confirm',8394131,1493219,modes=m)
    exits('reversed','reversed',8394131,1493219,modes=m)
    exits('confirm','counterexample',8517883,1534421,p='BABABABABAB',modes=m)
    learning()


