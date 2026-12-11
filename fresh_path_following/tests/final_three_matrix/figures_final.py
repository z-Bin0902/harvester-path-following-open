"""Typeset vector figures from the new paired native trajectories."""
import argparse
import csv
from functools import lru_cache
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import h5py
from score_final import ARMS, MAIN, OUT, DEST, NAMES, inventory, series, band, phase_masks, table

CASES,MEMBER,LOCATION=inventory()
PALETTE={'fixed':'#ba5c24','mhe':'#14765b','rl':'#244f93'}
MARK={'fixed':'s','mhe':'^','rl':'o'}
LINE={'fixed':'--','mhe':'-.','rl':'-'}
PATHS=('turn_left','turn_right','s_bend','compound_omega')
PN=dict(turn_left='左 90° 弯',turn_right='右 90° 弯',s_bend='S 弯',compound_omega='双 Ω',straight='直线')
PH=dict(initial='上线',straight='稳定直线',turn='完整转弯',exit='出弯后 6 s',switch='四次换向',middle='中间长圆弧',turn_exit='转弯及出弯')
SP=(.8,1.,1.25,2.)
registered=[]
png=OUT/'figures'
pdf=DEST/'图件'

def style():
    f=Path('/System/Library/Fonts/Supplemental/Arial Unicode.ttf')
    font_manager.fontManager.addfont(str(f));plt.rcParams.update({'font.family':[font_manager.FontProperties(fname=str(f)).get_name(),'DejaVu Sans'],
       'font.size':9,'axes.titleweight':'normal','axes.titlesize':10,'axes.linewidth':.6,'xtick.labelsize':8,'ytick.labelsize':8,
       'axes.unicode_minus':False,'pdf.fonttype':42,'svg.fonttype':'none','axes.spines.top':False,'axes.spines.right':False,
       'legend.frameon':False,'savefig.facecolor':'white','axes.axisbelow':True,'lines.solid_capstyle':'round'})

def figs(r,c,height=4.3):
    fig,axes=plt.subplots(r,c,figsize=(7.05,height),layout='constrained',squeeze=False)
    fig.get_layout_engine().set(w_pad=.045,h_pad=.045,wspace=.05,hspace=.04,rect=(0,0,1,.922))
    return fig,axes

def handles():
    return [Line2D([],[],color=PALETTE[a],ls=LINE[a],marker=MARK[a],lw=1.45,ms=4,label=NAMES[a]) for a in ARMS]

def legend(fig,hs=None,cols=3):
    hs=handles() if hs is None else hs
    fig.legend(handles=hs,ncol=cols,loc='upper center',bbox_to_anchor=(.5,1.007),handlelength=2.3,fontsize=8.8,columnspacing=1.7)

def save(fig,key,title,source):
    png.mkdir(exist_ok=True,parents=True);pdf.mkdir(exist_ok=True,parents=True)
    fig.savefig(png/(key+'.png'),dpi=280);fig.savefig(pdf/(key+'.pdf'),metadata={'Title':title,'Creator':'Path tracking study'})
    registered.append(dict(file=key,title=title,source=source));plt.close(fig)

def panel(ax,j,title):
    ax.set_title('('+chr(97+j)+')  '+title,loc='left',pad=5)
    ax.grid(axis='y',linewidth=.45,color='#d6dbdf')

def line(ax,x,y,a,marker=True):
    ax.plot(x,y,color=PALETTE[a],ls=LINE[a],marker=MARK[a] if marker else None,ms=4,lw=1.5,label=NAMES[a])

@lru_cache(maxsize=12000)
def data(i,a):return json.loads((OUT/'scores'/i/(a+'.json')).read_text())['data']

def folder(i,a):return LOCATION[i][0]/'runs'/i/a

def ids(suite):return list(dict.fromkeys(MEMBER[suite].values()))

def mean(ids0,ph):
    keep=[i for i in ids0 if all(ph in data(i,a)['phases'] for a in ARMS)]
    return len(keep),{a:np.mean([data(i,a)['phases'][ph]['cm'] for i in keep]) if keep else np.nan for a in ARMS}

def rows_for(i,a):
    f=folder(i,a)
    return series(f),np.loadtxt(f/'segments.csv',delimiter=',',ndmin=2)

def arg_id(cond,path,v):
    return MEMBER['paper'][f'{cond}_p{PATHS.index(path)+1}v{SP.index(v)+1}']

def bandplot(ax,sg):
    for start,length,k0,k1 in sg:
        if max(abs(k0),abs(k1))>1e-10:ax.axvspan(start,start+length,color='#d9dedc',alpha=.48,lw=0,zorder=-3)

def header(tr,truth):
    t=tr['t_s'];tt=truth['t_s'];psi=np.interp(t,tt,np.unwrap(truth['psi_rad']));l=4.-np.interp(t,tt,truth['lr_m'])
    return np.interp(t,tt,truth['x_m'])+l*np.cos(psi),np.interp(t,tt,truth['y_m'])+l*np.sin(psi)

def draw_profiles():
    sets=[arg_id('P1B',p,2.) for p in PATHS]
    for key,title,mode in [('fig01_tracks','四类路径的割台轨迹','track'),('fig02_lateral','四类路径的有符号横向误差','ey')]:
        fig,axs=figs(2,2,4.7 if mode=='track' else 4.5)
        for j,(ax,i,path) in enumerate(zip(axs.flat,sets,PATHS)):
            for a in ARMS:
                tr,sg=rows_for(i,a)
                if mode=='track':
                    if a==ARMS[0]:ax.plot(tr['ref_x_m'],tr['ref_y_m'],color='#26282a',lw=2,alpha=.7,label='参考路径')
                    truth=np.genfromtxt(folder(i,a)/'truth.csv',delimiter=',',names=True)
                    x,y=header(tr,truth);line(ax,x,y,a,False)
                else:
                    if a==ARMS[0]:bandplot(ax,sg)
                    line(ax,tr['s_truth_m'],100*tr['ey_truth_m'],a,False)
            panel(ax,j,PN[path]);ax.set_xlabel('地面 X（m）' if mode=='track' else '沿参考路径的里程（m）')
            ax.set_ylabel('地面 Y（m）' if mode=='track' else '横向误差（cm）')
            if mode=='track':ax.set_aspect('equal',adjustable='datalim')
            else:ax.axhline(0,color='#414141',lw=.5)
        hs=handles()
        if mode=='track':hs=[Line2D([],[],color='#26282a',lw=2,label='参考路径')]+hs
        legend(fig,hs,len(hs));save(fig,key,title,'paper / P1B / 2.0 m/s / 4 条路径')

def phase_grid(key,title,phases,labels,panels,source,height=4.35):
    fig,axs=figs(2,2,height)
    for j,(ax,ph) in enumerate(zip(axs.flat,phases)):
        rows=[mean(group,ph) for group in panels];xx=np.arange(len(labels))
        for a in ARMS:line(ax,xx,[x[1][a] for x in rows],a)
        panel(ax,j,PH[ph]);ax.set_xticks(xx,[f'{lab}\n({n})' for lab,(n,_) in zip(labels,rows)],fontsize=8)
        ax.set_xlim(-.23,len(labels)-.77);ax.set_ylim(bottom=0);ax.set_ylabel('横向 RMS（cm）')
    legend(fig);save(fig,key,title,source)

def general_phases():
    paper=ids('paper');phase_grid('fig03_paper_phases','论文 48 工况的分阶段精度',MAIN,[f'{v:g} m/s' for v in SP],
           [[i for i in paper if CASES[i]['speed_mps']==v] for v in SP],'paper / 各速度下相同的四路径、三种车辆工况')
    fig,axs=figs(2,2,4.0)
    for j,(ax,(cond,ph)) in enumerate(zip(axs.flat,[(c,p) for c in ('P2','P1B') for p in ('turn','exit')])):
        caption=('满载' if cond=='P2' else '软胎')+' · '+PH[ph]
        xx=np.arange(4);den=[];vals={a:[] for a in ARMS}
        for v in SP:
            paired=[(arg_id(cond,p,v),arg_id('K0',p,v)) for p in PATHS]
            common=[(x,y) for x,y in paired if all(ph in data(i,a)['phases'] for i in (x,y) for a in ARMS)];den.append(len(common))
            for a in ARMS:vals[a].append(np.mean([data(x,a)['phases'][ph]['cm']-data(y,a)['phases'][ph]['cm'] for x,y in common]) if common else np.nan)
        for a in ARMS:line(ax,xx,vals[a],a)
        ax.axhline(0,color='#444',lw=.6);panel(ax,j,caption);ax.set_xticks(xx,[f'{v:g}\n({n})' for v,n in zip(SP,den)])
        ax.set_xlabel('目标车速（m/s）');ax.set_ylabel('相对空载变化（cm）')
    legend(fig);save(fig,'fig04_load_tire','满载与软胎相对空载的配对变化','paper / 同一路径同一速度与 K0 配对')

def steering():
    i=arg_id('P1B','compound_omega',2.);fig,axs=figs(3,1,4.8)
    for a in ARMS:
        tr,sg=rows_for(i,a);t=tr['t_s'];s=tr['s_truth_m'];vehicle=np.loadtxt(folder(i,a)/'vehicle.csv',delimiter=',',ndmin=2);tt=vehicle[:,0]
        vals=[np.rad2deg(tr['delta_cmd_rad']),np.rad2deg(np.interp(t,tt,vehicle[:,4])),np.rad2deg(np.interp(t,tt,vehicle[:,3]))]
        for j,ax in enumerate(axs.flat):
            if a==ARMS[0]:bandplot(ax,sg)
            line(ax,s,vals[j],a,False)
    for j,(ax,ttl,unit) in enumerate(zip(axs.flat,['后轮转角命令','实际后轮转角','横摆角速度'],['角度（°）','角度（°）','角速度（°/s）'])):
        panel(ax,j,ttl);ax.set_ylabel(unit)
        if j==2:ax.set_xlabel('沿参考路径的里程（m）')
    legend(fig);save(fig,'fig05_steering','双 Ω 的转向指令、实际轮角与车身响应','paper / P1B / 双 Ω / 2.0 m/s')

def initial_mirror():
    fig,axs=figs(1,2,3.05)
    levels=['small','toward','away','opposite_small','opposite_large'];xx=np.arange(len(levels))
    for j,(ax,side) in enumerate(zip(axs.flat,('L','R'))):
        fs=[MEMBER['mirror90'][f'{level}_{side}_RL'] for level in levels]
        for a in ARMS:line(ax,xx,[data(i,a)['phases'].get('turn',{}).get('cm',np.nan) for i in fs],a)
        panel(ax,j,'左 90° 弯' if j==0 else '右 90° 弯');ax.set_xticks(xx,[f'{100*CASES[i]["ey_m"]:+.0f}\n{CASES[i]["heading_deg"]:+.0f}°' for i in fs]);ax.set_ylabel('圆弧横向 RMS（cm）')
        ax.set_xlabel('初始横偏（cm）与航向偏差（°）');ax.set_ylim(bottom=0)
    top=max(ax.get_ylim()[1] for ax in axs.flat)
    for ax in axs.flat:ax.set_ylim(0,top)
    legend(fig);save(fig,'fig06_mirror','五对镜像初值的左右 90° 弯','mirror90 / R=5.8 m / 1.0 m/s / 五组镜像初值')
    fig,axs=figs(2,3,4.25)
    for j,(scene,path) in enumerate([(2,'turn_left'),(6,'turn_right'),(16,'compound_omega')]):
        fs=[MEMBER['initial'][f'E{k}_s{scene:02}'] for k in range(6)]
        xx=np.arange(6)
        for row,ph in enumerate(('initial','turn')):
            ax=axs[row,j]
            for a in ARMS:line(ax,xx,[data(i,a)['phases'].get(ph,{}).get('cm',np.nan) for i in fs],a)
            panel(ax,row*3+j,PN[path]+' · '+PH[ph]);ax.set_xticks(xx,[f'{100*CASES[i]["ey_m"]:.0f}\n{CASES[i]["heading_deg"]:+.0f}°' for i in fs],fontsize=7.1);ax.set_ylim(bottom=0)
            if j==0:ax.set_ylabel('横向 RMS（cm）')
            if row:ax.set_xlabel('初始横偏（cm）与航向偏差')
    legend(fig);save(fig,'fig07_initial','大初始横偏和航向误差下的上线及转弯','initial / 1.0 m/s 单弯与 2.0 m/s 双 Ω / 六组初值')

def mismatch():
    def by_suffix(suite,lev):return [i for label,i in MEMBER[suite].items() if label.endswith('_'+lev)]
    levels=('k0','load','tire','steer','combined')
    phase_grid('fig08_physical','车辆侧失配的四阶段精度',MAIN,['标定车','满载','软胎','转向响应变慢','三项叠加'],[by_suffix('quarter120',l) for l in levels],'quarter120 / 24 组左右 90° 几何与起点 × 5 车辆条件')
    phase_grid('fig09_predictor','控制器侧参数偏差的四阶段精度',MAIN,['标定','轮胎刚度','执行器参数','转角零位','三项叠加'],[[i for label,i in MEMBER['predictor'].items() if label.startswith(f'K{k}_')] for k in range(5)],'predictor / 16 个匹配路径与车速 × K0–K4；偏差施加于 MPC 预测模型')
    phase_grid('fig10_dynamic_load','载荷增加与侧向力组合下的精度',MAIN,['空载','恒定载荷','载荷递增','载荷递增＋外力'],[[i for label,i in MEMBER['unified'].items() if label.startswith(k+'_p')] for k in ('empty','load1200','ramp','ramp_force')],'unified / 五路径三车速 / 初始横偏 +40 cm')

def target_omega():
    H=ids('omegaH')
    phase_grid('fig11_omega_speed','参数匹配双 Ω 在四档速度下的表现',('initial','straight','turn','exit'),[f'{v:g} m/s' for v in SP],
              [[i for i in H if CASES[i]['speed_mps']==v] for v in SP],'omegaH / 8 条路径 × 4 档目标速度 × 3 档纵向力')
    high=[i for i in H if CASES[i]['speed_mps']==2.]
    fig,axes=figs(1,3,2.85)
    for j,(ax,F) in enumerate(zip(axes.flat,(0,1500,3000))):
        fs=[i for i in high if CASES[i]['force_n']==F];z=[mean(fs,f'switch{k}') for k in range(1,5)]
        for a in ARMS:line(ax,np.arange(4),[vals[a] for n,vals in z],a)
        panel(ax,j,f'{F} N');ax.set_xticks(range(4),[f'{k}\n({n})' for k,(n,_) in enumerate(z,1)]);ax.set_xlabel('换向次序');ax.set_ylim(bottom=0)
        if j==0:ax.set_ylabel('横向 RMS（cm）')
    ymax=max(ax.get_ylim()[1] for ax in axes.flat)
    for ax in axes.flat:ax.set_ylim(0,ymax)
    legend(fig);save(fig,'fig12_switches','2.0 m/s 双 Ω 的四次换向','omegaH / 2.0 m/s / 按纵向力幅值分别配对')
    phase_grid('fig13_omega_parts','双 Ω 的换向、长圆弧、完整掉头和出口',('switch','middle','turn','exit'),[f'{v:g} m/s' for v in SP],
              [[i for i in H if CASES[i]['speed_mps']==v] for v in SP],'omegaH / 按相同阶段可用工况比较')
    fig,axes=figs(1,2,3.0)
    for j,(ax,suite) in enumerate(zip(axes.flat,('omegaH','omegaN'))):
        for a in ARMS:
            pp=[];den=[]
            for v in SP:
                fs=[i for i in ids(suite) if CASES[i]['speed_mps']==v]
                ok=[(i,k) for i in fs for k in (1,2) if all('exit'+str(k) in data(i,b)['phases'] for b in ARMS)]
                den.append(len(ok));yes=sum(next(e for e in data(i,a)['exits'] if e['exit']==k)['retained_s'] is not None for i,k in ok);pp.append(100*yes/len(ok) if ok else np.nan)
            line(ax,np.arange(4),pp,a)
        panel(ax,j,'定版前留出的 H 路径' if j==0 else '此前比较用的 N 路径');ax.set_xticks(range(4),[f'{v:g}\n({n})' for v,n in zip(SP,den)]);ax.set_ylim(-2,104);ax.set_xlabel('目标车速（m/s）')
        if j==0:ax.set_ylabel('窗末持续在 ±5 cm 内（%）')
    legend(fig);save(fig,'fig14_recovery','出弯后 6 s 是否持续回到 ±5 cm','omegaH、omegaN / 各自 8 条几何 / 末段需至少持续 1 s')

def paired_dist():
    fig,axs=figs(1,3,2.9);sub=[i for i in ids('omegaH') if CASES[i]['speed_mps']==2.]
    for j,(ax,ph) in enumerate(zip(axs.flat,('switch','turn','exit'))):
        for ref,mark in [('fixed','s'),('mhe','^')]:
            delta=sorted(data(i,'rl')['phases'][ph]['cm']-data(i,ref)['phases'][ph]['cm'] for i in sub if ph in data(i,'rl')['phases'] and ph in data(i,ref)['phases'])
            if delta:ax.step(delta,np.arange(1,len(delta)+1)/len(delta),where='post',color=PALETTE[ref],ls=LINE[ref],lw=1.6,label=f'{NAMES[ref]} (n={len(delta)})')
        panel(ax,j,PH[ph]);ax.axvline(0,color='#333',lw=.7);ax.set_ylim(0,1.04);ax.set_xlabel('RL 减比较对象（cm）')
        if j==0:ax.set_ylabel('累计工况比例')
    legend(fig,[Line2D([],[],color=PALETTE[a],ls=LINE[a],label='RL 对 '+NAMES[a]) for a in ('fixed','mhe')],2)
    save(fig,'fig15_deltas','高速双 Ω 的逐工况配对误差差值','omegaH / 2.0 m/s / 各对控制器共同完成相应阶段')

def wave_trace():
    i=MEMBER['omegaH']['H04v4_W2_aligned'];fig,axs=figs(3,1,4.45)
    for a in ARMS:
        if not data(i,a)['run']['known']:continue
        tr,sg=rows_for(i,a);v=np.loadtxt(folder(i,a)/'vehicle.csv',delimiter=',',ndmin=2);t=tr['t_s']
        line(axs[0,0],t,np.interp(t,v[:,0],v[:,1]),a,False)
        line(axs[1,0],t,100*tr['ey_truth_m'],a,False);line(axs[2,0],t,np.rad2deg(tr['delta_cmd_rad']),a,False)
    axs[0,0].axhline(2,color='#444',lw=.7,ls=':')
    for j,(ttl,unit) in enumerate([('实际纵向车速','车速（m/s）'),('割台有符号横向误差','误差（cm）'),('后轮转角命令','角度（°）')]):
        ax=axs[j,0];panel(ax,j,ttl);ax.set_ylabel(unit)
    axs[2,0].set_xlabel('从起步起的时间（s）');legend(fig);save(fig,'fig16_wave','纵向力引起的实际车速波动与转向','omegaH / H04v4_W2 / 2.0 m/s / 3000 N')

def pulse_results():
    rows=[]
    pulse=list(dict.fromkeys(ids('pulse')+ids('mirror_pulse')))
    for i in pulse:
        c=CASES[i]
        if not c['side_n']:continue
        spec={k:v for k,v in c.items() if k not in ('id','onset_s','side_n')}
        base=[k for k,s in CASES.items() if s['side_n']==0 and all(s[j]==v for j,v in spec.items())];assert len(base)==1,(i,base)
        z=base[0];on=c['onset_s'];off=on+2
        for a in ARMS:
            r=data(i,a)['run'];r0=data(z,a)['run']
            if not r['known'] or not r0['known']:continue
            x,_=rows_for(i,a);y,_=rows_for(z,a);n=min(len(x),len(y));t=x['t_s'][:n]
            assert np.allclose(t,y['t_s'][:n]);w=(t>=on-1e-8)&(t<=off+8+1e-8);rec=(t>=off-1e-8)&(t<=off+8+1e-8);pre=t<on-1e-8
            ab=100*x['ey_truth_m'][:n];orig=100*y['ey_truth_m'][:n]
            assert max(abs(ab[pre]-orig[pre]),default=0)<1e-5
            if np.sum(rec)!=41:continue
            first,held,reexit=band(ab[rec]);f0,h0,_=band(orig[rec])
            rows.append(dict(id=i,off_id=z,arm=a,side=c['path'],initial_ey=c['ey_m'],heading_deg=c['heading_deg'],onset_s=on,force_n=c['side_n'],
                peak_cm=np.max(abs(ab[w])),baseline_peak_cm=np.max(abs(orig[w])),increment_peak_cm=np.max(abs(ab[w]-orig[w])),
                full_post_onset_increment_cm=np.max(abs(ab[t>=on]-orig[t>=on])),first_5cm_s=first,held_5cm_s=held,re_exited=reexit,baseline_first_s=f0,baseline_held_s=h0))
    table(OUT/'pulse_pairs.csv',rows)
    mirrors=[]
    for force in (-1000,1000):
        for a in ARMS:
            match=lambda side,f,ey:next(r for r in rows if (r['side'],r['force_n'],r['initial_ey'],r['onset_s'],r['arm'])==(side,f,ey,21,a))
            left=match('turn_left',force,-.3);right=match('turn_right',-force,.3)
            x,_=rows_for(left['id'],a);y,_=rows_for(right['id'],a);n=min(len(x),len(y))
            assert np.array_equal(x['t_s'][:n],y['t_s'][:n])
            mirrors.append(dict(arm=a,left_force_n=force,right_force_n=-force,left_id=left['id'],right_id=right['id'],
                n=n,identical_time_grid=len(x)==len(y),peak_left_cm=left['peak_cm'],peak_right_cm=right['peak_cm'],
                max_mirrored_ey_difference_cm=100*np.max(np.abs(x['ey_truth_m'][:n]+y['ey_truth_m'][:n])),
                max_mirrored_command_difference_deg=np.rad2deg(np.max(np.abs(x['delta_cmd_rad'][:n]+y['delta_cmd_rad'][:n])))))
    table(OUT/'mirror_pulse_residual.csv',mirrors)
    return rows

def pulses():
    rows=pulse_results();fig,axs=figs(2,2,4.35)
    for j,(ax,(side,metric)) in enumerate(zip(axs.flat,[(s,m) for s in ('turn_left','turn_right') for m in ('increment_peak_cm','held_5cm_s')])):
        fs=[r for r in rows if r['side']==side and abs(r['initial_ey']+.3)<1e-7]
        args=[(time,v) for time in (1,8,21) for v in (-1000,1000)];xx=np.arange(6)
        for k,a in enumerate(ARMS):
            val=[next(r[metric] for r in fs if r['arm']==a and r['onset_s']==tm and r['force_n']==v) for tm,v in args]
            vv=np.array([x if x is not None else np.nan for x in val]);ax.scatter(xx+(k-1)*.14,vv,s=21,marker=MARK[a],color=PALETTE[a])
            if metric=='held_5cm_s':
                for idx,value in enumerate(val):
                    if value is None:ax.plot(idx+(k-1)*.14,8.15,marker='x',color=PALETTE[a],ms=5)
        ax.set_xticks(xx,['上线\n−','上线\n＋','直线\n−','直线\n＋','弯道\n−','弯道\n＋'])
        panel(ax,j,PN[side]+(' · 相对无扰' if metric=='increment_peak_cm' else ' · 撤力后'));ax.set_ylim(bottom=-.25 if metric=='held_5cm_s' else 0)
        ax.set_ylabel('新增偏差峰值（cm）' if metric=='increment_peak_cm' else '持续回带用时（s）')
        if metric=='held_5cm_s':ax.set_ylim(-.25,8.7)
    legend(fig);save(fig,'fig17_force','侧向脉冲的新增偏差与持续回带时间','pulse / ±1000 N / 两侧相同起步；叉号为 8 s 内未确认')
    i=MEMBER['pulse']['s06_straight_-1000'];z=MEMBER['pulse']['s06_off_0'];fig,axs=figs(2,1,3.7)
    for a in ARMS:
        tr,sg=rows_for(i,a);base,_=rows_for(z,a);n=min(len(tr),len(base));t=tr['t_s'][:n];m=(t>=5)&(t<=40)
        err=100*tr['ey_truth_m'][:n];inc=err-100*base['ey_truth_m'][:n]
        line(axs[0,0],t[m],err[m],a,False);line(axs[1,0],t[m],inc[m],a,False)
    for j,ax in enumerate(axs.flat):ax.axvspan(8,10,color='#e7c98b',alpha=.55,lw=0);ax.axhline(0,color='#555',lw=.5);panel(ax,j,['受扰轨迹的横向误差','同一时刻相对无扰的新增偏差'][j]);ax.set_ylabel('横向误差（cm）')
    axs[0,0].axhspan(-5,5,color='#b9d9ce',alpha=.26,lw=0);axs[1,0].set_xlabel('从起步起的时间（s）')
    legend(fig);save(fig,'fig18_force_trace','直线撤力后进入右 90° 弯的响应','pulse / 右弯 / 1.0 m/s / 直线施力 −1000 N；黄色为施力期')

    fig,axs=figs(1,2,3.05)
    specs=[('turn_left',-.3,-1000),('turn_right',.3,1000),('turn_left',-.3,1000),('turn_right',.3,-1000)]
    for k,(ax,metric) in enumerate(zip(axs.flat,('peak_cm','increment_peak_cm'))):
        for j,a in enumerate(ARMS):
            vals=[next(r[metric] for r in rows if (r['side'],r['initial_ey'],r['force_n'],r['onset_s'],r['arm'])==(side,ey,fy,21.,a)) for side,ey,fy in specs]
            ax.scatter(np.arange(4)+(j-1)*.14,vals,marker=MARK[a],color=PALETTE[a],s=24)
        ax.axvline(1.5,color='#aaa',ls=':',lw=.7)
        ax.set_xticks(range(4),['左弯\n−力','右弯\n＋力','左弯\n＋力','右弯\n−力']);ax.set_ylim(bottom=0);ax.set_ylabel('横向偏差（cm）')
        panel(ax,k,['受扰后绝对峰值','与同一侧无扰轨迹的最大差'][k])
    legend(fig);save(fig,'fig22_force_mirror','镜像初值与相反侧向力下的左右 90° 弯','mirror_pulse / 左 −30 cm、+5°，右 +30 cm、−5° / 弯中相反方向施力')

def reliability():
    suites=[('paper','论文主矩阵'),('predictor','预测模型偏差'),('quarter120','90° 车辆失配'),('quarter36','90° 扩展路径'),('omega48','双 Ω 车辆失配'),('omegaH','双 Ω H 路径'),('omegaN','双 Ω N 路径'),('unified','载荷与外力')]
    fig,axs=figs(2,2,5.7)
    for j,(ax,key,ttl) in enumerate(zip(axs[0],('complete','fallback'),('未到终点的运行数','出现回退的运行数'))):
        for k,a in enumerate(ARMS):
            yy=np.arange(len(suites))+(k-1)*.21;counts=[]
            for su,_ in suites:
                group=[data(i,a)['run'] for i in ids(su)]
                counts.append(sum(not x['complete'] for x in group) if key=='complete' else sum(x['known'] and x['fallback']>0 for x in group))
            ax.barh(yy,counts,height=.19,color=PALETTE[a]);xmax=max(counts)
            for y,n in zip(yy,counts):
                if n:ax.text(n+.12,y,str(n),va='center',fontsize=6.6,color=PALETTE[a])
        ax.set_yticks(range(len(suites)),[f'{nm} ({len(ids(su))})' for su,nm in suites] if j==0 else []);ax.invert_yaxis();panel(ax,j,ttl);ax.set_xlabel('运行数');ax.set_xlim(0,max(2,ax.get_xlim()[1]*1.13))
    levels=('aligned','k0','medium','severe');names=['参数匹配','标定车','中等变化','最大变化']
    groups=[[i for tag,i in MEMBER['omega48'].items() if tag.endswith('_'+lv)] for lv in levels]
    assert all(len(g)==12 for g in groups)
    common=[mean(g,'turn') for g in groups]
    xx=np.arange(4)
    for arm in ARMS:
        line(axs[1,0],xx,[sum(data(i,arm)['run']['complete'] for i in g) for g in groups],arm)
        line(axs[1,1],xx,[entry[1][arm] for entry in common],arm)
    ax=axs[1,0];panel(ax,2,'双 Ω 各设定到达终点的场数')
    ax.set(xticks=xx,xticklabels=names,yticks=[0,3,6,9,12],ylim=(-.45,12.65),ylabel='场数（每组 12 场）')
    ax=axs[1,1];panel(ax,3,'双 Ω 共同完整掉头的精度')
    ax.set(xticks=xx,xticklabels=[f'{name}\n({v[0]})' for name,v in zip(names,common)],ylabel='横向 RMS（cm）',ylim=(0,None))
    legend(fig);save(fig,'fig19_completion','各试验组的运行完成、回退与双 Ω 车辆参数变化','上排为八个可重叠试验组实测计数。下排为 omega48 四种车辆设定，各 12 个同场对照。')
    fig,axs=figs(1,2,3.05);fs=ids('paper')
    for j,(ax,metric,ttl) in enumerate(zip(axs.flat,('p95','max'),('每条轨迹的第 95 百分位','每条轨迹的最大值'))):
        values=[]
        for a in ARMS:values.append([data(i,a)['run'][f'controller_{metric}_ms'] for i in fs if data(i,a)['run'].get(f'controller_{metric}_ms',0)>0])
        values.append([data(i,'mhe')['run'][f'mhe_solve_time_{metric}_ms'] for i in fs if data(i,'mhe')['run'].get(f'mhe_solve_time_{metric}_ms',0)>0])
        artists=ax.boxplot(values,tick_labels=['固定\nMPC','自适应\nMPC','RL\n策略','MHE\n估计'],patch_artist=True,showfliers=True,flierprops=dict(markersize=2,alpha=.6),medianprops=dict(color='#111'))
        for patch,col in zip(artists['boxes'],[PALETTE[a] for a in ARMS]+['#7d698d']):patch.set_facecolor(col);patch.set_alpha(.6)
        ax.axhline(200,color='#333',lw=.8,ls=':');ax.set_yscale('log');ax.set_ylabel('模块耗时（ms，对数轴）');panel(ax,j,ttl)
    save(fig,'fig20_computing','同一仿真主机的逐拍计算耗时','paper / 48 工况 / 水平线为 200 ms；各模块分别计时')
    fig,axs=figs(2,2,4.1)
    for j,ax in enumerate(axs.flat):
        for cond,color,ls in [('K0','#333333','-'),('P2','#895a90','--'),('P1B','#258184','-.')]:
            i=arg_id(cond,'compound_omega',2.);f=folder(i,'mhe');tr,_=rows_for(i,'mhe')
            m=np.genfromtxt(f/'mhe_theta.csv',delimiter=',',names=True);q=m['valid']>.5
            theta=m[f'theta{j+1}'];s=np.interp(m['t_s'][q],tr['t_s'],tr['s_truth_m'])
            ax.plot(s,theta[q]/theta[0],color=color,ls=ls,lw=1.3)
        panel(ax,j,f'第 {j+1} 个集总参数');ax.set_ylabel('估计值 / 名义初值')
        if j>1:ax.set_xlabel('沿参考路径的里程（m）')
    legend(fig,[Line2D([],[],color=c,ls=ls,label=n) for n,c,ls in [('空载','#333','-'),('满载','#895a90','--'),('软胎','#258184','-.')]],3)
    save(fig,'fig21_mhe','MHE 在线参数估计的沿程变化','paper / 2.0 m/s 双 Ω / 仅有效估计 / 以名义初值归一化')

def main():
    style();p=argparse.ArgumentParser();p.add_argument('--part',choices=['core','all'],default='all');args=p.parse_args()
    draw_profiles();general_phases();steering()
    if args.part=='all':
        initial_mirror();mismatch();target_omega();paired_dist();wave_trace();pulses();reliability()
        from figures_detail import render_details
        new=render_details()
        if not any(r['file']==new[0]['file'] for r in registered):registered.extend(new)
        assert len(registered)==38
        table(OUT/'figure_index.csv',sorted(registered,key=lambda x:x['file']))
        from atlas_final import build
        build(sample=False)
    print('Generated',len(registered),'scientific figures in PNG and vector PDF.',flush=True)

if __name__=='__main__':main()
