"""Figures use the physical header trace, the measured reference, and the paired turn scores."""
import csv
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch, Rectangle
from readout import OUT,road,saved,project

FIG=OUT/'figures'
COL={'base':'#246f88','mechanical':'#19805e','adverse':'#ae4d33','io20':'#946c32','reference':'#26343a'}
LABEL={'base':'基础车 · 硬地','mechanical':'重车慢响应 · 硬地','adverse':'重车慢响应 · 恶劣环境','io20':'恶劣环境 · 学 20 秒后固定'}


def records(file):return list(csv.DictReader((OUT/'scores'/file).open(encoding='utf-8-sig')))


def style():
    file='/System/Library/Fonts/Supplemental/Arial Unicode.ttf'
    try:font_manager.fontManager.addfont(file);font=font_manager.FontProperties(fname=file).get_name()
    except OSError:font='sans-serif'
    plt.rcParams.update({'font.family':font,'font.size':10,'axes.unicode_minus':False,'axes.spines.top':False,
                         'axes.spines.right':False,'axes.titlelocation':'left','axes.labelcolor':'#25343b',
                         'axes.edgecolor':'#60727a','xtick.color':'#35464d','ytick.color':'#35464d','legend.frameon':False})
    FIG.mkdir(exist_ok=True)


def vehicle():
    fig,(a,b)=plt.subplots(1,2,figsize=(11.4,5.1),width_ratios=[1,1.22],layout='constrained')
    a.set_aspect('equal');a.set(xlim=(-2.25,2.25),ylim=(-1.85,3.2),title='双履带收获机俯视示意');a.axis('off')
    a.add_patch(FancyBboxPatch((-.76,-1.12),1.52,2.49,boxstyle='round,pad=.07,rounding_size=.16',fc='#e5e9e0',ec='#53695f',lw=1.3))
    for x,s in [(-.98,'左'),(.98,'右')]:
        a.add_patch(FancyBboxPatch((x-.25,-1.35),.5,2.68,boxstyle='round,pad=.02,rounding_size=.2',fc='#52625d',ec='#354741'))
        for yy in np.linspace(-1.12,1.09,11):a.plot([x-.2,x+.2],[yy,yy],c='#95a39a',lw=.8)
        for y in [-.69,.69]:
            a.scatter(x,y,s=49,facecolor='#f3cb70',edgecolor='#423d27',zorder=5)
        a.text(x,-1.58,s+'履带',ha='center')
        a.annotate('',(x,1.78),(x,1.28),arrowprops=dict(arrowstyle='-|>',color='#29758a',lw=2))
    a.add_patch(Rectangle((-1.65,1.9),3.3,.27,fc='#b8d6c4',ec='#3b6955'));a.scatter(0,2.035,color='#174e3c',s=25)
    a.text(0,2.47,'割台中心（跟踪点）',ha='center');a.annotate('',(0,2.16),(0,2.4),arrowprops=dict(arrowstyle='-',color='#354741'))
    a.scatter(0,0,s=55,facecolor='white',edgecolor='#283c35');a.text(0,-.29,'质心',ha='center')
    a.annotate('前向',(.20,1.03),(.20,.18),ha='center',arrowprops=dict(arrowstyle='-|>',color='#425950'))
    a.annotate('四个接地点',(1.0,-.68),(1.45,-.15),ha='center',arrowprops=dict(arrowstyle='-',color='#665c43'),fontsize=9)
    b.axis('off');b.set(xlim=(0,10),ylim=(0,10),title='每 0.2 秒的闭环信号')
    def box(x,y,w,h,label,fc):
        b.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=.04,rounding_size=.15',fc=fc,ec='#5a6a70',lw=.8))
        b.text(x+w/2,y+h/2,label,ha='center',va='center')
    def arrow(p,q):b.annotate('',q,p,arrowprops=dict(arrowstyle='-|>',lw=1.3,color='#455a64'))
    box(.1,7.1,4,1.5,'给定参考路径\n目标速度 2.0 m/s','#e9eff2')
    box(5.5,7.1,4.3,1.5,'作业内学习与规划\n左右履带速度指令','#e1eee7');arrow((4.18,7.85),(5.47,7.85))
    box(5.5,3.8,4.3,1.7,'双履带车辆与地面\n驱动滞后、滑移、侧向擦地','#f5ebe2');arrow((7.65,7.07),(7.65,5.56))
    box(.1,3.8,4,1.7,'导航与编码器测量\n姿态、速度、两条履带带速','#e4eff2');arrow((5.45,4.65),(4.15,4.65))
    b.plot([2.1,2.1,6.0],[5.54,6.25,6.25],c='#455a64',lw=1.2);arrow((6,6.25),(6,7.08))
    box(5.5,1,4.3,1.3,'私有车辆参数与土壤图\n只进入仿真车辆','#f7f2e7');arrow((7.65,2.34),(7.65,3.75))
    fig.savefig(FIG/'双履带结构与控制器信息边界.png',dpi=185);plt.close(fig)


def example():
    reg=json.loads((OUT/'protocol.json').read_text());g=reg['evaluation_geometries'][0];seed=reg['initialization_seeds'][0]
    tag=f'r{g}_6';ref,gates=road(tag);data={}
    for label,mode,arm in [('base','base','io'),('mechanical','mechanical','io'),('adverse','adverse','io'),('io20','adverse','io20')]:
        q=saved(OUT/'runs'/tag/mode/arm/str(seed)/'run.mat',['t','fine','fix','projection','field','measured','cmd'])
        q['s'],q['e']=project(q['fine'],np.interp(q['fine'][:,0],q['t'],q['projection'][:,0]),ref);data[label]=q
    allturn=records('逐弯成绩.csv')
    def turnrow(key,j):
        return next(r for r in allturn if int(r['road'])==g and int(r['seed'])==seed and int(r['turns'])==6 and int(r['turn'])==j and
                    r['arm']==('io20' if key=='io20' else 'io') and r['mode']==('adverse' if key=='io20' else key))
    fig,(xy,err)=plt.subplots(2,1,figsize=(11.8,7.15),layout='constrained',gridspec_kw={'height_ratios':[1,1.05]})
    for key,ls in [('base',':'),('mechanical','--'),('adverse','-')]:
        q=data[key];xy.plot(q['fine'][::5,1],q['fine'][::5,2],c=COL[key],ls=ls,lw=1.45,label=LABEL[key])
    xy.plot(ref[::3,1],ref[::3,2],c=COL['reference'],ls=(0,(4,3)),lw=.95,label='参考路径',zorder=5)
    for idx,label,offset in [(0,'起点',(4,-13)),(-1,'终点',(3,6))]:
        xy.scatter(ref[idx,1],ref[idx,2],s=14,c=COL['reference'],zorder=6)
        xy.annotate(label,ref[idx,1:3],xytext=offset,textcoords='offset points',fontsize=9)
    xy.set_aspect('equal',adjustable='datalim');xy.set(xlabel='X（m）',ylabel='Y（m）',
       title='第一条留出路线 · 六次连续掉头的割台实际轨迹');xy.grid(alpha=.15)
    xy.legend(ncol=4,loc='upper center',bbox_to_anchor=(.5,1.27),fontsize=9)
    for i,gat in enumerate(gates):
        err.axvspan(gat[1],gat[2],color='#dfe6f2',alpha=.82);err.text((gat[1]+gat[2])/2,.94,str(i+1),
            transform=err.get_xaxis_transform(),ha='center',va='top',fontsize=9,color='#394c64')
    err.axhspan(-5,5,color='#dceddf',zorder=0)
    for key,ls in [('base',':'),('mechanical','--'),('adverse','-')]:
        q=data[key];err.plot(q['s'][::4],q['e'][::4],c=COL[key],ls=ls,lw=1.45)
    err.set(xlim=(0,ref[-1,0]),xlabel='沿参考路径的里程（m）',ylabel='割台有符号横偏（cm）',
        title='同一路线、同一随机种子 · 蓝底为长圆弧，绿带为 ±5 cm');err.grid(axis='y',alpha=.17)
    fig.savefig(FIG/'六次掉头的实际割台轨迹与横向误差.png',dpi=185);plt.close(fig)

    j=max(range(1,7),key=lambda i:float(turnrow('adverse',i)['long_rms_cm']));gate=gates[j-1]
    fig=plt.figure(figsize=(11.6,7.8),layout='constrained')
    grid=fig.add_gridspec(2,2,width_ratios=[1,1.55],height_ratios=[1,.82]);a=fig.add_subplot(grid[:,0]);b=fig.add_subplot(grid[0,1]);c=fig.add_subplot(grid[1,1])
    lo,hi=gate[0]-4,gate[3]+14
    sel=(ref[:,0]>=lo)&(ref[:,0]<=hi);a.plot(ref[sel,1],ref[sel,2],c=COL['reference'],ls='--',lw=1.2,label='参考路径',zorder=5)
    b.axvspan(gate[1]-gate[0],gate[2]-gate[0],color='#e2e7f0');b.axvline(gate[3]-gate[0],c='#4b555a',ls=':',lw=1)
    b.axhspan(-5,5,color='#dceddf');c.axhspan(-5,5,color='#dceddf')
    for key,ls in [('mechanical',':'),('io20','--'),('adverse','-')]:
        q=data[key];sel=(q['s']>=lo)&(q['s']<=hi);a.plot(q['fine'][sel,1],q['fine'][sel,2],lw=1.6,ls=ls,c=COL[key],label=LABEL[key])
        b.plot(q['s'][sel]-gate[0],q['e'][sel],c=COL[key],ls=ls,lw=1.6)
        r=turnrow(key,j);relative=q['fine'][:,0]-float(r['exit_s']);select=(relative>=0)&(relative<=6)
        c.plot(relative[select],q['e'][select],c=COL[key],ls=ls,lw=1.7)
    a.set_aspect('equal',adjustable='box');a.margins(x=.04,y=.13);a.set(xlabel='X（m）',ylabel='Y（m）',title=f'第 {j} 次掉头 · 实际割台轨迹')
    a.legend(loc='upper center',bbox_to_anchor=(.5,-.07),fontsize=9);b.set(xlabel='距本次掉头入口的里程（m）',ylabel='有符号横偏（cm）',
                  title='长圆弧与完整掉头出口');c.set(xlim=(0,6),xlabel='各车驶出完整掉头后的时间（s）',ylabel='有符号横偏（cm）',title='出弯 6 秒内是否持续回到 ±5 cm')
    for ax in [a,b,c]:ax.grid(alpha=.16)
    fig.savefig(FIG/'困难长弧与六秒回带.png',dpi=185);plt.close(fig)
    (FIG/'示例选择.json').write_text(json.dumps({'road':g,'seed':seed,'turn':j,'selection':'First listed road and seed. Largest severe-condition long-arc RMS on that drive.'},indent=2)+'\n')


def across_turns():
    tt=records('逐弯成绩.csv');fig,(a,b)=plt.subplots(1,2,figsize=(10.9,4.0),layout='constrained');nums=np.arange(1,7)
    for mode,mark in [('base','o'),('mechanical','s'),('adverse','D')]:
        z=[[t for t in tt if t['arm']=='io' and t['mode']==mode and int(t['turns'])==6 and int(t['turn'])==j] for j in nums]
        assert all(len(t)==12 for t in z)
        a.plot(nums,[np.mean([float(t['long_rms_cm']) for t in u]) for u in z],marker=mark,c=COL[mode],lw=1.65,label=LABEL[mode])
        b.plot(nums,[sum(t['retained']=='True' for t in u) for u in z],marker=mark,c=COL[mode],lw=1.65)
    a.axhline(15,color='#78706a',ls='--',lw=1);a.set(xlabel='连续掉头序号',ylabel='长圆弧横向 RMS（cm）',title='每个长圆弧的平均精度')
    b.set(xlabel='连续掉头序号',ylabel='持续回带出口数 / 12',title='每个出口的持续回带次数',ylim=(-.3,12.8),yticks=[0,3,6,9,12])
    for ax in (a,b):ax.grid(axis='y',alpha=.2);ax.set_xticks(nums)
    a.legend(fontsize=9);fig.savefig(FIG/'逐弯精度与持续回带.png',dpi=185);plt.close(fig)


def response():
    chosen=json.loads((FIG/'示例选择.json').read_text());tag=f"r{chosen['road']}_6"
    folder=OUT/'runs'/tag/'adverse/io'/str(chosen['seed'])
    q=saved(folder/'run.mat',['t','measured','cmd','projection','policyLog','finalIO','fix'])
    y=q['measured'];t=q['t'];diff=(q['cmd'][:,1]-q['cmd'][:,0])/2
    z=np.column_stack((y[:,5],y[:,4],(y[:,7]-y[:,6])*.5))
    M=np.diag([.012,.012,.012,.004,.004,.035]);rhs=np.zeros((6,3));coef=np.zeros_like(rhs)
    predicted=np.empty((len(t)-1,3))
    for i in range(len(t)-1):
        phi=np.r_[z[i],diff[i],diff[i-1] if i else 0.,1.]
        predicted[i]=z[i]+coef.T@phi
        M=.989*M+np.outer(phi,phi);rhs=.989*rhs+np.outer(phi,z[i+1]-z[i])
        if (i+1)%10==0:coef=np.linalg.solve(M,rhs)
    error=float(np.max(abs(coef-q['finalIO'])));assert error<1e-8
    travel=road(tag)[1][chosen['turn']-1]
    t0,t1=np.interp([travel[0],travel[3]],q['projection'][:,0],t)
    mask=(t>=t0-4)&(t<=t1+6);rel=t-t0
    fig,axes=plt.subplots(3,1,figsize=(10.8,6.7),layout='constrained',gridspec_kw={'height_ratios':[1,1,.8]})
    for i,(side,col) in enumerate([('左','#287a83'),('右','#ae603b')]):
        axes[0].plot(rel[mask],q['cmd'][mask,i],ls='--',lw=1.1,color=col,label=side+'履带指令')
        axes[0].plot(rel[mask],y[mask,i+6],lw=1.5,color=col,label=side+'履带编码器')
    axes[0].set(ylabel='带速（m/s）',title=f"恶劣环境第 {chosen['turn']} 弯 · 两侧履带独立响应")
    axes[0].legend(ncol=4,fontsize=9)
    maskp=mask[1:]
    axes[1].plot(rel[1:][maskp],np.rad2deg(z[1:,0][maskp]),lw=1.5,color='#33434e',label='下一拍实测横摆角速度')
    axes[1].plot(rel[1:][maskp],np.rad2deg(predicted[:,0][maskp]),lw=1.25,ls='--',color='#b25536',label='提前一拍在线预测')
    axes[1].set(xlabel='相对本次掉头入口的时间（s）',ylabel='横摆角速度（°/s）');axes[1].legend(ncol=2,fontsize=9)
    err=np.rad2deg(predicted[:,0]-z[1:,0]);window=10
    axes[2].plot(t[window:],np.sqrt(np.convolve(err**2,np.ones(window)/window,mode='valid')),color='#326787',lw=1.2)
    axes[2].axvspan(t0,t1,color='#e2e7f0',zorder=0);axes[2].set(xlabel='整趟作业的模拟驾驶时间（s）',
        ylabel='预测 RMS（°/s）',title='逐拍横摆预测误差 · 近 10 拍 RMS，阴影为上方放大的掉头')
    for ax in axes:ax.grid(alpha=.16)
    fig.savefig(FIG/'双履带运动与在线预测.png',dpi=175);plt.close(fig)
    np.savetxt(OUT/'scores/示例横摆提前一拍预测.csv',np.column_stack((t[:-1],t[1:],predicted[:,0],z[1:,0],q['policyLog'][:-1,6])),delimiter=',',
               header='decision_s,reading_s,predicted_yaw_rad_s,measured_yaw_rad_s,model_version',comments='')
    (OUT/'example_prediction_check.json').write_text(json.dumps({'physical_transitions':len(predicted),'max_replayed_final_parameter_difference':error},indent=2)+'\n')


if __name__=='__main__':
    style();vehicle();example();across_turns();response()
