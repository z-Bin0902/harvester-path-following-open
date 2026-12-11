"""Plot header position and signed lateral error on a common spatial reference."""
import argparse
from pathlib import Path

import h5py
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
import numpy as np
from analyze import ARMS, LABELS, OUT, bounds, crossing, read, recovery

COL={"fixed":"#9a652b","mhe":"#595d66","frozen":"#23729c","probe":"#965b92","online":"#007c51"}
STYLE={"fixed":(0,(7,3)),"mhe":(0,(6,2,1,2)),"frozen":"-","probe":(0,(1.3,1.8)),"online":(0,(5,1.5))}
NAME={"compound_omega":"连续双 Ω","turn_left":"左转 90°","turn_right":"右转 90°","s_bend":"S 弯"}
FIG=OUT/"figures"

def init():
    path="/System/Library/Fonts/Supplemental/Arial Unicode.ttf"
    font_manager.fontManager.addfont(path)
    plt.rcParams.update({"font.family":font_manager.FontProperties(fname=path).get_name(),
        "font.size":10.5,"axes.unicode_minus":False,"axes.spines.top":False,"axes.spines.right":False,
        "axes.edgecolor":"#9aa3a7","xtick.color":"#39474f","ytick.color":"#39474f","axes.axisbelow":True,
        "axes.labelcolor":"#26333a","pdf.fonttype":42})
    FIG.mkdir(exist_ok=True)
def style(a):
    k=a.split("_")[-1];return dict(color=COL[k],ls=STYLE[k],lw=1.65 if k=="online" else 1.2)
def draw(ax,a,x,y):ax.plot(x,y,**style(a))
def legend(fig,arms,xy=False):
    forms={"frozen":"PPO15 冻结","probe":"冻结＋探索","online":"作业内更新＋探索"}
    handles=[Line2D([],[],**style(a),label=forms[a.split("_")[-1]] if "_" in a else LABELS[a]) for a in arms]
    if xy:handles.insert(0,Line2D([],[],color="#22252a",lw=1,ls=(0,(3,2)),label="参考路径"))
    handles.append(Line2D([],[],color="#30363a",marker="x",ls="",label="提前终止"))
    fig.legend(handles=handles,loc="upper center",bbox_to_anchor=(.51,.927),ncol=len(handles),frameon=False,
               handlelength=2.25,columnspacing=1.65,fontsize=10)
def frame(ax):
    ax.grid(color="#e2e7e9",lw=.6);ax.tick_params(labelsize=9)
def sources(c):
    sg=None;ref=None;tracks={};statuses={}
    for arm in ARMS:
        p=OUT/"runs"/c["id"]/arm;statuses[arm]=read(p/"result.json")
        if statuses[arm]["known"]:
            tracks[arm]=np.genfromtxt(p/"tracking.csv",names=True,delimiter=",",ndmin=1)
        if sg is None and (p/"segments.csv").exists():sg=np.loadtxt(p/"segments.csv",delimiter=",",ndmin=2)
        if ref is None and arm in tracks:
            with h5py.File(p/"run.mat") as f:
                if "r/path/samples" in f:
                    ref=[f["r/path/samples/"+key][()].ravel() for key in ("s","X","Y")]
                else:
                    node=f["r/path/segments"]; samples=[]
                    for i,row in enumerate(sg):
                        s0,L,k,_=row
                        x0,y0,psi=[f[node[n][0,i]][()].item() for n in ("X0","Y0","psi0")]
                        h=np.linspace(0,L,max(2,int(np.ceil(L/.05))+1))
                        if abs(k)<1e-12:x=x0+h*np.cos(psi);y=y0+h*np.sin(psi)
                        else:
                            x=x0+(np.sin(psi+k*h)-np.sin(psi))/k
                            y=y0-(np.cos(psi+k*h)-np.cos(psi))/k
                        start=0 if i==0 else 1
                        samples.append(np.array([s0+h,x,y])[:,start:])
                    ref=np.column_stack(samples)
    return sg,ref,tracks,statuses
def save(fig,name,pdf=False):
    fig.savefig(FIG/(name+".png"),dpi=180,facecolor="white")
    if pdf:fig.savefig(FIG/(name+".pdf"),facecolor="white")
    plt.close(fig)
def overview(c):
    sg,ref,tracks,status=sources(c);station,x,y=ref
    fig,axs=plt.subplots(2,2,figsize=(12.1,7.8),gridspec_kw={"width_ratios":[1,1.35]})
    fig.subplots_adjust(left=.072,right=.982,top=.82,bottom=.12,hspace=.57,wspace=.22)
    cond="联合失配" if c["condition"]=="gap" else "匹配基准"
    fig.suptitle(f'{c["route"]}　{NAME[c["path"]]}　{cond}　{c["speed_mps"]:g} m/s',y=.98,fontsize=17,weight="bold")
    legend(fig,["fixed","mhe","rl_frozen","rl_probe","rl_online"],True)
    errors=[]
    for row,(fam,title) in enumerate([("rl","独立 RL"),("fusion","MHE-MPC 与 RL 融合")]):
        axy,ae=axs[row];axy.plot(x,y,color="#282d30",lw=1.1,ls=(0,(3,2)),zorder=8)
        ae.axhspan(-5,5,color="#d9eee1",lw=0);ae.axhline(0,color="#8a959a",lw=.55)
        if len(sg)==17:
            for idx in (4,12):ae.axvspan(sg[idx,0],sg[idx,:2].sum(),color="#f6ead0",lw=0,zorder=-2)
        for _,end in bounds(sg):ae.axvline(end,color="#788b92",lw=.8,ls=":")
        missing=[]
        for arm in ["fixed","mhe",fam+"_frozen",fam+"_probe",fam+"_online"]:
            if arm not in tracks:missing.append(LABELS[arm]);continue
            v=tracks[arm]; draw(axy,arm,v["header_x_m"],v["header_y_m"]);draw(ae,arm,v["truth_station_m"],v["signed_error_cm"])
            errors.append(v["signed_error_cm"])
            if not status[arm]["complete"]:
                st=style(arm);axy.plot(v["header_x_m"][-1],v["header_y_m"][-1],marker="x",color=st["color"],ms=6)
                ae.plot(v["truth_station_m"][-1],v["signed_error_cm"][-1],marker="x",color=st["color"],ms=6)
        if missing:ae.text(.99,.965,"无原生轨迹　"+" / ".join(missing),transform=ae.transAxes,ha="right",va="top",fontsize=8)
        for ax in (axy,ae):frame(ax)
        axy.set_aspect("equal",adjustable="box");axy.set_xlabel("X（m）");axy.set_ylabel("Y（m）");axy.margins(.07,.14)
        axy.set_title(title+"　割台实际轨迹",fontsize=12,loc="left");ae.set_title("沿相同路径的有符号横向误差",fontsize=12,loc="left")
        ae.set_xlabel("参考里程（m）");ae.set_ylabel("横向误差（cm）");ae.set_xlim(c["s0"],station[-1])
    if errors:
        v=np.concatenate(errors);lo,hi=min(-7.,float(np.min(v))),max(7.,float(np.max(v)))
        for ax in axs[:,1]:ax.set_ylim(lo-.08*(hi-lo),hi+.08*(hi-lo))
    key="双 Ω 路径：入长弧前 2 s 给 RL 80%，完整掉头后 MHE-MPC 独控 6 s。浅黄为长圆弧。" if len(sg)==17 else "本路径的融合控制每拍按最近三拍跟踪误差分配转向权。"
    fig.text(.07,.036,key+" 绿带为 ±5 cm，竖虚线为完整出弯。",fontsize=9,color="#46565d")
    save(fig,c["id"]+"_tracks")
def turn_plot(c):
    sg,ref,tracks,status=sources(c);station,x,y=ref
    fig,axs=plt.subplots(2,3,figsize=(13.6,7),gridspec_kw={"width_ratios":[1,1.18,.96]})
    fig.subplots_adjust(left=.056,right=.987,top=.81,bottom=.12,hspace=.52,wspace=.27)
    fig.suptitle(c["route"]+"　联合失配下的融合转向　两次连续掉头",y=.982,fontsize=17,weight="bold")
    legend(fig,["fusion_frozen","fusion_probe","fusion_online"],True)
    for j,(start,end) in enumerate(bounds(sg)):
        axy,ae,az=axs[j];mask=(station>=start-3)&(station<=end+12)
        axy.plot(x[mask],y[mask],color="#292d32",lw=1,ls=(0,(3,2)),zorder=8)
        for axis in (ae,az):axis.axhspan(-5,5,color="#d9eee1",lw=0);axis.axhline(0,color="#667980",lw=.5)
        arc=sg[4+8*j,0];arc_end=sg[5+8*j,0];ae.axvspan(arc-start,arc_end-start,color="#f7ead3",lw=0)
        ae.axvline(end-start,color="#768087",lw=.85,ls=":")
        for boundary,marker in ((arc,"^"),(arc_end,"o"),(end,"s")):
            axy.plot(np.interp(boundary,station,x),np.interp(boundary,station,y),marker=marker,ms=4,mfc="white",mec="#36464c")
        entered=False; observed_exit=False
        for arm in ("fusion_frozen","fusion_probe","fusion_online"):
            if arm not in tracks:continue
            v=tracks[arm];s=v["truth_station_m"];t=v["time_s"];e=v["signed_error_cm"]
            start_t=crossing(t,s,start-3);exit_t=crossing(t,s,end)
            if start_t is None:continue
            entered=True
            close=t[-1] if exit_t is None else min(exit_t+6,t[-1]);m=(t>=start_t)&(t<=close)
            draw(axy,arm,v["header_x_m"][m],v["header_y_m"][m]);draw(ae,arm,s[m]-start,e[m])
            if not status[arm]["complete"] and close==t[-1]:
                ae.plot(s[-1]-start,e[-1],"x",color=style(arm)["color"],ms=7)
            if exit_t is None:continue
            observed_exit=True
            offset=np.r_[0.,t[(t>exit_t)&(t<close)]-exit_t,close-exit_t]
            draw(az,arm,offset,np.interp(exit_t+offset,t,e));ok,delay=recovery(t,e,exit_t)
            if ok:az.plot(delay,np.interp(exit_t+delay,t,e),marker="o",ms=4,mec=style(arm)["color"],mfc="white")
        if not entered:ae.text(.5,.48,"三个版本均在到达本弯前终止",ha="center",transform=ae.transAxes,fontsize=9)
        if not observed_exit:az.text(.5,.48,"三个版本均未到达本弯出口",ha="center",transform=az.transAxes,fontsize=9)
        for ax in (axy,ae,az):frame(ax)
        axy.set_aspect("equal",adjustable="box");axy.set_xlabel("X（m）");axy.set_ylabel("Y（m）")
        axy.set_title(["第一次掉头","第二次掉头"][j]+"　割台轨迹",loc="left",fontsize=12)
        ae.set_title("弯内与出口的有符号误差",loc="left",fontsize=12);ae.set_ylabel("横向误差（cm）")
        ae.set_xlabel("距本弯起点的里程（m）");ae.set_xlim(-3,end-start+12)
        az.set_title("完整出弯后 6 s",loc="left",fontsize=12);az.set_xlabel("出弯后时间（s）")
        az.set_ylabel("横向误差（cm）");az.set_xlim(0,6)
    fig.text(.056,.051,"三条曲线均提前 2 s 给 RL 80% 转向权，离开长圆弧恢复三拍加权，完整掉头后由 MHE-MPC 独控 6 s。",fontsize=9)
    fig.text(.056,.022,"△ 长圆弧入口　○ 长圆弧末端　□ 完整掉头结束　　　浅黄为长圆弧，绿带为 ±5 cm。最右图的空心点标记持续回带时刻。",fontsize=9)
    save(fig,c["id"]+"_turns",c["route"]=="R1_O")
def paper_comparison(scenes):
    arms=("mhe","rl_online","fusion_frozen","fusion_online")
    colors=("#65717b","#b25d22","#346f9b","#007a4c")
    styles=((0,(4,2,1,2)),(0,(5,2)),"-",(0,(2,1.3)))
    fig,ax=plt.subplots(2,2,figsize=(9.5,5.55),gridspec_kw={"width_ratios":[1,1.22]})
    fig.subplots_adjust(left=.074,right=.99,top=.86,bottom=.13,wspace=.25,hspace=.46)
    handles=[Line2D([],[],color="#282d30",ls=":",lw=1.15,label="参考路径")]
    handles.extend(Line2D([],[],color=c,ls=l,lw=1.6,label=LABELS[a]) for a,c,l in zip(arms,colors,styles))
    fig.legend(handles=handles,loc="upper center",ncol=5,frameon=False,fontsize=9.5,columnspacing=1.25)
    for j,c in enumerate(scenes):
        sg,ref,tracks,status=sources(c);station,x,y=ref
        xy,err=ax[j];xy.plot(x,y,color="#282d30",ls=":",lw=1,zorder=7)
        err.axhspan(-5,5,color="#d9eee1",lw=0)
        for k in (4,12):err.axvspan(sg[k,0],sg[k,:2].sum(),color="#f6ead0",lw=0,zorder=-2)
        for k,(arm,col,ls) in enumerate(zip(arms,colors,styles)):
            if arm not in tracks:continue
            d=tracks[arm]
            for axis,xkey,ykey in [(xy,"header_x_m","header_y_m"),(err,"truth_station_m","signed_error_cm")]:
                xx,yy=d[xkey],d[ykey]
                axis.plot(xx,yy,color=col,ls=ls,lw=1.3)
                if not status[arm]["complete"]:axis.plot(xx[-1],yy[-1],marker="x",color=col,ms=6,mew=1.2)
        for axis in (xy,err):frame(axis)
        xy.set_aspect("equal",adjustable="box");xy.set_xlabel("X（m）");xy.set_ylabel("Y（m）")
        xy.set_title(["(a) 第一轮双 Ω　割台轨迹","(c) 第三轮双 Ω　割台轨迹"][j],loc="left",fontsize=11)
        err.set_title(["(b) 第一轮　沿程横偏","(d) 第三轮　沿程横偏"][j],loc="left",fontsize=11)
        err.set_xlabel("参考里程（m）");err.set_ylabel("横向误差（cm）");err.set_xlim(0,station[-1])
    fig.text(.075,.025,"叉号为提前终止处。浅黄为中间长圆弧，绿带为 ±5 cm。冻结与在线融合使用相同的弯前交接和出弯独控规则。",fontsize=8.5)
    save(fig,"联合失配双Ω",True)
def main():
    init();p=read(OUT/"protocol.json")
    for c in p["scenes"]:
        overview(c)
        if c["path"]=="compound_omega" and c["condition"]=="gap":turn_plot(c)
    paper_comparison([c for c in p["scenes"] if c["condition"]=="gap" and c["path"]=="compound_omega"])
if __name__=="__main__":main()
