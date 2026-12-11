"""A bookmarked, one-page-per-scenario supplement using the full native trajectories."""
import argparse
from pathlib import Path
import os
import subprocess
import h5py
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
from pypdf import PdfReader, PdfWriter
from score_final import ARMS, MAIN, OUT, NAMES, inventory, load, series, table
from figures_final import style, PALETTE, LINE, PN, PH

SUITES={'paper':'论文主矩阵','predictor':'MPC 预测模型偏差','unified':'不同载荷与侧向力',
        'straight':'直线基准','rf':'不同起点','initial':'大初始误差','pulse':'分阶段侧向力',
        'hold12':'早期留出路径 I','hold48':'早期留出路径 II','mirror90':'左右镜像起步',
        'dense90':'独立 90° 路径','quarter120':'90° 弯的车辆失配','quarter36':'扩展 90° 弯',
        'omegaH':'双 Ω 留出 H 路径','omega48':'不同车况下的双 Ω','omegaC1':'双 Ω 基准',
        'omegaG':'双 Ω 独立 G 路径','omegaN':'双 Ω 独立 N 路径','mirror':'镜像侧向外力'}


def case_order(cases):
    seq=list(SUITES)
    def order(key):
        group=key.split('_')[0]
        return (seq.index(group) if group in SUITES else len(seq),group,list_order[key])
    list_order={k:j for j,k in enumerate(cases)}
    return sorted(cases,key=order)


def full_reference(h):
    pg=h['d/path']
    if 'samples' in pg:
        return tuple(pg['samples'][c][()].ravel() for c in ('X','Y'))
    sg=pg['segments']
    def field(name):
        value=sg[name][()].ravel()
        if h5py.check_dtype(ref=sg[name].dtype):
            return [float(h[v][()].item()) for v in value]
        return value
    xs,ys=[],[]
    for x,y,psi,dist,k in zip(*(field(n) for n in ('X0','Y0','psi0','length','kappa'))):
        s=np.linspace(0,dist,max(2,int(np.ceil(dist/.10))+1))
        if abs(k)<1e-12:
            xs.extend(x+s*np.cos(psi));ys.extend(y+s*np.sin(psi))
        else:
            xs.extend(x+(np.sin(psi+k*s)-np.sin(psi))/k)
            ys.extend(y-(np.cos(psi+k*s)-np.cos(psi))/k)
    return xs,ys


def run_note(run):
    if not run['known']:return '无可用轨迹'
    note='到达终点' if run['complete'] else '提前结束'
    if run['fallback']:note+='，回退 '+str(run['fallback'])+' 拍'
    if run['violations']:note+='，转向超限 '+str(run['violations'])+' 次'
    if run['faults']:note+='，故障 '+str(run['faults'])+' 拍'
    return note


def caption(c):
    tire=100*c['tire']/c['nom_tire']
    load_text=f'载荷 {c["payload"]:g} kg' if c['load_kind']=='constant' else '载荷 1200 kg 起递增'
    forces=[]
    if c['force_n']:forces.append(f'纵向力幅值 {c["force_n"]:g} N')
    if c['side_n']:forces.append(f'{c["onset_s"]:g} s 起侧向力 {c["side_n"]:+g} N')
    if c['load_kind']=='ramp_force':forces.append('叠加一正一负侧向力')
    if not forces:forces.append('无外加扰动力')
    return (f'初始横偏 {100*c["ey_m"]:+g} cm，航向差 {c["heading_deg"]:+g}°   ·   {load_text}   ·   '+
            f'轮胎刚度 {tire:.1f}%   ·   执行器 {c["wn"]:g} rad/s、阻尼比 {c["zeta"]:g}\n'+
            f'MPC 预测配置 K{c["controller_level"]}   ·   '+ '，'.join(forces))


def render_case(case, location, page, total):
    key=case['id']; root=location[0]/'runs'/key
    scored={arm:load(OUT/'scores'/key/(arm+'.json'))['data'] for arm in ARMS}
    fig=plt.figure(figsize=(8.27,9.25))
    fig.subplots_adjust(left=.105,right=.96,bottom=.094,top=.81,wspace=.31,hspace=.55)
    grid=fig.add_gridspec(3,2,height_ratios=(1.35,1,1))
    plane=fig.add_subplot(grid[0,0]);bars=fig.add_subplot(grid[0,1]);ey=fig.add_subplot(grid[1,:]);steer=fig.add_subplot(grid[2,:])
    fig.text(.105,.955,PN[case['path']]+f'   {case["speed_mps"]:g} m/s',fontsize=17,color='#203837')
    fig.text(.105,.916,key,fontsize=10,color='#394e4a')
    fig.text(.105,.865,caption(case),fontsize=8.7,linespacing=1.4)
    with h5py.File(root/'fixed/run.mat') as h:
        rx,ry=full_reference(h)
    plane.plot(rx,ry,color='#404749',lw=2.3,ls=':',zorder=1)
    sg=np.loadtxt(root/'fixed/segments.csv',delimiter=',',ndmin=2)
    for start,length,ka,kb in sg:
        if max(abs(ka),abs(kb))>1e-10:
            for axis in (ey,steer):axis.axvspan(start,start+length,color='#dbe0e0',alpha=.48,lw=0,zorder=-3)
    for j,arm in enumerate(ARMS):
        entry=scored[arm];val=[entry['phases'].get(ph,{}).get('cm',np.nan) for ph in MAIN]
        bars.bar(np.arange(4)+.24*(j-1),val,width=.23,color=PALETTE[arm],alpha=.88)
        if not entry['run']['known']:continue
        folder=root/arm;tr=series(folder);t=tr['t_s'];s=tr['s_truth_m']
        with h5py.File(folder/'run.mat') as h:
            truth=h['r/logs/truth/values'][()];tt=h['r/logs/truth/t'][()].ravel()
            yaw=np.interp(t,tt,np.unwrap(truth[2]))
            lever=h['r/refCfg/controlPointX'][()].item()-np.interp(t,tt,truth[39])
            xx=np.interp(t,tt,truth[0])+lever*np.cos(yaw);yy=np.interp(t,tt,truth[1])+lever*np.sin(yaw)
            wheel=np.rad2deg(np.interp(t,tt,truth[6]))
        plane.plot(xx,yy,color=PALETTE[arm],ls=LINE[arm],lw=1.10)
        ey.plot(s,100*tr['ey_truth_m'],color=PALETTE[arm],ls=LINE[arm],lw=1.12)
        steer.plot(s,np.rad2deg(tr['delta_cmd_rad']),color=PALETTE[arm],lw=1.02)
        steer.plot(s,wheel,color=PALETTE[arm],ls='--',lw=.85)
    for ax,ttl in [(plane,'(a) 割台地面轨迹'),(bars,'(b) 分阶段横向误差'),(ey,'(c) 沿程有符号横向误差'),(steer,'(d) 后轮转角命令与实际轮角')]:
        ax.set_title(ttl,loc='left',fontsize=10,pad=5)
        ax.grid(axis='y',color='#d8ddde',lw=.45);ax.tick_params(labelsize=8)
    plane.set_aspect('equal',adjustable='datalim');plane.set_xlabel('地面 X（m）');plane.set_ylabel('地面 Y（m）')
    bars.set_xticks(range(4),['上线','稳定直线','转弯','出弯 6 s'],fontsize=8);bars.set_ylabel('横向 RMS（cm）')
    bars.set_ylim(bottom=0)
    for ax in (ey,steer):ax.set_xlim(0,sg[-1,0]+sg[-1,1]);ax.set_xlabel('沿参考路径的里程（m）')
    ey.axhline(0,color='#555',lw=.55);ey.set_ylabel('横向误差（cm）');steer.set_ylabel('角度（°）')
    hs=[Line2D([],[],color='#404749',ls=':',lw=1.8,label='参考路径')]
    hs += [Line2D([],[],color=PALETTE[a],ls=LINE[a],lw=1.7,label=NAMES[a]) for a in ARMS]
    fig.legend(handles=hs,loc='upper right',bbox_to_anchor=(.961,.979),ncol=4,handlelength=1.7,columnspacing=1,fontsize=7.5,frameon=False)
    steer.legend(handles=[Line2D([],[],color='#363d3c',ls='-',label='命令'),Line2D([],[],color='#363d3c',ls='--',label='实际')],
                 ncol=2,fontsize=7.4,loc='upper right',frameon=False)
    fig.text(.105,.042,'    '.join(NAMES[a]+'  '+run_note(scored[a]['run']) for a in ARMS),fontsize=8.4)
    fig.text(.105,.023,'灰色为几何转弯。每根柱使用该控制器完整经过该阶段的数据，缺少完整记录时留空。',fontsize=7.5,color='#596766')
    fig.text(.963,.023,f'{page} / {total}',ha='right',fontsize=7.5)
    return fig


def build(sample):
    style();cases,members,loc=inventory();keys=case_order(cases)
    temporary=Path(os.environ.get('FINAL_MATRIX_TEMP','/private/tmp/final-three-20261201'))
    temp=temporary/('atlas-sample' if sample else 'atlas');temp.mkdir(parents=True,exist_ok=True)
    if sample:
        keys=[members['paper']['K0_p1v1'],members['unified']['empty_p1v0.8'],members['omegaH']['H01v1_B_aligned']]
    intermediate=temp/'科学图.pdf'
    with PdfPages(intermediate,metadata={'Title':'定版三控制器逐场对照图','Subject':'同一工况的割台轨迹、横偏、转向与分阶段精度'}) as pdf:
        for j,key in enumerate(keys,1):
            fig=render_case(cases[key],loc[key],j,len(keys));pdf.savefig(fig);plt.close(fig)
            if j%100==0:print('Rendered',j,'individual scenarios.',flush=True)
    output=temp/'逐场对照图.pdf'
    writer=PdfWriter(clone_from=str(intermediate));parents={};index=[]
    for j,key in enumerate(keys):
        group=key.split('_')[0];name=SUITES.get(group,group)
        if group not in parents:parents[group]=writer.add_outline_item(name,j)
        writer.add_outline_item(key,j,parent=parents[group])
        index.append(dict(页码=j+1,工况编号=key,试验组=name,路径=PN[cases[key]['path']],目标车速_mps=cases[key]['speed_mps']))
    with output.open('wb') as f:writer.write(f)
    checked=PdfReader(str(output));assert len(checked.pages)==len(keys)
    assert sum(len(x) for x in checked.outline if isinstance(x,list))==len(keys)
    if not sample:
        from finalize_matrix import atomic_copy,make_montage
        from launch_final import write
        representatives={0,len(keys)-1}
        seen=set()
        for j,key in enumerate(keys):
            group=key.split('_')[0]
            if group not in seen:representatives.add(j);seen.add(group)
            for arm in ARMS:
                q=load(OUT/'scores'/key/(arm+'.json'))['data']['run']
                if not q['complete'] and ('early',arm,q['termination']) not in seen:
                    representatives.add(j);seen.add(('early',arm,q['termination']))
        thumbs=temp/'rendered';thumbs.mkdir(exist_ok=True)
        for j in sorted(representatives):
            page=checked.pages[j]
            assert keys[j] in ''.join(page.extract_text().split()) and len(page.get_contents().get_data())>100
            subprocess.run(['pdftoppm','-f',str(j+1),'-l',str(j+1),'-singlefile','-png','-scale-to','840',
                            str(output),str(thumbs/f'case-{j+1:03d}')],check=True)
        make_montage(sorted(thumbs.glob('case-*.png')),thumbs,'pages',3,3)
        atomic_copy(output,OUT/'逐场对照图.pdf');table(OUT/'逐场图页码.csv',index)
        write(OUT/'atlas_verification.json',dict(pages=len(keys),scenario_bookmarks=len(keys),
              rendered_representative_pages=[j+1 for j in sorted(representatives)]))
    print('Indexed',len(keys),'individual trajectory pages.',flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--sample',action='store_true')
    build(parser.parse_args().sample)
