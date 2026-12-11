"""Publish the new numerical results only after every registered native run is accounted for."""
import argparse
import csv
import json
import os
import re
import shutil
import subprocess
import sys
import time
import zipfile
from pathlib import Path
from xml.etree import ElementTree as ET

from PIL import Image, ImageDraw
from pypdf import PdfReader
from launch_final import CODE, ROOT, OUT, hashfile, write
from score_final import DEST, PAPER, SOURCES, table

TASK_TMP = Path(os.environ.get('FINAL_MATRIX_TEMP','/private/tmp/final-three-20261201'))
BUILD = TASK_TMP/'paper'
BOOKDIR = TASK_TMP/'workbook'
RUNTIME = Path(sys.executable).absolute().parents[2]
ORIGINAL = {'tex':'9b45817ec45359bbefd0dd9110642b5b9e78f42fb75436eef0f0a3dd0bea9494',
            'pdf':'65e7af77e28913e3dda92c3f963cf413fcdf8e178aa45d1caacaa6d775a9ee83'}


def json_read(path):
    return json.loads(path.read_text())


def compile_at(folder, entry):
    folder.mkdir(exist_ok=True, parents=True)
    for target in PAPER.iterdir():
        if target.is_dir() or target.suffix=='.cls':
            link=folder/target.name
            if not link.exists():link.symlink_to(target)
    main=folder/'主论文.tex'
    shutil.copyfile(entry,main)
    with (folder/'compile.txt').open('w') as log:
        subprocess.run(['tectonic','--only-cached','--keep-intermediates','--keep-logs',main.name],
                       cwd=folder,stdout=log,stderr=subprocess.STDOUT,check=True)
    return folder/'主论文.pdf'


def render_paper():
    pdf=compile_at(BUILD,DEST/'主稿入口.new')
    aux=(BUILD/'主论文.aux').read_text()
    log=(BUILD/'主论文.log').read_text(errors='replace')
    assert not re.search(r'There were undefined (references|citations)|Missing character:|Label .+ multiply defined',log)
    entries=re.findall(r'\\newlabel\{(fig:ft-[^}]+)\}\{\{([^}]+)\}\{(\d+)\}',aux)
    assert len(entries)==38 and len({x[0] for x in entries})==38
    labels={k:(v,int(pg)) for k,v,pg in entries}
    actual_fig=sorted(int(num) for _,num,_ in re.findall(r'\\newlabel\{(fig:[^}]+)\}\{\{(\d+)\}\{(\d+)\}',aux))
    pages=len(PdfReader(str(pdf)).pages)
    vector_dir=DEST/'图件'; charts=sorted(vector_dir.glob('*.pdf'))
    assert {x.stem for x in charts}=={e[0].removeprefix('fig:ft-') for e in entries}
    renders=BUILD/'pages';renders.mkdir(exist_ok=True)
    for image in renders.glob('page-*.png'):
        if int(image.stem.split('-')[-1])>pages:
            image.unlink()
    subprocess.run(['pdftoppm','-png','-scale-to','1000',str(pdf),str(renders/'page')],check=True)
    page_png=sorted(renders.glob('page-*.png'),key=lambda p:int(p.stem.split('-')[-1]))
    assert len(page_png)==pages
    make_montage(page_png,renders,'pages',3,3)
    make_montage(sorted((OUT/'figures').glob('*.png')),renders,'figures',2,3)
    poppler=RUNTIME/'native/poppler/poppler'
    env=dict(os.environ,DYLD_FALLBACK_LIBRARY_PATH=str(poppler/'lib'))
    subprocess.run([str(poppler/'bin/pdftotext'),'-layout',str(pdf),str(BUILD/'提取正文.txt')],env=env,check=True)
    extracted=(BUILD/'提取正文.txt').read_text().split('\f')[:pages]
    assert len(extracted)==pages and all(t.strip() for t in extracted)
    assert '??' not in ''.join(extracted)
    with (OUT/'figure_index.csv').open(encoding='utf-8-sig') as f:figs=list(csv.DictReader(f))
    chapter=(DEST/'独立控制器复验.tex').read_text()
    ordered=[]
    for row in figs:
        key='fig:ft-'+row['file']
        number,page=labels[key]
        assert chapter.count('\\ref{'+key+'}')==1 and chapter.count('\\label{'+key+'}')==1
        text=''.join(extracted[page-1].split())
        assert re.search(r'图'+re.escape(number)+r'(?!\d)',text),(row['file'],number,page,text[:400])
        ordered.append(dict(正文图号=int(number),正文页码=page,图题=row['title'],
                            文件=row['file'],使用工况=row['source']))
    table(DEST/'插图页码与数据.csv',sorted(ordered,key=lambda r:r['正文图号']))
    front=''.join(''.join(extracted[:2]).split())
    assert '708' in front and '2124' in front
    readme=(OUT/'图件索引.md').read_text()
    if '插图页码与数据.csv' not in readme:
        (OUT/'图件索引.md').write_text(readme+'\n[主稿图号、所在页和数据来源](../../../论文/定版三控制器_20261201/插图页码与数据.csv)\n')
    summary=dict(pages=pages,total_figures=max(actual_fig),new_figures=len(ordered),
                 pages_with_new=sorted(set(r['正文页码'] for r in ordered)),
                 pdf_sha256=hashfile(pdf),source_sha256=hashfile(BUILD/'主论文.tex'),
                 stage=str(BUILD),all_pages_rendered=True,figure_references_resolved=True)
    write(BUILD/'layout.json',summary)
    return summary


def make_montage(images, dest, name, cols, rows):
    for start in range(0,len(images),cols*rows):
        w,h=(335,445) if name=='pages' else (530,347)
        board=Image.new('RGB',(cols*w,rows*h),'#e0e5e7');pen=ImageDraw.Draw(board)
        for j,p in enumerate(images[start:start+rows*cols]):
            with Image.open(p) as src:
                tile=src.convert('RGB');tile.thumbnail((w-12,h-23))
            left=(j%cols)*w+max(3,(w-tile.width)//2);top=(j//cols)*h+4
            board.paste(tile,(left,top));pen.text((j%cols*w+7,(j//cols+1)*h-16),p.stem,fill='#1d272a')
        board.save(dest/(name+'-'+str(start//(rows*cols)+1)+'.jpg'),quality=87)


def workbook():
    BOOKDIR.mkdir(exist_ok=True,parents=True)
    link=BOOKDIR/'node_modules'
    if not link.exists():link.symlink_to(RUNTIME/'node/node_modules')
    shutil.copy2(CODE/'workbook_final.mjs',BOOKDIR/'workbook_final.mjs')
    inp=BOOKDIR/'all-data.json';dest=OUT/'三控制器逐场对照.xlsx'
    subprocess.run([sys.executable,str(CODE/'workbook_final.py'),str(inp)],check=True)
    intermediate=BOOKDIR/'全工况.xlsx'
    subprocess.run([str(RUNTIME/'node/bin/node'),str(BOOKDIR/'workbook_final.mjs'),str(inp),
                    str(intermediate),str(BOOKDIR/'full-preview')],check=True)
    with zipfile.ZipFile(intermediate) as z:
        assert z.testzip() is None
        ns={'x':'http://schemas.openxmlformats.org/spreadsheetml/2006/main'}
        data=json_read(inp)
        for k,count in [(2,len(data['phases'])),(3,len(data['runs']))]:
            xml=ET.fromstring(z.read(f'xl/worksheets/sheet{k}.xml'))
            assert len(xml.findall('x:sheetData/x:row',ns))==count+1
            assert not xml.findall('.//x:c[@t="e"]',ns)
        summary_xml=ET.fromstring(z.read('xl/worksheets/sheet1.xml'))
        for i,item in enumerate(data['summary'],7):
            for col,value in zip('DEFG',item[2:]):
                cell=summary_xml.find('.//x:c[@r="'+col+str(i)+'"]',ns)
                assert cell.find('x:f',ns) is not None
                if value is not None:assert abs(float(cell.findtext('x:v',namespaces=ns))-value)<1e-7
        for i,item in enumerate(data['pairs'],31):
            for col,value in zip('CDEFG',item[2:]):
                cell=summary_xml.find('.//x:c[@r="'+col+str(i)+'"]',ns)
                assert cell.find('x:f',ns) is not None and abs(float(cell.findtext('x:v',namespaces=ns))-value)<1e-7
    atomic_copy(intermediate,dest)


def atomic_copy(source,target):
    if target.exists() and hashfile(source)==hashfile(target):return
    tmp=target.with_name(target.name+'.updating')
    shutil.copyfile(source,tmp);tmp.replace(target)


def wait_and_prepare():
    while not all((o/'done.json').exists() for o in SOURCES) or not (OUT/'audit.json').exists():
        time.sleep(45)
    for o in SOURCES:
        owner=o.parent if json_read(o/'protocol.json').get('workers_shared_with_parent') else o
        pool=Path(json_read(owner/'workers/current.json')['folders'][0]).parent
        while not (pool/'end.json').exists():time.sleep(1)
        assert all(n==0 for n in json_read(pool/'end.json')['codes'])
    for name in ['verify_native_final.py','figures_final.py','publish_final.py']:
        print('Preparing',name,flush=True)
        subprocess.run([sys.executable,str(CODE/name)],check=True)
    workbook()
    print(render_paper(),flush=True)


def publish():
    info=json_read(BUILD/'layout.json')
    assert json_read(OUT/'audit.json')['unique_cases']==json_read(OUT/'atlas_verification.json')['pages']
    assert (OUT/'三控制器逐场对照.xlsx').is_file()
    assert hashfile(BUILD/'主论文.pdf')==info['pdf_sha256']
    assert hashfile(BUILD/'主论文.tex')==info['source_sha256']
    old=PAPER/'投稿插图_20261124'
    receipt=OUT/'paper_verification.json'
    previous=json_read(receipt) if receipt.exists() else {}
    for ext,oldhash in ORIGINAL.items():
        original=PAPER/('主论文.'+ext)
        archive=old/('主论文_20261124.'+ext)
        if not archive.exists():
            assert hashfile(original)==oldhash,original
            shutil.copyfile(original,archive)
        assert hashfile(archive)==oldhash
        last=previous.get('source_sha256' if ext=='tex' else 'pdf_sha256')
        assert hashfile(original) in (oldhash,hashfile(BUILD/original.name),last),original
    for ext in ['tex','pdf']:
        target=PAPER/('主论文.'+ext)
        atomic_copy(BUILD/target.name,target)
    update_navigation(info)
    candidate=DEST/'主稿入口.new'
    if candidate.exists() and hashfile(candidate)==info['source_sha256']:candidate.unlink()
    write(OUT/'paper_verification.json',{k:v for k,v in info.items() if k!='stage'})
    print('Published checked manuscript and retained November source and PDF.',flush=True)


def update_navigation(info):
    audit=json_read(OUT/'audit.json')
    with (OUT/'completion.csv').open(encoding='utf-8-sig') as f:
        totals={r['arm']:r for r in csv.DictReader(f) if r['group']=='all'}
    n=audit['unique_cases']
    joined='、'.join(totals[a]['complete'] for a in ('fixed','mhe','rl'))
    name=OUT.name
    paper_readme=PAPER/'README.md'
    old=paper_readme.read_text()
    label='## 当前主稿（2026-12-01，三个定版控制器的全场景复验）'
    if label not in old:
        start=old.index('## 当前主稿');end=old.index('## 前次修订',start)
        prior=old[start:end].replace('## 当前主稿','## 前次主稿',1)
        prior=prior.replace('[主论文 PDF](主论文.pdf)','[11 月 24 日主论文 PDF](投稿插图_20261124/主论文_20261124.pdf)',1)
        prior=prior.replace('[主稿 TeX](主论文.tex)','[11 月 24 日主稿 TeX](投稿插图_20261124/主论文_20261124.tex)',1)
        new_section=(label+'\n\n'
            +f'[主论文 PDF](主论文.pdf) 共 {info["pages"]} 页。第 VI 至 IX 节使用 {n} 个工况、{audit["runs"]:,} 次新闭环运行。'
            +f'独立控制器相关的 {info["new_figures"]} 张图放在文中首次讨论处。其中 36 张对应本次闭环复验，2 张对应 11 月 30 日的训练和选模记录。'
            +'第 V 节使用 10 月融合策略和该实验的原始记录。\n\n'
            +'| 正文位置 | 内容 |\n|---|---|\n'
            +'| 摘要、第 III、VI 节 | 分开说明 10 月融合策略与定版十三点预瞄 PPO，给出执行器参数、共同约束和分段方法。 |\n'
            +'| 第 VII 节 | 48 个主工况的跟踪轨迹、初始偏差、车辆变化和 MPC 预测模型偏差。 |\n'
            +'| 第 VIII 节 | 参数匹配的双 Ω，分别讨论四次换向、中间长圆弧、完整掉头、出弯及侧向外力。 |\n'
            +'| 第 IX、X 节 | 完成率、回退、求解耗时、MHE 参数估计和结论。 |\n\n'
            +f'[可编辑主稿](主论文.tex) · [正文图号与实际页码](定版三控制器_20261201/插图页码与数据.csv) · [复验结果](../fresh_path_following/results/{name}/结果报告.md) · [逐场对照表](../fresh_path_following/results/{name}/三控制器逐场对照.xlsx)\n\n')
        remainder=old[end:].replace('## 研究定位与当前证据','## 研究定位与 10 月融合证据')
        remainder=remainder.replace('## 版式、复核与后续边界','## 10 月理论修订稿的版式与复核')
        remainder=remainder.replace('既有主矩阵仍为两类条件','10 月融合矩阵为两类条件')
        remainder=remainder.replace('本次修稿新增车辆轨迹、训练和 Critic 更新均为0。','10 月该次理论修稿新增车辆轨迹、训练和 Critic 更新均为0。')
        remainder=remainder.replace('11 月的独立策略为 M-s04。','11 月 24 日稿的独立策略为 M-s04，12 月独立对照采用十三点预瞄的 PPO 第 15 轮策略。')
        remainder=remainder.replace('已分别报告 10 月原 Actor 的融合证据和 11 月独立控制器的对照。','当前正文分别报告 10 月原 Actor 的融合证据和 12 月三个定版控制器的全场景复验。')
        paper_readme.write_text(old[:start]+new_section+prior+remainder)
    proj=ROOT/'docs/PROJECT_OVERVIEW.md'
    notes=proj.read_text()
    sentence='11 月 24 日主稿的独立 RL 图表引用 M-s04，融合图表引用 10 月实验的 Actor。定版 PPO 的双 Ω 对照单列于其测试报告。'
    if sentence in notes:
        proj.write_text(notes.replace(sentence,f'12 月主稿以 {n} 个工况重新比较定版三控制器，按上线、稳定直线、转弯与出弯汇报。融合图表仍对应 10 月 Actor。[全场景复验](../results/{name}/结果报告.md)'))
    root_nav=ROOT/'README.md'
    nav=root_nav.read_text()
    anchor='| 各版本的工况对照 | '
    if name not in nav and anchor in nav:
        root_nav.write_text(nav.replace(anchor,anchor+f'[定版三控制器全场景复验](results/{name}/结果报告.md) · ',1))
    release=ROOT/'docs/RL_FINAL_ADOPTED_RESULT.md'
    pending=release.read_text()
    if name not in pending:
        release.write_text(pending.rstrip()+f'\n\n## 定版后的全场景复验\n\n以本页权重新跑 {n} 个工况，与 Fixed-MPC 及 MHE-MPC 同场。各阶段共同样本、退出原因和逐拍权重核对见[复验结果](../results/{name}/结果报告.md)及[更新后的主稿](../../论文/主论文.pdf)。\n')
    status=ROOT/'docs/CURRENT_STATUS.md'
    doc=status.read_text()
    if 'id="final-replay-20261201"' not in doc:
        report=(f'\n\n<a id="final-replay-20261201"></a>\n\n## 2026-12-01 定版三控制器全场景复验\n\n'
                +f'共 {n} 个去重工况、{audit["runs"]:,} 次新运行。Fixed-MPC、MHE-MPC、RL 分别有 {joined} 条到达终点。'
                +'独立 RL 为十三点预瞄的 PPO 第 15 轮权重。两套 MPC 按冻结的目标车速配置工作。'
                +f'全场景精度与故障使用各自明确的分母。主稿重新绘制 {info["new_figures"]} 张独立控制器图，其中两张展示定版权重的训练与选模过程。10 月融合记录按当时版本独立引用。'
                +f'[逐场报告](../results/{name}/结果报告.md) · [试验清单](../results/{name}/scenario_index.csv) · [主论文](../../论文/主论文.pdf)\n')
        status.write_text(doc.rstrip()+report)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('action',choices=['old-compile','prepare','render','book','publish','publish-when-ready'])
    action=p.parse_args().action
    if action=='old-compile':print(compile_at(TASK_TMP/'old-paper',PAPER/'主论文.tex'))
    elif action=='prepare':wait_and_prepare()
    elif action=='render':print(render_paper())
    elif action=='book':workbook()
    elif action=='publish-when-ready':
        while not (BUILD/'layout.json').is_file():time.sleep(45)
        publish()
    else:publish()
