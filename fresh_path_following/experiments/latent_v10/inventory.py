"""Make a portable ledger with one link per raw file."""
from pathlib import Path
from html import escape
from collections import defaultdict
import csv,hashlib
ROOT=Path(__file__).resolve().parent
def rows(name):
    with (ROOT/'summary'/f'{name}.csv').open(encoding='utf-8-sig',newline='') as f:
        return list(csv.DictReader(f))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def build():
    (ROOT/"summary").mkdir(parents=True,exist_ok=True)
    studies=dict(short='六弯换地',long='原向 22 弯',mirror='镜像 22 弯',load='硬地加载',opposite='镜像加载',stress='压力',review='旧路线复查',sharp='急转轻重载')
    studies.update({'plus'+k:'V10.1 '+v for k,v in studies.items()})
    studies.update(retest='延误恢复验证',redohardtest='恢复急转复查',redolong='恢复原向',redomirror='恢复镜像',confirm='独立确认',hardtest='未见急转',safeconfirm='调速复查',safesharp='调速急转',safelong='调速原向',safemirror='调速镜像',dev='状态开发',refine='投影开发',span='时长开发',intervention='同前缀干预',probe='五种动作',exam='独立试题',examload='重载试题')
    groups=defaultdict(list)
    page=['<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>双履带 V10 · 原始轨迹</title><style>',
          (ROOT/'style.css').read_text(),'</style></head><body><header>双履带大失配仿真　/　2026.12.14</header><h1>按试验、路线和种子查阅轨迹</h1>',
          '<p>需要本机 runs。A 硬地轻载，B 软地重载。H 硬地重载。sync 为 V8.1，direct 为 V9，deep 为 V10，trust 为 V10.1，reserve 为 V10.2，recover 为 V10.3。整趟 trace 按 names 读列。branches.mat 的五种命令依次为初始、复算、维持、正向和负向斜坡。compare.mat 按 labels 识别分支。独立考试按路线共用。</p>',
          '<nav><a href="结果报告.html">研究报告</a><a href="README.html">复核说明</a><a href="summary/raw_files.csv">完整摘要</a>',
          *[f'<a href="#{k}">{v}</a>' for k,v in studies.items()],'</nav>']
    with (ROOT/'summary/raw_files.csv').open('w',encoding='utf-8-sig',newline='') as out:
        writer=csv.writer(out,lineterminator='\n');writer.writerow(['path','sha256'])
        for f in sorted((ROOT/'runs').rglob('*')):
            if f.suffix not in ['.mat','.json']:continue
            rel=f.relative_to(ROOT);_,k,*parts=rel.parts
            assert k in studies
            writer.writerow([str(rel),sha(f)])
            if k in ('exam','examload'):group=(k,f.stem,'—');label='独立仿真'
            else:
                route,pat=parts[0].split('_',1);group=(k,route[1:],parts[1])
                label=' · '.join([pat]+parts[2:-1])
            groups[group].append((label,f.name,str(rel)))
    for k,title in studies.items():
        keep=sorted((r,s,ls) for (t,r,s),ls in groups.items() if t==k)
        page.append(f'<h2 id="{k}">{title}　{sum(map(lambda z:len(z[-1]),keep))} 个文件</h2>')
        for r,s,ls in keep:
            page.append(f'<details><summary>路线 {r}　种子 {s}　共 {len(ls)} 个文件</summary><div class="grid"><table class="raw"><tr><th>组别与方法</th><th>文件</th></tr>')
            for label,filename,loc in sorted(ls):
                page.append(f'<tr><td>{escape(label)}</td><td><a href="{escape(loc)}">{escape(filename)}</a></td></tr>')
            page.append('</table></div></details>')
    (ROOT/'记录索引.html').write_text('\n'.join(page+['</body></html>'])+'\n')
    print('Indexed',sum(map(len,groups.values())),'files')
if __name__=='__main__':build()
