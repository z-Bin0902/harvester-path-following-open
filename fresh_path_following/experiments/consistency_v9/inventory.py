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
    studies=dict(short='六弯换地',long='连续 22 弯',mirror='镜像 22 弯',stress='单项扰动与混合',dev='开发长程',
                 split='规划分项干预',contrast='新路线三套动作',prefix='旧路线三套动作',fork='换地同状态干预',exits='转出同状态干预',exam='独立动作测试')
    groups=defaultdict(list)
    page=['<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>双履带 V9 · 原始轨迹</title><style>',
          (ROOT/'style.css').read_text(),'</style></head><body><header>双履带大失配仿真　/　2026.12.14</header><h1>按试验、路线和种子查阅轨迹</h1>',
          '<p>需要本机 runs。A 硬地轻载，B 软地重载。sync 为 V8.1，pure 仅直接调用，history 仅加历史，direct 为 V9。整趟 trace 按 names 读列。forks.mat 保存三种命令的响应。branches.mat 与 exits.mat 按 labels 区分干预。独立考试按路线共用。</p>',
          '<nav><a href="结果报告.html">研究报告</a><a href="README.html">复核说明</a><a href="summary/raw_files.csv">完整摘要</a>',
          *[f'<a href="#{k}">{v}</a>' for k,v in studies.items()],'</nav>']
    with (ROOT/'summary/raw_files.csv').open('w',encoding='utf-8-sig',newline='') as out:
        writer=csv.writer(out,lineterminator='\n');writer.writerow(['path','sha256'])
        for f in sorted((ROOT/'runs').rglob('*')):
            if f.suffix not in ['.mat','.json']:continue
            rel=f.relative_to(ROOT);_,k,*parts=rel.parts
            assert k in studies
            writer.writerow([str(rel),sha(f)])
            if k=='exam':group=(k,f.stem,'—');label='独立仿真'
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
