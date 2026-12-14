"""Create a portable raw-file ledger and an index grouped by route, seed and study."""
from pathlib import Path
import csv,hashlib
from collections import defaultdict
from html import escape
ROOT=Path(__file__).resolve().parent
def rows(name):
    with (ROOT/'summary'/f'{name}.csv').open(encoding='utf-8-sig',newline='') as f:
        return list(csv.DictReader(f))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def build():
    groups=defaultdict(list);ledger={}
    studies=[('records','整趟闭环'),('experience_records','经验采集和相同第二弯'),('probes','上一轮同状态分叉'),
             ('conditional','留出组取消加卸载'),('isolated_turns','后五弯响应模型干预'),('replication','开发期抽查复演')]
    for f,title in studies:
        for row in rows('probe_records' if f=='probes' else f):
            r,s=row['route'],row['seed'];origin=row.get('study','capacity_v4')
            label=' · '.join(str(row[n]) for n in ['cohort','part','event','turn','mode'] if n in row)
            loc=('' if origin=='capacity_v4' else '../'+origin+'/')+row['mat']
            assert loc not in ledger;ledger[loc]=row['sha256']
            outcome=''
            if row.get('outcome_sha256'):
                outcome=str(Path(loc).with_name('outcome.json'));ledger[outcome]=row['outcome_sha256']
            groups[(title,r,s)].append((label,loc,outcome))
    for p in sorted((ROOT/'runs').rglob('checked.json')):ledger[str(p.relative_to(ROOT))]=sha(p)
    with (ROOT/'summary/raw_files.csv').open('w',encoding='utf-8-sig',newline='') as out:
        writer=csv.writer(out,lineterminator='\n');writer.writerow(['path','sha256'])
        for file,digest in sorted(ledger.items()):writer.writerow([file,digest])
    page=['<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>双履带 V4 · 原始轨迹</title><style>',
      (ROOT/'style.css').read_text(),'</style></head><body><header>双履带大失配仿真　/　2026.12.13</header><h1>按试验、路线和种子查阅轨迹</h1>',
      '<p>需要本机的 runs 目录。整趟比较、同状态分叉、采集和复演各自计数。MAT 中 names 给出轨迹列名。</p>',
      '<nav><a href="结果报告.html">研究报告</a><a href="README.html">复核说明</a><a href="summary/raw_files.csv">完整摘要</a>',
      *[f'<a href="#{f}">{t}</a>' for f,t in studies],'</nav>']
    for f,title in studies:
        count=sum(len(x) for (k,r,s),x in groups.items() if k==title)
        page.append(f'<h2 id="{f}">{title}　{count} 份 MAT</h2>')
        for (k,r,s),x in sorted(groups.items()):
            if k!=title:continue
            page.append(f'<details><summary>路线 {r}　种子 {s}　共 {len(x)} 条</summary><div class="grid"><table class="raw"><tr><th>组别与方法</th><th>数值记录</th><th>结束记录</th></tr>')
            for label,loc,outcome in sorted(x):
                extra=f'<a href="{outcome}">JSON</a>' if outcome else '—'
                page.append(f'<tr><td>{escape(label)}</td><td><a href="{escape(loc)}">MAT</a></td><td>{extra}</td></tr>')
            page.append('</table></div></details>')
    (ROOT/'记录索引.html').write_text('\n'.join(page+['</body></html>'])+'\n')
    print('Indexed',len(ledger),'local files')
if __name__=='__main__':build()
