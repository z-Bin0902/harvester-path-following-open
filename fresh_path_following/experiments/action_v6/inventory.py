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
    studies=[(k+'_records',t) for k,t in [('speedtest','V6.1 新路线'),('continued','V6.1 连续配对'),('transfer','V5 与 V6 追加连续组'),('test','V6 短程留出'),('longrun','V6 连续留出'),('recheck','旧路线复查'),('timing','过渡开发'),('pilot','开发初试'),('drive','速度开发'),('design','覆盖开发'),('adapt','长期覆盖开发')]]
    studies.extend([('fork','同状态与命令互换'),('probe','动作分叉初试'),('confirmation','动作分叉复验'),('exam','独立动作考试'),('speed_exam','调速独立考试'),('continued_exam','追加长期考试')])
    for key,title in studies:
        if not key.endswith('_records'):
            for p in sorted((ROOT/'runs'/key).rglob('*.mat')):
                loc=str(p.relative_to(ROOT));ledger[loc]=sha(p);z=p.relative_to(ROOT/'runs'/key).parts
                r,s=(p.stem,'—') if len(z)==1 else (z[0],z[1])
                groups[(title,r,s)].append((' / '.join(z[2:]) if len(z)>1 else p.stem,loc,''))
            continue
        for row in rows(key):
            r,s=row['route'],row['seed']
            label=row['pattern']+' · '+row['mode'];loc=row['mat'];outcome=str(Path(loc).with_name('outcome.json'))
            assert loc not in ledger
            ledger[loc]=row['sha256'];ledger[outcome]=row['outcome_sha256']
            groups[(title,r,s)].append((label,loc,outcome))
    for p in sorted((ROOT/'runs').rglob('checked.json')):ledger[str(p.relative_to(ROOT))]=sha(p)
    with (ROOT/'summary/raw_files.csv').open('w',encoding='utf-8-sig',newline='') as out:
        writer=csv.writer(out,lineterminator='\n');writer.writerow(['path','sha256'])
        for file,digest in sorted(ledger.items()):writer.writerow([file,digest])
    page=['<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>双履带 V6 与 V6.1 · 原始轨迹</title><style>',
      (ROOT/'style.css').read_text(),'</style></head><body><header>双履带大失配仿真　/　2026.12.13</header><h1>按试验、路线和种子查阅轨迹</h1>',
      '<p>需要本机的 runs 目录。A 硬地轻载，B 软地重载，C 低侧向附着。整趟的 trace 和分叉的 Z 按 names 读列。三组独立考试按路线共用车辆。</p>',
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
