"""Write the local record browser using only relative links and the three verified indexes."""
from check import HERE,rows
from collections import defaultdict
from html import escape

def build():
    body=['<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">',
          '<meta name="viewport" content="width=device-width,initial-scale=1"><title>双履带 V3 · 原始记录</title>',
          '<style>',(HERE/'style.css').read_text(),'</style></head><body>',
          '<header>收获机路径跟踪　/　双履带仿真　/　实验记录</header><h1>按路线和种子查原始轨迹</h1>',
          '<p>主比较含 924 条新记录和 144 条复用记录。24 条分叉和 276 条复演单列。MAT 与结束文件仅存于本地工作副本。</p>',
          '<nav><a href="结果报告.html">回到报告</a><a href="#main">主比较与学习预算</a><a href="#probe">通道干预</a><a href="#replay">复演核验</a></nav>']
    labels={'holdout':'留出','paired':'开发原路线','new':'开发弯中变载'}
    for table,title,anchor in [('records','主比较与学习预算','main'),('interventions','第五弯通道干预','probe'),('replication','程序复演','replay')]:
        groups=defaultdict(list);x=rows(table)
        for row in x:groups[(row.get('cohort','new'),row['route'],row['seed'])].append(row)
        body.append(f'<h2 id="{anchor}">{title}　{len(x)} 条</h2><p><a href="summary/{table}.csv">原始路径与 SHA-256</a></p>')
        for (cohort,r,s),items in sorted(groups.items()):
            body.append(f'<details><summary>{labels[cohort]}　路线 {r}　种子 {s}　共 {len(items)} 条</summary><div class="grid"><table class="raw"><tr><th>控制方案</th><th>来源</th><th>轨迹</th><th>结束记录</th></tr>')
            for item in sorted(items,key=lambda a:a['mode']):
                source=item.get('study','feedback_v3')
                link=('' if source=='feedback_v3' else '../'+source+'/')+(item.get('trajectory') or item['mat'])
                label=escape(item.get('role') or item.get('batch') or '通道干预')
                if label=='reuse':label=source
                body.append(f'<tr><td>{escape(item["mode"])}</td><td>{label}</td><td><a href="{escape(link)}">MAT</a></td><td><a href="{escape(link.replace("trajectory.mat","outcome.json"))}">JSON</a></td></tr>')
            body.append('</table></div></details>')
    (HERE/'记录索引.html').write_text('\n'.join(body+['</body></html>'])+'\n',encoding='utf-8')

if __name__=='__main__':build()
