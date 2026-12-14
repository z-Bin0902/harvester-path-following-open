"""Read-only verification for the published snapshot and, optionally, local MAT files."""
import argparse
import csv
from collections import Counter
import os
from pathlib import Path
from freeze_inputs import HERE, check, read, sha
import hashlib
from urllib.parse import unquote
from html.parser import HTMLParser

def rows(name):
    with (HERE / 'summary' / (name+'.csv')).open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))

def linkage(root, raw):
    for f in ['README.html','结果报告.html','记录索引.html']:
        class Links(HTMLParser):
            def handle_starttag(self, tag, attrs):
                link=dict(attrs).get('href' if tag=='a' else 'src')
                if not link or link.startswith('#'):return
                path=unquote(link).split('#')[0]
                if not raw and 'runs/' in path:return
                target=HERE/path if not path.startswith('../') else root/'experiments'/path[3:]
                assert target.is_file(),(f,path)
        Links().feed((HERE/f).read_text(encoding='utf-8'))

def verify(root, raw=False):
    if not __debug__:raise RuntimeError('Do not run in optimized mode')
    check(root)
    for name,digest in read(HERE/'results_sha256.json').items():
        assert sha(HERE/name)==digest,name
    delta=read(HERE/'diagnostics/lock_delta.json')
    old=read(HERE/'holdout_lock.json'); new=read(HERE/'locked.json')
    assert sha(HERE/'holdout_lock.json')==delta['original_lock_sha256']
    file=delta['path']
    assert set(old)==set(new) and {k for k in old if old[k]!=new[k]}=={file}
    lines=(HERE/file).read_text().splitlines(True)
    lines.insert(delta['after_line'],delta['removed'])
    assert hashlib.sha256(''.join(lines).encode()).hexdigest()==old[file]
    assert all(j['variant'] not in ('plan','wide','loop','lq','free') for j in read(HERE/'holdout.json'))
    main=rows('records');probe=rows('interventions');replay=rows('replication')
    key=lambda r:(r['cohort'],r['route'],r['seed'],r['mode'])
    assert len(main)==len(set(map(key,main)))==1068
    assert set(map(key,rows('cases')))==set(map(key,main))
    assert sum(int(r['ticks']) for r in main)==1949030
    assert Counter(r['study'] for r in main)=={'feedback_v3':924,'fourway':72,'normal_measurement_v2':72}
    assert len(rows('turns'))==6408 and len(rows('events'))==2136
    assert len(probe)==24 and len(rows('snap_turn2'))==60
    assert Counter(r['role'] for r in replay)=={'original':72,'test':60,'development':144}
    assert len({r['mode'] for r in main if r['batch']=='holdout'})==26
    linkage(root,raw)
    print('PASS reports, links, lock history, 1068 scored records, 24 interventions and 276 replays')
    if raw:
        paths=set()
        for r in main+probe+replay:
            origin=r.get('study','feedback_v3')
            base=HERE if origin=='feedback_v3' else root/'experiments'/origin
            mat=base/(r.get('trajectory') or r['mat'])
            assert mat not in paths and sha(mat)==r['mat_sha256'],mat
            paths.add(mat)
            assert sha(mat.with_name('outcome.json'))==r['json_sha256'],mat
        print('PASS',len(paths),'unique local trajectories and corresponding outcome files')

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--raw',action='store_true',help='Also hash the actual local MAT and JSON files')
    parser.add_argument('--project',type=Path,default=os.getenv('HARVESTER_PROJECT',HERE.parents[1]))
    args=parser.parse_args()
    verify(args.project.resolve(),args.raw)
