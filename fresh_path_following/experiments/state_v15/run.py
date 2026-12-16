from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import json,hashlib,sys,os,subprocess
import numpy as np,pandas as pd
H=Path(__file__).resolve().parent
V=Path(os.environ.get('V',H.parent/'motion_v14'))
S=H/'summary'
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def raw(q):return H/'runs'/q['batch']/('%03d'%q['id'])/(q['mode']+'.csv')
def run(q):
    dest=raw(q);dest.parent.mkdir(parents=True,exist_ok=True)
    if dest.exists() and not os.getenv('REPLACE'):return
    tmp=str(dest)+'.tmp'
    cmd=[str(H/'build/sim'),str(H/'paths'/(q['path']+'.txt')),tmp]+[str(q[k]) for k in 'mode kind seed z lag ref event phase soft miss probe alt'.split()]
    subprocess.run(cmd,check=True)
    if q['probe']:Path(tmp+'.fork').replace(dest.with_suffix('.fork.csv'))
    Path(tmp).replace(dest)
def read(b):return json.loads((H/(b+'.json')).read_text())
def save_manifest(b,jobs):(H/(b+'.json')).write_text(json.dumps(list(jobs),indent=1)+'\n')
def launch(b):
    jobs=read(b);print(b,len(jobs),flush=True)
    with ThreadPoolExecutor(max_workers=int(os.environ.get('JOBS','6'))) as pool:list(pool.map(run,jobs))
if __name__=='__main__':
    for b in sys.argv[1:]:

        launch(b)
