"""Rebuild from shipped sources and frozen manifests, without external trajectory archives."""
from minimum import minimum_build,lockbuild,generate,runlocked
from aggregate import *
import argparse
def compile_all():
    (H/'runs').mkdir(exist_ok=True)
    subprocess.run([sys.executable,'-B','build.py'],cwd=H,check=True)
    generate();lockbuild();minimum_build()
def execute(q):
    if 'proxy' in q:runlocked(q)
    else:one(q)
def smoke():
    # One example per interface and binary variant. Only writes temporary files.
    for b,i,mode in [('field',25,'online'),('field',0,'colearn'),('extra',1,'proportional'),('strong',2,'discrete'),
                     ('locked',19,'unscaled'),('locked',22,'unscaledhold'),('minimum',22,'blind'),('locklit',0,'valvepd')]:
        row=next(q for q in read(b) if q['id']==i and q['mode']==mode)
        with tempfile.TemporaryDirectory(dir=H/'build') as temp:
            u=dict(row,batch=str(Path(temp)))
            # file() honours the absolute temporary batch path.
            execute(u)
            expected=table(b+'_cases')
            z=expected[(expected.id==i)&(expected['mode']==mode)].iloc[0]
            assert sig(file(u))==z.sha256,b
        print('OK',b,i,mode,flush=True)
if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('batch',nargs='*')
    parser.add_argument('--smoke',action='store_true')
    parser.add_argument('--replace',action='store_true',help='explicitly regenerate existing CSV logs')
    parser.add_argument('--jobs',type=int,default=6)
    args=parser.parse_args()
    assert set(args.batch)<=set(batches)
    compile_all()
    if args.smoke:smoke()
    for b in args.batch:
        work=[q for q in read(b) if args.replace or not file(q).exists()]
        print(b,len(work),flush=True)
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:list(pool.map(execute,work))
