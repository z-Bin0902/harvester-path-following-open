"""Resume the registered MATLAB matrix, then score and render its native output."""
import fcntl
import subprocess
import sys
import time

from study import ARMS, CODE, OUT, ROOT, dispatch, fleet, generate_runtime, hashfile, read, register


def main():
    OUT.mkdir(exist_ok=True)
    with (OUT/"dispatcher.lock").open("a") as guard:
        fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
        plan=read(OUT/"protocol.json") if (OUT/"protocol.json").exists() else register()
        generate_runtime()
        for path,digest in read(OUT/"implementation.json").items():
            assert hashfile(ROOT/path)==digest,path
        complete=all((OUT/"runs"/c["id"]/arm/"result.json").exists() for c in plan["scenes"] for arm in ARMS)
        if not complete:
            pools=OUT/"workers"
            old=fleet.workers(OUT) if (pools/"current.json").exists() else []
            if old and not (old[0].parent/"end.json").exists():
                raise RuntimeError("A previous MATLAB pool still has an open session. Check its console and outstanding requests before resuming.")
            server=subprocess.Popen([sys.executable,str(CODE/"study.py"),"serve"],cwd=ROOT)
            try:
                while True:
                    if server.poll() is not None:
                        raise RuntimeError("MATLAB stopped before any jobs could be dispatched. See the new worker session.")
                    if (pools/"current.json").exists():
                        workers=fleet.workers(OUT)
                        if workers != old and all((w/"ready.json").is_file() for w in workers):
                            break
                    time.sleep(.5)
                try:
                    dispatch(plan)
                finally:
                    fleet.halt(study=OUT)
                if server.wait()!=0:
                    raise RuntimeError("MATLAB returned a non-zero worker exit.")
            finally:
                if server.poll() is None:
                    if (pools/"current.json").exists() and fleet.workers(OUT)!=old:
                        fleet.halt(study=OUT)
                    else:
                        server.terminate()
                    server.wait()
        for step in ("score.py","figures.py","publish.py","verify.py"):
            subprocess.run([sys.executable,str(CODE/step)],cwd=ROOT,check=True)


if __name__=="__main__":
    main()
