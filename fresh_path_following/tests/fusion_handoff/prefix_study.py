"""Validate and run the registered uninterrupted-history alternative after restore drift."""
import sys
import time
from pathlib import Path

from handoff_study import OUT,ROOT,CODE,fleet,hashfile,read,register,run_queue,write
from paired_turns import check_diagonal,windows

def production_windows(scene):
    for prev,conf in windows(scene):
        g=OUT/"continuous"/scene["id"]/prev.name
        yield g,dict(conf,checkpoint_file=str(g/"replay/native_operating_point.mat"))

def prefix_jobs(areas,arms):
    for group,shared in areas:
        for arm in arms:
            lead=int(arm[4:])/10 if arm.startswith("lead") else -1.
            item=dict(shared,directory=str(group/arm),arm=arm,lead_s=lead,transport="uninterrupted prefix",
                      donor_sha256=hashfile(Path(shared["donor_directory"])/"run.mat"))
            if arm!="replay":item["operating_point_sha256"]=hashfile(Path(shared["checkpoint_file"]))
            yield item

def main():
    plan=register()
    areas=[pair for c in plan["scenes"] for pair in production_windows(c)]
    assert len(areas)==16
    until=time.monotonic()+350
    while not (OUT/"workers/current.json").exists() or any((w/"stop").exists() for w in fleet.workers(OUT)):
        if time.monotonic()>until:raise RuntimeError("Waiting for new native pool")
        time.sleep(.4)
    run_queue(prefix_jobs(areas,["replay"]))
    for group,c in areas:check_diagonal(group,c)
    run_queue(prefix_jobs(areas,["lead00","lead06","lead12","lead20"]))
    fleet.halt(study=OUT)

if __name__=="__main__":
    if sys.argv[1]=="serve":fleet.serve(6,study=OUT,code=CODE,entry="prefix_worker",prepare=register)
    else:main()
