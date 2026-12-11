"""Include the separately filed left/right mirrored bend-force experiments."""
from pathlib import Path
import json, math, sys
import register_scenes as catalog
from launch_final import ROOT, OUT, CODE, hashfile, write
import launch_final

def seal():
    primary=json.loads((OUT/'protocol.json').read_text())
    # Use the exact same canonicalization as the primary registration.
    for s in primary['scenes']:
        raw={k:v for k,v in s.items() if k!='id'}
        catalog.cases[json.dumps(raw,sort_keys=True,separators=(',',':'))]=s
    existing=set(s['id'] for s in primary['scenes'])
    files=sorted((ROOT/'results/headland_90_20261127/turn_pulse/runs').glob('*_RL_*/declaration.json'))
    assert len(files)==4
    for f in files:
        d=catalog.read(f.relative_to(catalog.RESULTS));i=d['initial_errors']
        name='turn_left' if d['side']=='L' else 'turn_right'
        catalog.add('mirror_pulse',d['id'],name,d['speed_mps'],catalog.geom(name,d['radius_m'],d['lead_in_m'],d['lead_out_m']),
            seed=d['random_seed'],s0=i['s'],ey_m=i['ey'],heading_deg=math.degrees(i['ePsi']),side_n=d['force_n'],onset_s=d['onset_s'])
    extra=[s for s in catalog.cases.values() if s['id'] not in existing];assert len(extra)==2
    dest=OUT/'mirrored_pulse'; dest.mkdir(exist_ok=True)
    spec=dict(parent_protocol=hashfile(OUT/'protocol.json'),scenes=extra,membership=catalog.membership,inputs=catalog.sources,
              reason='Four separately archived quarter-turn pulse cases; two left cases are exact aliases, two right cases have mirrored initial errors.')
    path=dest/'protocol.json'
    if path.exists():assert json.loads(path.read_text())==spec
    else:write(path,spec)
    write(dest/'lock.json',dict(protocol=hashfile(path),conditions=2,fresh_runs=6,policy=primary['inputs']['results/rl13_shared_omega_20261130/candidate.mat']))
    return dest

if __name__=='__main__':
    dest=seal()
    if sys.argv[-1]=='serve':
        launch_final.fleet.serve(1,study=dest,code=CODE,entry='final_matrix_worker',prepare=lambda:None)
    elif sys.argv[-1]=='run':
        launch_final.OUT=dest;launch_final.launch('run')
