"""Preregistered scenes, reward and development selection for symmetric policy learning."""
import hashlib
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
CODE=Path(__file__).resolve().parent
OUT=ROOT/'results/symmetric_rl_90/training'
TEACH=OUT.parent/'teacher/new_labels.npz'
SEED=27112026
SIGNS=np.full(12,-1.,dtype=np.float32)
SIGNS[2]=1.
ARMS=['bc','r02','r04','r06']
STEPS=[.12,.10,.09,.08,.07,.06]

def scene(id,side,radius,lead,tail,speed,ey,heading):
    return dict(id=id,side=side,radius=radius,lead=lead,tail=tail,speed=speed,ey=ey,heading=heading,
                angle=90,seed=280000+sum((i+1)*ord(s) for i,s in enumerate(id)))

TRAIN=[
    scene('T1','L',5.57,16.0,18,1., .60, 10),
    scene('T2','R',5.43,18.5,19,.98, -.60, 5),
    scene('T3','R',5.73,17.0,21,1.02,.55, 8),
    scene('T4','L',5.36,20.8,17,1., -.35, 5),
    scene('T5','L',5.64,18.2,16,1.02, -.60,-10),
    scene('T6','R',5.45,16.8,20,1., .60,-5)]
DEV=[
    scene('D1','L',5.42,18.4,17.4,1.,-.58,6),
    scene('D2','R',5.42,18.4,17.4,1.,.58,-6),
    scene('D3','L',5.72,19.2,18.8,1.,.58,10),
    scene('D4','R',5.72,19.2,18.8,1.,-.58,-10),
    scene('D5','L',5.51,16.5,19.5,1.,.32,-5),
    scene('D6','R',5.51,16.5,19.5,1.,-.32,5)]

def store(path,data):
    path.parent.mkdir(parents=True,exist_ok=True)
    text=json.dumps(data,indent=2,allow_nan=False)+'\n'
    if path.exists():
        assert json.loads(path.read_text())==json.loads(text),path
        return
    tmp=path.with_suffix('.tmp')
    tmp.write_text(text);tmp.replace(path)

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def serial(net):
    return {k:np.asarray(v,dtype=np.float32).tolist() for k,v in net.items()}

def protocol():
    return dict(seed=SEED,train=TRAIN,development=DEV,closed_loop_rounds=6,
                round_training_groups=[[0,1],[2,3],[4,5],[1,4],[0,3],[2,5]],
                directions_per_round=3, perturbation_sigma=STEPS,
                algorithm='Mirrored antithetic direct policy search on paired episodic rewards; 3 sampled directions and their negatives plus center each round. Best training displacement applied only on improvement.',
                parameters='log gains on input features ey, epsi, vy, r, delta, cmd_prev, delta_rate, preview_near, preview_mid, preview_far, current_curve and final linear output; these are folded into dense W1 columns and output W3,b3. +/- gains applied equally to both projected branches.',
                return_definition='Negative [bend RMS cm + .32 steady-straight RMS cm + .018 acquisition RMS cm]; measured sensor tracking errors, bend arc plus 6s; infeasible/unsafe cost=1000. Across scenes: .6 mean + .4 maximum.',
                imitation='600 Adam minibatches, learning rate 0.00015 then 0.00005 for final 200, all dense parameters, projected loss, 64 historical + 96 current teacher + 96 corrective samples per update, stratified by phase; independent teacher holdout diagnostic only.',
                compare_development=ARMS,selection='minimum development cost among r02,r04,r06 after >=1 actual reward update, ties earlier. BC is a reported benchmark. If all reward rounds find no improvement, lock the nonzero tested perturbation maximizing training reward in final round and disclose.',
                policy='0.5*(tanh(MLP(x))-tanh(MLP(Sx))); final clipped steering integration unchanged.',
                source_teacher_geometry=[5.35,5.65],forbidden_geometry=[[5.8,1,20,20],[5.55,1.10,21,19]])
if __name__=='__main__':store(OUT/'protocol.json',protocol())
