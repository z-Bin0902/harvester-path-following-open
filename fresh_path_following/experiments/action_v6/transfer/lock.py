from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from matrix import schedule,A,NEW
from build6 import *
from lock6 import sha,verify
def lock(create=False):
    verify()
    if create:
        assert not (H/'runs/transfer').exists()
        schedule('transfer',[3458311,3591527,3741119,3861821],[683213,719023,751027],dict.fromkeys(['ABABABABABA','BABABABABAB'],[A,NEW]))
        s=(H/'diagnostics/action_test.m').read_text().replace('action_test(','confirm_actions(')
        put('transfer/confirm_actions.m',one(s,"'probe',job.scene,num2str(job.seed)","'confirmation',job.scene,num2str(job.seed),job.mode"))
    data={k:sha(H/k) for k in ['registered.json','transfer.json','risk6.py','query6.py','predict6.py','transfer/lock.py','transfer/protocol.md','transfer/transfer_batch.m','transfer/confirm_actions.m']}
    file=H/'transfer/frozen.json'
    if create:
        with file.open('x') as f:json.dump(data,f,indent=2)
    assert data==json.loads(file.read_text())
    print('PASS paired confirmation design')
if __name__=='__main__':lock('--create' in sys.argv)
