"""Start the native MATLAB workers for the pooled 2 m/s study."""
from pathlib import Path
import sys

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
OUT = ROOT / 'results/pooled_omega_20261207'
sys.path.insert(0, str(ROOT / 'tests/final_three_matrix'))
from launch_final import fleet, hashfile, write

if __name__ == '__main__':
    if sys.argv[1] == 'serve':
        fleet.serve(6, study=OUT, code=CODE, entry='pool_worker', prepare=lambda: OUT.mkdir(exist_ok=True))
    elif sys.argv[1] == 'stop':
        fleet.halt(OUT)
    else:
        raise SystemExit('expected serve or stop')
