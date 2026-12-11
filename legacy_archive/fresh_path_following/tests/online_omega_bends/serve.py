"""Persistent native MATLAB workers for the independent steering experiment."""
from pathlib import Path
import sys

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
OUT = ROOT / "results/online_omega_bends_20261207"
sys.path.insert(0, str(ROOT / "tests/final_three_matrix"))
from launch_final import fleet

if __name__ == "__main__":
    fleet.serve(6, study=OUT, code=CODE, entry="bend_worker",
                prepare=lambda: OUT.mkdir(exist_ok=True))
