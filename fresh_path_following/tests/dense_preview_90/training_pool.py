"""Start three persistent MATLAB workers with independent solver caches."""
from training_data import CODE,OUT
import train_pool
train_pool.OUT=OUT
train_pool.CODE=CODE
if __name__=='__main__': train_pool.run_pool()
