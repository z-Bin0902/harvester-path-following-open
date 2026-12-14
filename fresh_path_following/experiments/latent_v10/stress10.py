"""After V10 had four incomplete mix runs, repeat all four stress patterns for V10.1."""
from data10 import *
writejobs('plusstress',[dict(q,source='stress',cohort='plusstress',mode='trust') for q in jobs('stress') if q['mode']=='deep'])
