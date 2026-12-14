"""Use the frozen V7 equations in an isolated module with a 14-column feature map."""
import importlib.util
from data7 import H
spec=importlib.util.spec_from_file_location("restricted_witness",H/'witness.py')
fit=importlib.util.module_from_spec(spec);spec.loader.exec_module(fit)
full=fit.feats
def features(z,u,prev,mid,old,order):
    return full(z,u,prev,mid,old,'bend')[:,[0,1,2,3,4,5,6,7,8,14,15,16,17,18]]
fit.feats=features
reduced=fit.coupled
