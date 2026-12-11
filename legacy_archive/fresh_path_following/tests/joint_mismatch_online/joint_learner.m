function learner=joint_learner(newLearner)
% Each native worker runs exactly one Simulink model at a time.
persistent current
if nargin, current=newLearner; end
learner=current;
end
