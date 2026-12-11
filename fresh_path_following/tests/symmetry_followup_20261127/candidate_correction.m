function candidate=candidate_correction(frozen,weightFile)
% Create a fresh correction policy for one uninterrupted rollout.
candidate=frozen;
candidate.actor=candidate_correction_actor(frozen.actor,weightFile);
end
