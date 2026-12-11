function [r,parts] = reward(ey,course,command,previous,previousIncrement,goal,failure,c)
%REWARD Measured tracking and actual commands; no truth-state argument.
assert(all(isfinite([ey,course,command,previous,previousIncrement])) && ...
    isscalar(goal) && islogical(goal) && isscalar(failure) && islogical(failure) && ...
    ~(goal && failure),'SharedRL:Reward','Invalid reward arguments.');
d=command-previous; w=c.reward;
parts=[w.ey*(ey/w.ey_scale)^2,w.course*(atan2(sin(course),cos(course))/w.course_scale)^2, ...
    w.increment*(d/c.step)^2,w.increment_change*((d-previousIncrement)/c.step)^2];
r=-sum(parts)+w.completion*double(goal)-w.failure*double(failure);
end
