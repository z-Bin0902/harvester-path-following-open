function value=handoff_schedule(action,settings)
% Read-only trial intervention: public geometry, assigned lead and a common starting time.
persistent active
if action=="set", active=settings; end
assert(~isempty(active));value=active;
end
