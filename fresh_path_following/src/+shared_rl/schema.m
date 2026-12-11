function s = schema(c)
%SCHEMA New trace identity; never interpreted as the old 14/45-field trace.
s.code=20261013; s.version="SHARED_RECURRENT_TRACE_V1";
s.names=["schema","time","tick","enabled","mode","request", ...
    "rl_command","mpc_command","alpha","actual_command","previous_command", ...
    "effective_actual_action","previous_increment","gain","reason"];
s.observation=16:(15+c.feature_count*c.history_length);
s.mask=s.observation(end)+(1:c.history_length);
s.preview=s.mask(end)+(1:c.preview_count); s.width=s.preview(end);
s.reasons=struct('STANDALONE',1,'UNTRAINED',2,'NO_RESOLVED_GAIN',3, ...
    'ESTIMATED_GAIN',4,'OUTSIDE_TRAIN_SUPPORT',5,'MPC_ONLY',6,'UNHEALTHY',7,'DISABLED',8);
end
