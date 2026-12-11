function variant=unified_disturbed_variant(nominalPFCS,speed,tEnd)
%UNIFIED_DISTURBED_VARIANT Existing ramp+force rule (2026-09-15/17 studies).
% Payload 1200 kg rising at 7*speed kg/s to 2300 kg; two +/-1000 N body
% lateral force events at 1 m (run_time_varying_disturbed_mismatch_comparison).
rate=7*speed; capTime=(2300-1200)/rate;
times=unique([0;min(capTime,tEnd);tEnd]);
payload=min(2300,1200+rate*times);
disturbance=run_time_varying_disturbed_mismatch_comparison("force_schedule",speed,tEnd,1000);
variant=plant_time_varying_disturbed_mismatch(nominalPFCS,times,payload,disturbance);
end
