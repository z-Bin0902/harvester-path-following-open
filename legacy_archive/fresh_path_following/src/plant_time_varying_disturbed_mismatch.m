function variant=plant_time_varying_disturbed_mismatch(nominalPFCS,timeS,payloadKg,disturbance)
%PLANT_TIME_VARYING_DISTURBED_MISMATCH Varying payload plus body lateral force.
% disturbance: time_s, lateral_force_n, application_height_m (above ground).
variant=pfcs_mismatch_plant("time_varying_disturbed_mismatch",nominalPFCS,timeS,payloadKg,disturbance);
end
