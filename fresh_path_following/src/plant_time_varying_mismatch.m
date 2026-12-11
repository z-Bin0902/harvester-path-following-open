function variant=plant_time_varying_mismatch(nominalPFCS,timeS,payloadKg)
%PLANT_TIME_VARYING_MISMATCH Unknown initial payload and prescribed variation.
variant=pfcs_mismatch_plant("time_varying_mismatch",nominalPFCS,timeS,payloadKg,[]);
end
