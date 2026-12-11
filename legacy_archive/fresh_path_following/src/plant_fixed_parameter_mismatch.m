function variant=plant_fixed_parameter_mismatch(nominalPFCS,payloadKg)
%PLANT_FIXED_PARAMETER_MISMATCH Constant unknown payload, no external force.
variant=pfcs_mismatch_plant("fixed_parameter_mismatch",nominalPFCS,0,payloadKg,[]);
end
