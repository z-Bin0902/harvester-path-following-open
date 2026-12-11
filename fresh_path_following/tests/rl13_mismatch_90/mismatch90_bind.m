function [plant,nominal,forcing,variant]=mismatch90_bind(pair,tEnd)
% Use the existing public validator for both physical plant and fixed model prior.
[plant,~,forcing,variant]=pfcs_mismatch_plant_bind(pair.actual,tEnd);
[~,nominal,refForcing,base]=pfcs_mismatch_plant_bind(pair.nominal,tEnd);
assert(isequaln(forcing,refForcing) && base.payload_kg==0);
assert(isequal(plant.deltaMax,nominal.plant.deltaMax) && isequal(plant.deltaRateMax,nominal.plant.deltaRateMax));
end
