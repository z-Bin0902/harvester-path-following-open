function latched = plant_unknown_fault_latch(valid, previousLatched)
%PLANT_UNKNOWN_FAULT_LATCH Latch-once invalidity memory (G05 section 7).
%
%   latched = PLANT_UNKNOWN_FAULT_LATCH(valid, previousLatched)
%
% Once the PU leaves its valid operating domain, the latch stays on for the
% rest of the run so an out-of-domain trajectory cannot silently recover.
% The latch is a pure function of the current validity and the previous
% latch value; it carries no hidden state of its own.
%
% valid            : current validity flag from plant_unknown_validity
% previousLatched  : previous latch value (false on the first call)
% latched          : true once ANY evaluation was invalid

latched = logical(previousLatched) || ~valid;
end
