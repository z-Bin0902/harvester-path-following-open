classdef mismatchPlantTest < matlab.unittest.TestCase
    properties (TestParameter)
        kind={'fixed','varying','disturbed'};
    end
    methods (TestClassSetup)
        function paths(tc)
            root=fileparts(fileparts(mfilename('fullpath')));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
        end
    end
    methods (Test)
        function sharedPhysicsAndIsolatedNominal(tc,kind)
            p=nominal(); v=fixture(kind,p); [plant,n]=pfcs_mismatch_plant_bind(v,3);
            original=fixed_mpc_initial_parameter_snapshot(p);
            fixed=fixed_mpc_initial_parameter_snapshot(n); mhe=anmpc_nominal_model(n);
            tc.verifyEqual(v.plant_function,"plant_known_18state_sfun");
            tc.verifyEqual(fixed.modelGain,original.modelGain,'AbsTol',1e-12);
            tc.verifyEqual(mhe.modelGain,fixed.modelGain,'AbsTol',1e-12);
            tc.verifyEqual(plant.m,8100,'AbsTol',1e-10);
            tc.verifyEqual(fixed.m,7800,'AbsTol',1e-10);
            tc.verifyEqual(plant.deltaMax,p.plant.deltaMax,'AbsTol',1e-12);
            tc.verifyEqual(plant.Calpha0,p.plant.Calpha0,'AbsTol',1e-12);
            tc.verifyFalse(v.conclusion_allowed);
        end
        function fixedHasNoVariationOrForce(tc)
            v=fixture('fixed',nominal()); [plant,~,f]=pfcs_mismatch_plant_bind(v,3);
            props=pfcs_mass_properties(plant.massModel,[0,1,3]);
            tc.verifyEqual(props.m,[8100,8100,8100],'AbsTol',1e-10);
            tc.verifyEqual(f.lateral_force_data(:,2),[0;0],'AbsTol',1e-12);
        end
        function massGeometryUsesOneConsistentLaw(tc)
            p=nominal(); v=fixture('varying',p); q=pfcs_mass_properties(v.plant.massModel,1.5);
            expectedX=(7800*1.4+300.5*2.1)/8100.5;
            expectedIz=p.plant.massModel.chassisIz+7800*(1.4-expectedX)^2+ ...
                p.plant.massModel.loadIzPerMass*300.5+300.5*(2.1-expectedX)^2;
            tc.verifyEqual(q.m,8100.5,'AbsTol',1e-10);
            tc.verifyEqual(q.lr,expectedX,'AbsTol',1e-12);
            tc.verifyEqual(q.lf+q.lr,p.plant.massModel.L,'AbsTol',1e-12);
            tc.verifyEqual(q.Iz,expectedIz,'AbsTol',1e-9);
        end
        function nestedVariantsHaveSameInitialPlantAndSchedule(tc)
            p=nominal(); a=fixture('fixed',p); b=fixture('varying',p); c=fixture('disturbed',p);
            tc.verifyEqual(a.plant.m,b.plant.m,'AbsTol',1e-12);
            tc.verifyEqual(b.plant,c.plant);
            tc.verifyEqual(b.nominal_pfcs,c.nominal_pfcs);
            tc.verifyNotEqual(b.disturbance,c.disturbance);
        end
        function forceHasExplicitUnitsFrameAndHeight(tc)
            v=fixture('disturbed',nominal()); [~,~,f]=pfcs_mismatch_plant_bind(v,3);
            tc.verifyEqual(interp1(f.lateral_force_data(:,1),f.lateral_force_data(:,2),1.5),100,'AbsTol',1e-12);
            tc.verifyEqual(f.height_m,1,'AbsTol',1e-12);
            tc.verifyEqual(v.force_frame,"BODY");
        end
        function rejectsMissingInitialMismatch(tc)
            tc.verifyError(@()plant_fixed_parameter_mismatch(nominal(),0),'PFCS:MismatchPlant:NoInitialMismatch');
        end
        function rejectsOutOfRangePayload(tc)
            tc.verifyError(@()plant_fixed_parameter_mismatch(nominal(),2301),'PFCS:MismatchPlant:PayloadRange');
        end
        function rejectsNegativePayload(tc)
            tc.verifyError(@()plant_fixed_parameter_mismatch(nominal(),-1),'PFCS:MismatchPlant:PayloadRange');
        end
        function rejectsNonfinitePayload(tc)
            tc.verifyError(@()plant_fixed_parameter_mismatch(nominal(),NaN),'PFCS:MismatchPlant:Numeric');
        end
        function rejectsRepeatedScheduleTime(tc)
            tc.verifyError(@()plant_time_varying_mismatch(nominal(),[0,1,1],[300,301,302]),'PFCS:MismatchPlant:Schedule');
        end
        function rejectsConstantVaryingVariant(tc)
            tc.verifyError(@()plant_time_varying_mismatch(nominal(),[0,3],[300,300]),'PFCS:MismatchPlant:TimeVarying');
        end
        function rejectsForceWithoutRemoval(tc)
            d=force(); d.lateral_force_n(end)=50;
            tc.verifyError(@()plant_time_varying_disturbed_mismatch(nominal(),[0,3],[300,301],d),'PFCS:MismatchPlant:Disturbance');
        end
        function rejectsNegativeForceHeight(tc)
            d=force(); d.application_height_m=-1;
            tc.verifyError(@()plant_time_varying_disturbed_mismatch(nominal(),[0,3],[300,301],d),'PFCS:MismatchPlant:Height');
        end
        function rejectsTruncatedExperiment(tc)
            v=fixture('varying',nominal());
            tc.verifyError(@()pfcs_mismatch_plant_bind(v,2),'PFCS:MismatchPlant:Horizon');
        end
        function rejectsMutationOfPhysicalLimits(tc)
            v=fixture('fixed',nominal()); v.plant.deltaMax=1;
            tc.verifyError(@()pfcs_mismatch_plant_bind(v,3),'PFCS:MismatchPlant:Modified');
        end
    end
end

function p=nominal()
p=init_pfcs18_params(); p.plant.Calpha0=p.plant.Calpha0*1.1;
end
function v=fixture(kind,p)
switch kind
    case 'fixed',v=plant_fixed_parameter_mismatch(p,300);
    case 'varying',v=plant_time_varying_mismatch(p,[0,3],[300,301]);
    case 'disturbed',v=plant_time_varying_disturbed_mismatch(p,[0,3],[300,301],force());
end
end
function d=force()
d=struct('time_s',[0,.5,1.5,2.5,3],'lateral_force_n',[0,0,100,0,0],'application_height_m',1);
end
