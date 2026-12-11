classdef rlMheStateObservationTest < matlab.unittest.TestCase
    methods (Test)
        function coordinateRoundTripAndUnchangedSlots(test)
            [raw,e,cfg,mcfg]=fixture();
            e(5)=raw(4)*cfg.scale.vy_m_s+mcfg.velocityLever*e(6);
            [actual,used]=rl_td3_mhe_state_observation(raw,e,cfg,mcfg);
            test.verifyTrue(used);
            test.verifyEqual(actual,raw,'AbsTol',1e-12);
        end
        function onlyFourStateSlotsChange(test)
            [raw,e,cfg,mcfg]=fixture();
            e(3:6)=[.1;-.2;.3;-.4];
            [actual,used]=rl_td3_mhe_state_observation(raw,e,cfg,mcfg);
            test.verifyTrue(used);
            test.verifyEqual(actual([3 6:12]),raw([3 6:12]));
            test.verifyEqual(actual([1 2 4 5]),[.1/2;-.2/.5;(.3+.4*.25)/.6;-.4/.3], ...
                'AbsTol',1e-12);
        end
        function unavailableEstimateFallsBack(test)
            [raw,e,cfg,mcfg]=fixture(); e(2)=0;
            [actual,used]=rl_td3_mhe_state_observation(raw,e,cfg,mcfg);
            test.verifyFalse(used); test.verifyEqual(actual,raw);
        end
        function invalidEstimateFallsBack(test)
            [raw,e,cfg,mcfg]=fixture(); e(5)=NaN;
            [actual,used]=rl_td3_mhe_state_observation(raw,e,cfg,mcfg);
            test.verifyFalse(used); test.verifyEqual(actual,raw);
        end
        function parametersCannotEnterActor(test)
            [raw,e,cfg,mcfg]=fixture();
            first=rl_td3_mhe_state_observation(raw,e,cfg,mcfg);
            e(7:10)=[-999;100;.3;900];
            second=rl_td3_mhe_state_observation(raw,e,cfg,mcfg);
            test.verifyEqual(first,second);
        end
    end
end

function [raw,e,cfg,mcfg]=fixture()
raw=(1:12)'/10;
cfg.scale=struct('ey_m',2,'epsi_rad',.5,'vy_m_s',.6,'yaw_rate_rad_s',.3);
mcfg.velocityLever=.25;
e=zeros(15,1);e(1)=4101;e(2)=1;e(14)=1;
e(3:6)=[raw(1)*2;raw(2)*.5;raw(4)*.6+.25*raw(5)*.3;raw(5)*.3];
end
