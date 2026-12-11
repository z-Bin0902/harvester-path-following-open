classdef rlTd3TemporalSmoothnessTest < matlab.unittest.TestCase
    % Synthetic inputs only: no checkpoints, real trajectories or optimizers.
    properties (TestParameter)
        turnSign = struct('positive',1,'negative',-1);
        forbiddenRole = struct('validation',"VALIDATION",'diagnostic',"DIAGNOSTIC");
    end

    methods (TestClassSetup)
        function pathSetup(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
        end
    end

    methods (TestMethodSetup)
        function preserveRandomState(t)
            previous = rng;
            t.addTeardown(@() rng(previous));
            rng(2026091601,'twister');
        end
    end

    methods (Test)
        function sameIncrementHasZeroPenalty(t)
            actor = fixtureActor(1,0);
            pairs = fixturePairs(.1,.1,0,.32);
            [loss,detail] = rl_td3_temporal_smoothness_loss(actor,pairs,fixtureConfig(),2);
            t.verifyEqual(double(extractdata(loss)),0,'AbsTol',1e-12);
            t.verifyEqual(detail.num_pairs,1);
        end

        function reversalAndWeightMatchClosedForm(t)
            actor = fixtureActor(1,0);
            pairs = fixturePairs(.1,-.1,0,.32);
            [loss,detail] = rl_td3_temporal_smoothness_loss(actor,pairs,fixtureConfig(),2);
            t.verifyEqual(double(extractdata(detail.unweighted_loss)),.04,'AbsTol',1e-7);
            t.verifyEqual(double(extractdata(loss)),.08,'AbsTol',2e-7);
        end

        function usesPairedSuccessorsAndIgnoresBatchOrdering(t)
            actor = fixtureActor(1,0);
            pairs = fixturePairs([.1,.3],[-.1,.2],[0,0],[.32,.96]);
            reordered = pairs;
            reordered.obs = pairs.obs(:,[2,1]);
            reordered.next = pairs.next(:,[2,1]);
            a = rl_td3_temporal_smoothness_loss(actor,pairs,fixtureConfig(),1);
            b = rl_td3_temporal_smoothness_loss(actor,reordered,fixtureConfig(),1);
            t.verifyEqual(double(extractdata(a)),.025,'AbsTol',1e-7);
            t.verifyEqual(double(extractdata(b)),double(extractdata(a)),'AbsTol',1e-12);
        end

        function saturationUsesAppliedIncrement(t,turnSign)
            actor = fixtureActor(1,0);
            cfg = fixtureConfig();
            pairs = fixturePairs(turnSign,turnSign,turnSign*31.9,turnSign*32);
            [loss,detail] = rl_td3_temporal_smoothness_loss(actor,pairs,cfg,1);
            [command,~] = rl_td3_preview_action(turnSign,deg2rad(turnSign*31.9),cfg);
            expectedIncrement = command-deg2rad(turnSign*31.9);
            t.verifyEqual(double(extractdata(detail.current_increment_rad)), ...
                expectedIncrement,'AbsTol',1e-7);
            t.verifyEqual(double(extractdata(detail.next_increment_rad)),0,'AbsTol',1e-7);
            t.verifyEqual(double(extractdata(loss)),(.1/3.2)^2,'AbsTol',2e-7);
        end

        function requestsAreClippedBeforeCommandMapping(t)
            actor = fixtureActor(1,0);
            pairs = fixturePairs(2,-2,0,0);
            [loss,detail] = rl_td3_temporal_smoothness_loss(actor,pairs,fixtureConfig(),1);
            t.verifyEqual(double(extractdata(loss)),4,'AbsTol',1e-6);
            t.verifyEqual(double(extractdata(detail.current_increment_rad)), ...
                deg2rad(3.2),'AbsTol',1e-7);
        end

        function excludesTerminalsAndInvalidSuccessorsBeforeForward(t)
            actor = fixtureActor(1,0);
            pairs = fixturePairs([.1,NaN,NaN],[-.1,Inf,NaN],[0,0,0],[.32,0,0]);
            pairs.done = [false,true,false];
            pairs.pair_valid = [true,true,false];
            [loss,detail] = rl_td3_temporal_smoothness_loss(actor,pairs,fixtureConfig(),1);
            t.verifyEqual(double(extractdata(loss)),.04,'AbsTol',1e-7);
            t.verifyEqual(detail.pair_indices,1);
            t.verifyEqual(detail.pair_mask,[true,false,false]);
            t.verifyEqual(detail.num_pairs,1);
        end

        function allMaskedReturnsDifferentiableZero(t)
            actor = fixtureActor(1,0);
            pairs = fixturePairs(NaN,Inf,NaN,NaN);
            pairs.pair_valid = false;
            [loss,g,detail] = dlfeval(@lossGradient,actor,pairs,fixtureConfig(),1);
            t.verifyEqual(double(extractdata(loss)),0,'AbsTol',0);
            t.verifyEqual(gradientNorm(g),0,'AbsTol',0);
            t.verifyEqual(detail.num_pairs,0);
            t.verifyEmpty(detail.pair_indices);
        end

        function emptyBatchReturnsDifferentiableZero(t)
            actor = fixtureActor(1,0);
            pairs = fixturePairs([],[],[],[]);
            [loss,g,detail] = dlfeval(@lossGradient,actor,pairs,fixtureConfig(),1);
            t.verifyEqual(double(extractdata(loss)),0,'AbsTol',0);
            t.verifyEqual(gradientNorm(g),0,'AbsTol',0);
            t.verifyEqual(detail.num_pairs,0);
        end

        function zeroWeightAddsNeitherLossNorGradient(t)
            actor = fixtureActor(.4,.02);
            pairs = fixturePairs([.3,-.4],[-.2,.5],[0,0],[0,0]);
            [loss,g,detail] = dlfeval(@lossGradient,actor,pairs,fixtureConfig(),0);
            t.verifyGreaterThan(double(extractdata(detail.unweighted_loss)),0);
            t.verifyEqual(double(extractdata(loss)),0,'AbsTol',0);
            t.verifyEqual(gradientNorm(g),0,'AbsTol',0);
        end

        function bothActorEvaluationsDifferentiateAndMatchFiniteDifference(t)
            actor = fixtureActor(.4,.02);
            pairs = fixturePairs([.3,-.4],[-.2,.5],[0,0],[0,0]);
            cfg = fixtureConfig();
            [loss,g] = dlfeval(@lossGradient,actor,pairs,cfg,.7);
            weightGradient = parameterGradient(g,"Weights");
            biasGradient = parameterGradient(g,"Bias");
            numerical = weightFiniteDifference(actor,pairs,cfg,.7,1e-3);
            t.verifyEqual(double(extractdata(loss)),.7*.4^2*.53,'AbsTol',1e-7);
            t.verifyEqual(weightGradient(1),2*.7*.4*.53,'AbsTol',2e-6);
            t.verifyEqual(biasGradient,0,'AbsTol',2e-6);
            t.verifyEqual(weightGradient(1),numerical,'AbsTol',1e-4);
        end

        function saturatedCommandsHaveZeroLocalGradient(t)
            actor = fixtureActor(1,0);
            pairs = fixturePairs(.8,.8,31.9,32);
            [loss,g] = dlfeval(@lossGradient,actor,pairs,fixtureConfig(),1);
            t.verifyGreaterThan(double(extractdata(loss)),0);
            t.verifyEqual(gradientNorm(g),0,'AbsTol',0);
        end

        function evaluationDoesNotMutateActorOrPairs(t)
            actor = fixtureActor(.4,.02);
            pairs = fixturePairs(.3,-.2,0,0);
            beforeActor = actor;
            beforePairs = pairs;
            dlfeval(@lossGradient,actor,pairs,fixtureConfig(),1);
            t.verifyEqual(actor,beforeActor);
            t.verifyEqual(pairs,beforePairs);
        end

        function rejectsNonTrainingRole(t,forbiddenRole)
            pairs = fixturePairs(.1,-.1,0,0);
            pairs.role = forbiddenRole;
            t.verifyError(@() rl_td3_temporal_smoothness_loss( ...
                fixtureActor(1,0),pairs,fixtureConfig(),1),'PFCS:RLSmooth:Split');
        end

        function rejectsUndeclaredTruthField(t)
            pairs = fixturePairs(.1,-.1,0,0);
            pairs.Truth = 1;
            t.verifyError(@() rl_td3_temporal_smoothness_loss( ...
                fixtureActor(1,0),pairs,fixtureConfig(),1),'PFCS:RLSmooth:Fields');
        end

        function rejectsNonfiniteEligibleObservation(t)
            pairs = fixturePairs(NaN,-.1,0,0);
            t.verifyError(@() rl_td3_temporal_smoothness_loss( ...
                fixtureActor(1,0),pairs,fixtureConfig(),1),'PFCS:RLSmooth:Finite');
        end

        function rejectsBroadcastableButIncorrectMaskShape(t)
            pairs = fixturePairs([.1,.2],[-.1,-.2],[0,0],[0,0]);
            pairs.pair_valid = [true;true];
            t.verifyError(@() rl_td3_temporal_smoothness_loss( ...
                fixtureActor(1,0),pairs,fixtureConfig(),1),'PFCS:RLSmooth:Mask');
        end

        function rejectsOutOfRangeCommandHistory(t)
            pairs = fixturePairs(.1,-.1,33,0);
            t.verifyError(@() rl_td3_temporal_smoothness_loss( ...
                fixtureActor(1,0),pairs,fixtureConfig(),1),'PFCS:RLSmooth:History');
        end

        function rejectsNegativeWeight(t)
            pairs = fixturePairs(.1,-.1,0,0);
            t.verifyError(@() rl_td3_temporal_smoothness_loss( ...
                fixtureActor(1,0),pairs,fixtureConfig(),-1),'PFCS:RLSmooth:Weight');
        end
    end
end

function cfg = fixtureConfig()
cfg = struct('action_step_rad',deg2rad(3.2), ...
    'action_lower_rad',-deg2rad(32),'action_upper_rad',deg2rad(32));
end

function pairs = fixturePairs(current,next,previousDeg,nextPreviousDeg)
n = numel(current);
obs = zeros(12,n,'single');
successor = obs;
obs(1,:) = single(current);
successor(1,:) = single(next);
obs(8,:) = single(previousDeg/32);
successor(8,:) = single(nextPreviousDeg/32);
pairs = struct('role',"TRAIN",'obs',obs,'next',successor, ...
    'done',false(1,n),'pair_valid',true(1,n));
end

function actor = fixtureActor(gain,bias)
actor = dlnetwork([featureInputLayer(12,'Normalization','none','Name','obs')
    fullyConnectedLayer(1,'Name','output')]);
weights = zeros(1,12,'single');
weights(1) = single(gain);
iw = actor.Learnables.Parameter == "Weights";
ib = actor.Learnables.Parameter == "Bias";
actor.Learnables.Value{iw} = dlarray(weights);
actor.Learnables.Value{ib} = dlarray(single(bias));
end

function [loss,g,detail] = lossGradient(actor,pairs,cfg,weight)
[loss,detail] = rl_td3_temporal_smoothness_loss(actor,pairs,cfg,weight);
g = dlgradient(loss,actor.Learnables);
end

function value = parameterGradient(g,name)
value = double(extractdata(g.Value{g.Parameter == name}));
end

function value = gradientNorm(g)
values = cellfun(@(v) sum(double(extractdata(v)).^2,'all'),g.Value);
value = sqrt(sum(values));
end

function value = weightFiniteDifference(actor,pairs,cfg,weight,h)
iw = actor.Learnables.Parameter == "Weights";
weights = extractdata(actor.Learnables.Value{iw});
plus = actor;
minus = actor;
wp = weights;
wm = weights;
wp(1) = wp(1)+single(h);
wm(1) = wm(1)-single(h);
plus.Learnables.Value{iw} = dlarray(wp);
minus.Learnables.Value{iw} = dlarray(wm);
fp = rl_td3_temporal_smoothness_loss(plus,pairs,cfg,weight);
fm = rl_td3_temporal_smoothness_loss(minus,pairs,cfg,weight);
value = double(extractdata(fp-fm))/(2*h);
end
