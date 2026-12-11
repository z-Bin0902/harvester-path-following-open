classdef fusionTd3CollectionTest < matlab.unittest.TestCase
    properties
        Configuration
        Reference
    end
    methods (TestClassSetup)
        function configure(t)
            root=fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
            p=fullfile(root,'results','fusion_closed_loop_validation', ...
                'checks_20260921_213419_658','configuration.mat');
            loaded=load(p,'c');
            t.Configuration=fusion_td3_config(loaded.c.fusion);
            t.Reference=struct('path',loaded.c.path,'config',loaded.c.reference,'horizon',loaded.c.mpc.Np);
        end
    end
    methods (Test)
        function threeSamplesMakeTwoTransitions(t)
            [logs,id]=fixture(t.Configuration);
            c=fusion_td3_collect(logs,t.Reference,t.Configuration,id);
            t.verifyEqual(c.sample_count,3); t.verifyEqual(c.transition_count,2);
            t.verifyEqual(c.batch.time_s,[0,.2]); t.verifyEqual(c.batch.next_time_s,[.2,.4]);
            t.verifyEqual(c.batch.terminal,[false,false]);
            t.verifyEqual(c.batch.truncated,[false,true]);
            t.verifyEqual(c.records(2).meta.end_reason,"TIME_LIMIT");
        end
        function contextAndRewardUseSavedSensorControl(t)
            [logs,id]=fixture(t.Configuration);
            c=fusion_td3_collect(logs,t.Reference,t.Configuration,id);
            t.verifyEqual(c.contexts(1:10,:),logs.trace.values(:,31:40).','AbsTol',1e-12);
            t.verifyEqual(c.contexts(15,:),logs.sensor.values(:,5).'/2,'AbsTol',1e-12);
            t.verifyEqual(c.contexts(20,:),(60-logs.controller.values(:,3).')/60,'AbsTol',1e-12);
            t.verifyEqual(c.records(1).reward,-2*.3^2,'AbsTol',1e-12);
            t.verifyEqual(c.records(2).reward,-2*.2^2,'AbsTol',1e-12);
        end
        function matchingDuplicateOutputsDoNotAddExperience(t)
            [logs,id]=fixture(t.Configuration); logs=duplicateFirst(logs,false);
            c=fusion_td3_collect(logs,t.Reference,t.Configuration,id);
            t.verifyEqual(c.transition_count,2);
        end
        function conflictingDuplicatesRejected(t)
            [logs,id]=fixture(t.Configuration); logs=duplicateFirst(logs,true);
            t.verifyError(@() fusion_td3_collect(logs,t.Reference,t.Configuration,id), ...
                'PFCS:FusionCollect:Duplicate');
        end
        function missingIntervalRejected(t)
            [logs,id]=fixture(t.Configuration);
            logs.trace.t=logs.trace.t([1,3]); logs.trace.values=logs.trace.values([1,3],:);
            t.verifyError(@() fusion_td3_collect(logs,t.Reference,t.Configuration,id),'PFCS:FusionCollect:Clock');
        end
        function shiftedSensorTimeRejected(t)
            [logs,id]=fixture(t.Configuration); logs.sensor.t=logs.sensor.t+.01;
            t.verifyError(@() fusion_td3_collect(logs,t.Reference,t.Configuration,id),'PFCS:FusionCollect:Alignment');
        end
        function truthInputRejected(t)
            [logs,id]=fixture(t.Configuration); logs.truth=ones(3,43);
            t.verifyError(@() fusion_td3_collect(logs,t.Reference,t.Configuration,id),'PFCS:FusionCollect:Fields');
        end
        function wrongAppliedCommandRejected(t)
            [logs,id]=fixture(t.Configuration); logs.applied.values(2)=.01;
            t.verifyError(@() fusion_td3_collect(logs,t.Reference,t.Configuration,id),'PFCS:FusionCollect:Applied');
        end
        function changedHistoryRejected(t)
            [logs,id]=fixture(t.Configuration); logs.trace.values(3,39)=0;
            t.verifyError(@() fusion_td3_collect(logs,t.Reference,t.Configuration,id),'PFCS:FusionCollect:History');
        end
        function faultRejected(t)
            [logs,id]=fixture(t.Configuration); logs.controller.values(2,10)=1;
            t.verifyError(@() fusion_td3_collect(logs,t.Reference,t.Configuration,id),'PFCS:FusionCollect:Fault');
        end
        function timeLimitCannotBeRelabeledPathEnd(t)
            [logs,id]=fixture(t.Configuration); id.end_reason="PATH_END";
            t.verifyError(@() fusion_td3_collect(logs,t.Reference,t.Configuration,id),'PFCS:FusionCollect:EndReason');
        end
        function collectionCannotEnterSyntheticLearningBatch(t)
            [logs,id]=fixture(t.Configuration);
            c=fusion_td3_collect(logs,t.Reference,t.Configuration,id);
            t.verifyError(@() fusion_td3_transition("batch",c.records,t.Configuration),'PFCS:FusionTD3:DataRole');
            t.verifyError(@() fusion_td3_transition("validate_batch",c.batch,t.Configuration),'PFCS:FusionTD3:DataRole');
        end
        function syntheticBuildStillWorks(t)
            [logs,id]=fixture(t.Configuration);
            c=fusion_td3_collect(logs,t.Reference,t.Configuration,id); r=c.records(1);
            r.meta.data_role="SYNTHETIC_INTERFACE_TEST";
            synthetic=fusion_td3_transition("build",r.before,r.after,r.action,r.meta,t.Configuration);
            b=fusion_td3_transition("batch",synthetic,t.Configuration);
            t.verifyEqual(b.schema,"PFCS_FUSION_TD3_BATCH_V1");
            t.verifyEqual(b.reward,r.reward,'AbsTol',1e-12);
        end
        function replayRoundTripPreservesRecords(t)
            [pool,c]=populated(t.Configuration,t.Reference);
            b=fusion_td3_replay("read",pool,[2,1],t.Configuration);
            t.verifyEqual(b.reward,c.batch.reward([2,1]));
            t.verifyEqual(b.transition_keys,c.batch.transition_keys([2,1]));
            t.verifyEqual(pool.count,2); t.verifyFalse(pool.conclusion_allowed);
        end
        function duplicateInsertionRejected(t)
            [pool,c]=populated(t.Configuration,t.Reference);
            t.verifyError(@() fusion_td3_replay("append",pool,c.records,t.Configuration),'PFCS:FusionReplay:Duplicate');
        end
        function replayDoesNotOverwriteAtCapacity(t)
            [pool,c]=populated(t.Configuration,t.Reference); pool.capacity=2;
            records=c.records; records=anotherEpisode(records);
            t.verifyError(@() fusion_td3_replay("append",pool,records,t.Configuration),'PFCS:FusionReplay:Capacity');
        end
        function validationRecordsRejected(t)
            [pool,c]=populated(t.Configuration,t.Reference); records=c.records;
            records(1).meta.data_role="VALIDATION";
            t.verifyError(@() fusion_td3_replay("append",pool,records,t.Configuration),'PFCS:FusionTD3:DataRole');
        end
        function modifiedRewardRejected(t)
            [pool,~]=populated(t.Configuration,t.Reference); pool.records(1).reward=0;
            t.verifyError(@() fusion_td3_replay("read",pool,1,t.Configuration),'PFCS:FusionTD3:RecordTampered');
        end
        function sameTimesAcrossDistinctEpisodesRemainDistinct(t)
            [pool,c]=populated(t.Configuration,t.Reference); records=anotherEpisode(c.records);
            pool=fusion_td3_replay("append",pool,records,t.Configuration);
            b=fusion_td3_replay("read",pool,1:4,t.Configuration);
            t.verifyEqual(pool.count,4); t.verifyEqual(numel(unique(b.transition_keys)),4);
        end
    end
end

function [logs,id]=fixture(cfg)
time=(0:.2:.4).'; n=numel(time);
sensor=zeros(n,12); sensor(:,1)=1; sensor(:,5)=1.25; sensor(:,8)=[0;.0002;.0006];
control=zeros(n,30); control(:,1)=[.4;.3;.2]; control(:,3)=[2;2.25;2.5];
control(:,5)=1; control(:,7)=1; control(:,11)=1;
command=[0;.001;.002]; prior=[0;0;.001]; control(:,13)=command;
trace=zeros(n,40); trace(:,1)=5101; trace(:,2)=time; trace(:,3)=(0:2).';
trace(:,4)=command; trace(:,8:9)=.2; trace(:,11)=command;
trace(:,12)=prior; trace(:,13)=command; trace(:,16:17)=1;
trace(:,23:26)=repmat(cfg.fusion.theta_center.',n,1);
trace(:,31)=control(:,1)/cfg.fusion.state_scale(1);
trace(:,39)=prior/cfg.fusion.history_scale_rad;
trace(:,40)=[0;0;0];
logs.sensor=struct('t',time,'values',sensor);
logs.controller=struct('t',time,'values',control);
logs.trace=struct('t',time,'values',trace);
logs.applied=struct('t',time,'values',command);
id=struct('source_id',"SYNTHETIC_LOG_FIXTURE",'episode_id',"positive", ...
    'policy_version',"ZERO_ACTOR_TEST",'end_reason',"TIME_LIMIT");
end

function logs=duplicateFirst(logs,conflict)
names=fieldnames(logs);
for k=1:numel(names)
    a=logs.(names{k}); a.t=a.t([1,1,2,3]); a.values=a.values([1,1,2,3],:);
    logs.(names{k})=a;
end
if conflict, logs.trace.values(2,4)=.01; end
end

function [pool,c]=populated(cfg,reference)
[logs,id]=fixture(cfg); c=fusion_td3_collect(logs,reference,cfg,id);
pool=fusion_td3_replay("init",80);
pool=fusion_td3_replay("append",pool,c.records,cfg);
end

function records=anotherEpisode(records)
for k=1:numel(records), records(k).meta.episode_id="negative"; end
end
