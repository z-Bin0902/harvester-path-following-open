function report = verify_harvester_replay(outputFolder)
%VERIFY_HARVESTER_REPLAY Bounded data/UI validation; no simulation or training.
root=fileparts(fileparts(mfilename('fullpath'))); addpath(fullfile(root,'src'));
if ~isfolder(outputFolder), mkdir(outputFolder); end
report=struct('scenario_count',0,'trajectory_count',0,'max_pose_error_m',0, ...
    'max_sample_error',0,'sample_period_s',.2,'simulation_count',0,'training_count',0, ...
    'conclusion_allowed',false);
sources={};
for condition=1:4
    for pathIndex=1:4
        for speedIndex=1:3
            data=pfcs_replay_data(root,condition,pathIndex,speedIndex);
            for k=1:3
                tr=data.traces(k); s=tr.series;
                report.max_pose_error_m=max(report.max_pose_error_m,tr.pose_error_m);
                % Original samples are unchanged by the display sampler.
                indices=unique(round(linspace(1,numel(tr.t),7)));
                for ix=indices
                    f=pfcs_replay_frame(data,tr.t(ix));
                    discrepancy=max(abs([f(k).delta-s.truth.delta_rad(ix), ...
                        f(k).cp-[s.truth.control_point_x_m(ix) s.truth.control_point_y_m(ix)]]));
                    report.max_sample_error=max(report.max_sample_error,discrepancy);
                    assert(discrepancy<1e-9,'Native replay sample mismatch.');
                end
                ct=s.controller.t_s; ci=max(1,floor(numel(ct)/2));
                t=ct(ci)+.3*(ct(ci+1)-ct(ci));
                f=pfcs_replay_frame(data,t);
                assert(abs(f(k).command-s.controller.delta_cmd_rad(ci))<1e-12, ...
                    'Commands must hold between 5 Hz updates.');
                early=pfcs_replay_frame(data,data.start-10);
                late=pfcs_replay_frame(data,data.finish+10);
                assert(early(k).time==tr.t(1) && late(k).time==tr.t(end));
                assert(late(k).finished);
                assert(all(sign(f(k).rear_angles)==sign(f(k).delta))); 
                report.trajectory_count=report.trajectory_count+1;
            end
            sources=[sources data.source_files]; %#ok<AGROW>
            report.scenario_count=report.scenario_count+1;
        end
    end
end
report.source_files=unique(sources,'stable');
timersBefore=numel(timerfindall('Name','PFCS saved-result replay'));
app=PFCSReplayApp(root,4,4,3);
cleanup=onCleanup(@()delete(app));
app.seek(35);
app.snapshot(fullfile(outputFolder,'matlab_replay_app.png'));
app.play(); pause(1.2); app.pause(); state=app.playbackState();
assert(state.time>35 && ~state.playing && strcmp(state.timerRunning,'off'));
app.selectScenario(1,1,1); assert(isequal(app.Data.index,[1 1 1]));
app.seek(app.Data.finish+10); assert(app.Time==app.Data.finish);
app.selectScenario(4,4,3); app.seek(35);
report.ui_play_pause_seek_selection=true;
app.exportVideo(outputFolder);
reader=VideoReader(fullfile(outputFolder,'harvester_replay.mp4'));
assert(reader.Duration>0 && reader.Width>0 && reader.Height>0);
report.video_duration_s=reader.Duration;
report.video_size=[reader.Width reader.Height];
delete(app); clear cleanup;
assert(numel(timerfindall('Name','PFCS saved-result replay'))==timersBefore);
report.timer_cleanup=true; report.status='PASS';
save(fullfile(outputFolder,'verification.mat'),'report');
fid=fopen(fullfile(outputFolder,'verification.json'),'w','n','UTF-8');
fileCleanup=onCleanup(@()fclose(fid));
fprintf(fid,'%s',jsonencode(report,PrettyPrint=true));
disp(rmfield(report,'source_files'));
end
