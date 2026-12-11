function files = pfcs_export_replay(data,folder,playbackRate)
%PFCS_EXPORT_REPLAY Export saved-result animation using native MATLAB graphics.
% No controller/Plant invocation. Frames are sampled at video time only;
% all performance plots retain their original native samples.
if nargin<3, playbackRate=8; end
validateattributes(playbackRate,{'numeric'},{'scalar','finite','positive'});
if ~isfolder(folder), mkdir(folder); end
files.video=fullfile(folder,'harvester_replay.mp4');
files.snapshot=fullfile(folder,'harvester_replay.png');
files.manifest=fullfile(folder,'replay_sources.mat');
assert(~isfile(files.video) && ~isfile(files.snapshot) && ~isfile(files.manifest), ...
    'PFCS:Replay:ExportExists','Export into a new folder; existing files are protected.');
fig=figure('Name','收获机回放导出','Position',[40 70 1440 860], ...
    'Color','w','MenuBar','none','ToolBar','none','NumberTitle','off');
cleanup=onCleanup(@()delete(fig));
layout=tiledlayout(fig,3,3,'TileSpacing','compact','Padding','compact');
ax=gobjects(1,3); trail=gobjects(1,3); vehicle=cell(1,3);
cursor=gobjects(1,6); initial=pfcs_replay_frame(data,data.start);
for k=1:3
    ax(k)=nexttile(layout,k); hold(ax(k),'on'); grid(ax(k),'on');
    s=data.traces(k).series;
    plot(ax(k),s.reference.x_m,s.reference.y_m,'--','Color',[.55 .58 .63]);
    trail(k)=plot(ax(k),nan,nan,'Color',data.colors(k,:),'LineWidth',1.4);
    vehicle{k}=pfcs_replay_vehicle(ax(k),initial(k),data.colors(k,:),data.geometry);
    axis(ax(k),'equal'); xlabel(ax(k),'X / m'); ylabel(ax(k),'Y / m');
end
labels={'横向误差 / m','航向误差 / °','转向命令 / °（5 Hz 保持）', ...
    '实际转角 / °','实际转角速率 / (°/s)','载荷 / kg'};
for j=1:6
    signal=nexttile(layout,j+3); hold(signal,'on'); grid(signal,'on');
    for k=1:3
        tr=data.traces(k); s=tr.series;
        switch j
            case 1, t=s.controller.t_s; y=s.controller.ey_truth_m;
            case 2, t=s.controller.t_s; y=rad2deg(s.controller.epsi_truth_rad);
            case 3, t=s.controller.t_s; y=rad2deg(s.controller.delta_cmd_rad);
            case 4, t=tr.t; y=rad2deg(s.truth.delta_rad);
            case 5, t=tr.t; y=rad2deg(s.truth.delta_dot_rad_s);
            case 6, t=tr.t; y=tr.payload;
        end
        args={'Color',data.colors(k,:),'DisplayName',data.names{k},'LineWidth',1};
        if j==3, stairs(signal,t,y,args{:}); else, plot(signal,t,y,args{:}); end
    end
    cursor(j)=xline(signal,data.start,'Color',[.15 .15 .20],'HandleVisibility','off');
    xlim(signal,[data.start data.finish]); title(signal,labels{j}); xlabel(signal,'时间 / s');
    if j==1, legend(signal,'Location','northeast','FontSize',8); end
end
footer='等比例俯视，外形示意；原始姿态/转角；参考路径虚线，实际轨迹实线；紫箭头为侧向外力。已有探索性结果，非盲测。';
xlabel(layout,footer,'FontSize',10);
video=VideoWriter(files.video,'MPEG-4'); video.FrameRate=12; video.Quality=92;
open(video); closeVideo=onCleanup(@()close(video));
times=data.start:playbackRate/video.FrameRate:data.finish;
if times(end)<data.finish, times(end+1)=data.finish; end
for i=1:numel(times)
    frames=pfcs_replay_frame(data,times(i));
    for k=1:3
        f=frames(k); s=data.traces(k).series; ix=1:f.trailIndex;
        set(trail(k),'XData',[s.truth.control_point_x_m(ix);f.cp(1)], ...
            'YData',[s.truth.control_point_y_m(ix);f.cp(2)]);
        vehicle{k}=pfcs_replay_vehicle(ax(k),f,data.colors(k,:),data.geometry,vehicle{k});
        xlim(ax(k),f.cp(1)+[-9 9]); ylim(ax(k),f.cp(2)+[-8 8]);
        state=''; if f.finished, state=' · 已结束'; end
        title(ax(k),{[data.names{k} state],sprintf('e_y %+.3f m | δ %+.1f° | F_y %+.0f N', ...
            f.ey,rad2deg(f.delta),f.force)},'Color',data.colors(k,:),'FontSize',11);
    end
    for j=1:6, cursor(j).Value=times(i); end
    title(layout,sprintf('%s  |  %s  |  %.2g m/s  |  t = %.1f / %.1f s  |  %.1f×', ...
        data.condition,data.path,data.speed,times(i),data.finish,playbackRate),'FontSize',16);
    drawnow;
    videoFrame=getframe(fig);
    writeVideo(video,videoFrame);
    if i==round(numel(times)*.35), imwrite(videoFrame.cdata,files.snapshot); end
end
clear closeVideo;
manifest=struct('source_files',{data.source_files},'scenario_index',data.index, ...
    'condition',data.condition,'path',data.path,'speed_m_s',data.speed, ...
    'playback_rate',playbackRate,'video_fps',12,'frame_count',numel(times), ...
    'simulation_count',0,'training_count',0,'conclusion_allowed',false, ...
    'pose_interpolation','linear, unwrapped yaw', ...
    'command_interpolation','zero-order hold', ...
    'per_controller_end','freeze at own final scoring sample');
save(files.manifest,'manifest');
end
