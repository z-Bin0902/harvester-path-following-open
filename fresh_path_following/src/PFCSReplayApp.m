classdef PFCSReplayApp < handle
    %PFCSREPLAYAPP MATLAB-native replay of saved, independent controllers.
    properties (SetAccess=private)
        Figure matlab.ui.Figure
        Data struct
        Time double = 0
    end
    properties (Access=private)
        Root char
        Condition matlab.ui.control.DropDown
        Path matlab.ui.control.DropDown
        Speed matlab.ui.control.DropDown
        Rate matlab.ui.control.DropDown
        Follow matlab.ui.control.CheckBox
        PlayButton matlab.ui.control.Button
        Slider matlab.ui.control.Slider
        Status matlab.ui.control.Label
        Heading matlab.ui.control.Label
        TrackAxes = gobjects(1,3)
        SignalAxes = gobjects(1,6)
        Vehicles cell = cell(1,3)
        Trails = gobjects(1,3)
        Cursors = gobjects(1,6)
        Clock = []
        LastTick
        IsPlaying logical = false
        IsDeleting logical = false
    end
    methods
        function app = PFCSReplayApp(root,condition,pathIndex,speedIndex)
            if nargin<2, condition=4; end
            if nargin<3, pathIndex=4; end
            if nargin<4, speedIndex=3; end
            app.Root = char(root);
            app.createComponents();
            try
                app.selectScenario(condition,pathIndex,speedIndex);
                app.Clock = timer('ExecutionMode','fixedSpacing','Period',.05, ...
                    'BusyMode','drop','Name','PFCS saved-result replay', ...
                    'TimerFcn',@(~,~)app.tick(), ...
                    'ErrorFcn',@(~,~)app.pause());
                app.Figure.Visible = 'on';
            catch exception
                delete(app);
                rethrow(exception);
            end
        end
        function selectScenario(app,condition,pathIndex,speedIndex)
            app.pause();
            app.Status.Text = '正在读取已有记录，不运行仿真…'; drawnow;
            candidate = pfcs_replay_data(app.Root,condition,pathIndex,speedIndex);
            app.Data = candidate;
            app.Condition.Value=condition; app.Path.Value=pathIndex;
            app.Speed.Value=speedIndex;
            app.Slider.Limits=[app.Data.start app.Data.finish];
            app.Slider.MajorTicks=linspace(app.Data.start,app.Data.finish,6);
            app.Slider.MajorTickLabels=compose('%.0f s',app.Slider.MajorTicks);
            app.Heading.Text = sprintf('%s  |  %s  |  %.2g m/s  ·  原始控制频率 5 Hz  ·  已有探索性记录，非盲测', ...
                app.Data.condition,app.Data.path,app.Data.speed);
            app.buildPlots();
            app.seek(app.Data.start);
        end
        function seek(app,time)
            app.pause();
            app.render(time,true);
        end
        function play(app)
            if isempty(app.Clock) || ~isvalid(app.Clock), return; end
            if app.Time>=app.Data.finish, app.render(app.Data.start,true); end
            if ~app.IsPlaying
                app.IsPlaying=true; app.PlayButton.Text='暂停';
                app.LastTick=tic; start(app.Clock);
            end
        end
        function pause(app)
            app.IsPlaying=false;
            if ~isempty(app.Clock) && isvalid(app.Clock), stop(app.Clock); end
            if ~isempty(app.PlayButton) && isvalid(app.PlayButton)
                app.PlayButton.Text='播放';
            end
        end
        function snapshot(app,file)
            app.pause(); drawnow;
            exportapp(app.Figure,file);
        end
        function exportVideo(app,folder)
            app.pause();
            if nargin<2, folder=app.newExportFolder(); end
            app.Status.Text='正在导出当前场景动画，原始结果保持只读…'; drawnow;
            pfcs_export_replay(app.Data,folder,str2double(app.Rate.Value));
            app.Status.Text=['已导出：' char(folder)];
        end
        function state = playbackState(app)
            state = struct('time',app.Time,'playing',app.IsPlaying, ...
                'index',app.Data.index,'timerRunning',app.Clock.Running);
        end
        function delete(app)
            if app.IsDeleting, return; end
            app.IsDeleting=true;
            if ~isempty(app.Clock) && isvalid(app.Clock)
                stop(app.Clock); delete(app.Clock);
            end
            if ~isempty(app.Figure) && isvalid(app.Figure)
                app.Figure.CloseRequestFcn=[];
                delete(app.Figure);
            end
        end
    end
    methods (Access=private)
        function createComponents(app)
            app.Figure=uifigure('Name','收获机路径跟踪 · 已有结果动画回放', ...
                'Position',[30 40 1480 990],'Visible','off', ...
                'CloseRequestFcn',@(~,~)delete(app),'Color',[.96 .97 .98]);
            % Figure UserData also retains the handle when entry has no output.
            app.Figure.UserData=app;
            grid=uigridlayout(app.Figure,[7 3]);
            grid.RowHeight={34,25,'2x','1x','1x',50,25};
            grid.ColumnWidth={'1x','1x','1x'};
            bar=uigridlayout(grid,[1 10]); bar.Layout.Row=1; bar.Layout.Column=[1 3];
            bar.Padding=[0 0 0 0];
            bar.ColumnWidth={210,110,105,70,70,85,105,'1x',100,105};
            app.Condition=uidropdown(bar,'Items', ...
                {'空载基准','固定参数失配','时变参数失配','时变失配 + 侧向扰动'}, ...
                'ItemsData',1:4,'ValueChangedFcn',@(~,~)app.changeSelection());
            app.Path=uidropdown(bar,'Items',{'直线','左弯','右弯','双 Ω'}, ...
                'ItemsData',1:4,'ValueChangedFcn',@(~,~)app.changeSelection());
            app.Speed=uidropdown(bar,'Items',{'0.8 m/s','1.25 m/s','2.0 m/s'}, ...
                'ItemsData',1:3,'ValueChangedFcn',@(~,~)app.changeSelection());
            app.PlayButton=uibutton(bar,'Text','播放','ButtonPushedFcn',@(~,~)app.toggle());
            uibutton(bar,'Text','回到起点','ButtonPushedFcn',@(~,~)app.seek(app.Data.start));
            app.Rate=uidropdown(bar,'Items',{'0.5×','1×','2×','4×','8×'}, ...
                'ItemsData',{'0.5','1','2','4','8'},'Value','4');
            app.Follow=uicheckbox(bar,'Text','镜头跟随','Value',true, ...
                'ValueChangedFcn',@(~,~)app.render(app.Time,true));
            uilabel(bar,'Text','等比例俯视 · 后轮转向','HorizontalAlignment','center');
            uibutton(bar,'Text','保存画面','ButtonPushedFcn',@(~,~)app.saveSnapshot());
            uibutton(bar,'Text','导出动画','ButtonPushedFcn',@(~,~)app.saveVideo());
            app.Heading=uilabel(grid,'FontWeight','bold','FontSize',14);
            app.Heading.Layout.Row=2; app.Heading.Layout.Column=[1 3];
            for k=1:3
                ax=uiaxes(grid); ax.Layout.Row=3; ax.Layout.Column=k;
                app.TrackAxes(k)=ax;
            end
            for j=1:6
                ax=uiaxes(grid); ax.Layout.Row=4+floor((j-1)/3);
                ax.Layout.Column=mod(j-1,3)+1; app.SignalAxes(j)=ax;
            end
            app.Slider=uislider(grid,'ValueChangingFcn',@(~,e)app.scrub(e.Value), ...
                'ValueChangedFcn',@(~,e)app.seek(e.Value));
            app.Slider.Layout.Row=6; app.Slider.Layout.Column=[1 3];
            app.Status=uilabel(grid,'FontSize',12);
            app.Status.Layout.Row=7; app.Status.Layout.Column=[1 3];
        end
        function changeSelection(app)
            oldIndex=app.Data.index;
            try
                app.selectScenario(app.Condition.Value,app.Path.Value,app.Speed.Value);
            catch exception
                app.Condition.Value=oldIndex(1); app.Path.Value=oldIndex(2);
                app.Speed.Value=oldIndex(3);
                app.Status.Text='读取失败；未替换当前场景。';
                uialert(app.Figure,exception.message,'无法读取保存结果');
            end
        end
        function buildPlots(app)
            data=app.Data; initial=pfcs_replay_frame(data,data.start);
            for k=1:3
                ax=app.TrackAxes(k); cla(ax); hold(ax,'on'); grid(ax,'on');
                s=data.traces(k).series;
                plot(ax,s.reference.x_m,s.reference.y_m,'--','Color',[.50 .54 .59]);
                app.Trails(k)=plot(ax,nan,nan,'Color',data.colors(k,:),'LineWidth',1.5);
                app.Vehicles{k}=pfcs_replay_vehicle(ax,initial(k),data.colors(k,:),data.geometry);
                xlabel(ax,'X / m'); ylabel(ax,'Y / m'); axis(ax,'equal');
                ax.FontSize=11;
            end
            labels={'横向误差 / m','航向误差 / °','转向命令 / °（5 Hz 保持）', ...
                '实际转角 / °','实际转角速率 / (°/s)','载荷 / kg'};
            for j=1:6
                ax=app.SignalAxes(j); cla(ax); hold(ax,'on'); grid(ax,'on');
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
                    args={'Color',data.colors(k,:),'LineWidth',1,'DisplayName',data.names{k}};
                    if j==3, stairs(ax,t,y,args{:}); else, plot(ax,t,y,args{:}); end
                end
                title(ax,labels{j}); xlabel(ax,'时间 / s');
                xlim(ax,[data.start data.finish]); ax.FontSize=10;
                app.Cursors(j)=xline(ax,data.start,'-','Color',[.20 .20 .25], ...
                    'HandleVisibility','off','LineWidth',1.2);
                if j==1, legend(ax,'Location','northeast','FontSize',9); end
            end
        end
        function render(app,time,updateSlider)
            app.Time=min(max(time,app.Data.start),app.Data.finish);
            frames=pfcs_replay_frame(app.Data,app.Time);
            ref=app.Data.traces(1).series.reference;
            allX=ref.x_m(:); allY=ref.y_m(:);
            for k=1:3
                f=frames(k); s=app.Data.traces(k).series; ax=app.TrackAxes(k);
                ix=1:f.trailIndex;
                set(app.Trails(k),'XData',[s.truth.control_point_x_m(ix);f.cp(1)], ...
                    'YData',[s.truth.control_point_y_m(ix);f.cp(2)]);
                app.Vehicles{k}=pfcs_replay_vehicle(ax,f,app.Data.colors(k,:), ...
                    app.Data.geometry,app.Vehicles{k});
                if app.Follow.Value
                    xlim(ax,f.cp(1)+[-10 10]); ylim(ax,f.cp(2)+[-9 9]);
                else
                    xlim(ax,[min(allX)-7 max(allX)+7]); ylim(ax,[min(allY)-7 max(allY)+7]);
                end
                state=''; if f.finished, state=' · 已结束'; end
                title(ax,{sprintf('%s%s',app.Data.names{k},state), ...
                    sprintf('e_y %+.3f m  |  实际转角 %+.1f°  |  F_y %+.0f N', ...
                    f.ey,rad2deg(f.delta),f.force)},'Color',app.Data.colors(k,:),'FontSize',11);
            end
            for j=1:6, app.Cursors(j).Value=app.Time; end
            if updateSlider, app.Slider.Value=app.Time; end
            app.Status.Text=sprintf(['t = %.2f / %.2f s  ·  空心点：跟踪控制点；虚线：参考路径；紫箭头：侧向外力' ...
                '  ·  外形示意，姿态插值仅用于播放'],app.Time,app.Data.finish);
            drawnow limitrate;
        end
        function scrub(app,time)
            app.pause(); app.render(time,false);
        end
        function toggle(app)
            if app.IsPlaying, app.pause(); else, app.play(); end
        end
        function tick(app)
            elapsed=toc(app.LastTick); app.LastTick=tic;
            app.render(app.Time+elapsed*str2double(app.Rate.Value),true);
            if app.Time>=app.Data.finish, app.pause(); end
        end
        function folder=newExportFolder(app)
            folder=fullfile(app.Root,'results','animation_replay', ...
                ['replay_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
            mkdir(folder);
        end
        function saveSnapshot(app)
            try
                folder=app.newExportFolder(); file=fullfile(folder,'replay_snapshot.png');
                app.snapshot(file); app.Status.Text=['画面已保存：' file];
            catch exception
                uialert(app.Figure,exception.message,'保存画面失败');
            end
        end
        function saveVideo(app)
            try
                app.exportVideo();
            catch exception
                uialert(app.Figure,exception.message,'导出动画失败');
            end
        end
    end
end
