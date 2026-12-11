function g1_analyze(root,out)
%G1_ANALYZE Read-only analysis of docs/PLANT_STEER_STALL_G1_PROTOCOL.md: Plant steering chain, whole-vehicle
% freeze, validity/implicit closure and solver steps around the 47.35 s steering stall, plus a fine-step replay of
% the steering chain rewritten from the Plant equations (the Plant file is neither called nor changed).
root=char(root); out=char(out); R=fullfile(root,'results');
addpath(root);
if ~isfolder(out), mkdir(out); end
P=init_pfcs18_params(); p=P.plant;
need={'steerWn','steerZeta','deltaRateMax','deltaMax','hysteresisRate','hysteresisHalfWidth','projectionTolerance'};
assert(all(isfield(p,need)),'PFCS:G1:Params','Plant steering parameters missing.');
runs={'C1_mp5h_k3',fullfile(R,'mpc_confirm_c1_20261028','matrix','mp5h_k3_s16','run.mat'),true; ...
    'E1_target',fullfile(R,'mhe_mpc_fix_e1_20261104','target','run.mat'),true; ...
    'F1_rerun',fullfile(R,'mhe_mpc_fix_f1_20261104','rerun_mp5h_k3_s16','run.mat'),true; ...
    'E2_hold_wn',fullfile(R,'mhe_mpc_diag_e2_20261104','hold_wn','run.mat'),false; ...
    'C1_f_k3',fullfile(R,'mpc_confirm_c1_20261028','matrix','f_k3_s16','run.mat'),false; ...
    'C1_mp5h_k2',fullfile(R,'mpc_confirm_c1_20261028','matrix','mp5h_k2_s16','run.mat'),false};
W=[47.0 47.8]; S=[47.30 47.60];
res=struct('conclusion_allowed',false,'params',struct('steerWn',p.steerWn,'steerZeta',p.steerZeta, ...
    'deltaRateMax_degps',rad2deg(p.deltaRateMax),'hysteresisRate',p.hysteresisRate, ...
    'hysteresisHalfWidth_deg',rad2deg(p.hysteresisHalfWidth)));
keep=struct();
for i=1:size(runs,1)
    z=load(runs{i,2},'r'); r=z.r;
    [t,iu]=unique(r.logs.truth.t,'last'); v=r.logs.truth.values(iu,:);
    m=find(t>=W(1)-0.05 & t<=W(2)+0.05);
    t=t(m); v=v(m,:);
    [ta,ia]=unique(r.logs.applied.t,'last'); ua=r.logs.applied.values(ia,1);
    u=interp1(ta,ua,t,'previous','extrap');
    d=v(:,7); dd=v(:,8); zh=v(:,34); X=v(:,1); Y=v(:,2); ps=v(:,3); vx=v(:,4); vy=v(:,5);
    dt=diff(t); mid=(t(1:end-1)+t(2:end))/2; a=@(x)(x(1:end-1)+x(2:end))/2;
    % 1. equation consistency on difference quotients
    ddd=diff(dd)./dt; eq=steerAcc(a(d),a(dd),a(zh),p);
    zhd=diff(zh)./dt; eqz=zhRate(a(u),a(zh),p);
    dRate=diff(d)./dt; aDD=a(dd);
    % 2. whole-vehicle freeze check
    Xd=diff(X)./dt; Yd=diff(Y)./dt;
    Xk=a(vx).*cos(a(ps))-a(vy).*sin(a(ps)); Yk=a(vx).*sin(a(ps))+a(vy).*cos(a(ps));
    kin=hypot(Xd-Xk,Yd-Yk)./max(hypot(Xk,Yk),1e-6);
    w=mid>=W(1) & mid<=W(2); s=mid>=S(1) & mid<=S(2); ws=t>=W(1) & t<=W(2); ss=t>=S(1) & t<=S(2);
    % 5. fine-step replay of the steering chain from the recorded state at the window start
    k0=find(t>=W(1),1); [tr,xr]=replay(t(k0),[d(k0);dd(k0);zh(k0)],W(2),ta,ua,p);
    rd=interp1(tr,xr(:,2),t(ws)); rdd=interp1(tr,xr(:,1),t(ws));
    sr=tr>=S(1) & tr<=S(2);
    q=struct('stall_run',runs{i,3},'samples',sum(ws), ...
        'logged_rate_min_in_stall_window_degps',rad2deg(min(dd(ss))), ...
        'logged_rate_min_at_s',pick(t(ss),dd(ss)), ...
        'replay_rate_min_in_stall_window_degps',rad2deg(min(xr(sr,2))), ...
        'replay_vs_log_delta_max_deg',rad2deg(max(abs(rdd-d(ws)))), ...
        'replay_vs_log_rate_max_degps',rad2deg(max(abs(rd-dd(ws)))), ...
        'eq_delta_acc_resid_max_degps2',rad2deg(max(abs(ddd(w)-eq(w)))), ...
        'eq_delta_acc_resid_max_at_s',pick(mid(w),-abs(ddd(w)-eq(w))), ...
        'eq_delta_acc_resid_max_in_stall_degps2',rad2deg(max(abs(ddd(s)-eq(s)))), ...
        'eq_zh_rate_resid_max_degps',rad2deg(max(abs(zhd(w)-eqz(w)))), ...
        'eq_delta_rate_resid_max_degps',rad2deg(max(abs(dRate(w)-aDD(w)))), ...
        'kinematic_rel_resid_max',max(kin(w)),'kinematic_rel_resid_max_at_s',pick(mid(w),-kin(w)), ...
        'kinematic_rel_resid_max_in_stall',max(kin(s)), ...
        'valid_min',min(v(ws,31)),'implicit_resid_max',max(abs(v(ws,32))),'implicit_iter_max',max(v(ws,33)), ...
        'implicit_iter_max_in_stall',max(v(ss,33)),'implicit_iter_median',median(v(ws,33)), ...
        'step_min_s',min(dt(w)),'step_median_s',median(dt(w)),'step_min_at_s',pick(mid(w),dt(w)), ...
        'steps_below_1ms_in_stall',sum(dt(s)<1e-3));
    res.runs.(runs{i,1})=q;
    T=table(t(ws),rad2deg(u(ws)),rad2deg(zh(ws)),rad2deg(d(ws)),rad2deg(dd(ws)),rdd*180/pi,rd*180/pi, ...
        v(ws,31),v(ws,32),v(ws,33),'VariableNames',{'t_s','cmd_deg','zh_deg','delta_deg','rate_degps', ...
        'replay_delta_deg','replay_rate_degps','valid','implicit_resid','implicit_iter'});
    writetable(T,fullfile(out,['window_' runs{i,1} '.csv']));
    keep.(runs{i,1})=struct('t',t,'u',u,'zh',zh,'dd',dd,'mid',mid,'eqres',ddd-eq,'kin',kin,'iter',v(:,33), ...
        'dt',dt,'tr',tr,'xr',xr,'stall',runs{i,3});
end
res.classification=classify(res.runs);
fid=fopen(fullfile(out,'analysis.json'),'w'); fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);
plots(keep,out,S);
fprintf('G1_FINISH class=%s\n',res.classification.class);
end

function acc=steerAcc(d,dd,zh,p)
acc=p.steerWn^2*(zh-d)-2*p.steerZeta*p.steerWn*dd;
tol=p.projectionTolerance;
acc(dd>=p.deltaRateMax-tol & acc>0)=0; acc(dd<=-p.deltaRateMax+tol & acc<0)=0;
end

function r=zhRate(u,zh,p)
e=u-zh; r=p.hysteresisRate*sign(e).*max(abs(e)-p.hysteresisHalfWidth,0);
end

function [tr,xr]=replay(t0,x0,t1,ta,ua,p)
% RK4, 1e-4 s, state [delta; deltaRate; zh], command zero-order held from the applied log, Plant clamps applied.
h=1e-4; n=round((t1-t0)/h); tr=t0+(0:n)'*h; xr=zeros(n+1,3); xr(1,:)=x0'; x=x0;
f=@(tt,x)[min(max(x(2),-p.deltaRateMax),p.deltaRateMax); ...
    steerAcc(x(1),min(max(x(2),-p.deltaRateMax),p.deltaRateMax),x(3),p); ...
    zhRate(interp1(ta,ua,tt,'previous','extrap'),x(3),p)];
for k=1:n
    tk=tr(k); k1=f(tk,x); k2=f(tk+h/2,x+h/2*k1); k3=f(tk+h/2,x+h/2*k2); k4=f(tk+h,x+h*k3);
    x=x+h/6*(k1+2*k2+2*k3+k4);
    x(2)=min(max(x(2),-p.deltaRateMax),p.deltaRateMax); x(1)=min(max(x(1),-p.deltaMax),p.deltaMax);
    x(3)=min(max(x(3),-p.deltaMax),p.deltaMax);
    xr(k+1,:)=x';
end
xr=xr(:,[1 2 3]);
end

function v=pick(t,x)
if isempty(x), v=NaN; return; end
[~,i]=min(x); v=t(i);
end

function c=classify(q)
st={'C1_mp5h_k3','E1_target','F1_rerun'}; ok={'E2_hold_wn','C1_f_k3','C1_mp5h_k2'};
g=@(names,f)cellfun(@(n)q.(n).(f),names);
loggedStall=all(g(st,'logged_rate_min_in_stall_window_degps')<5);
replayStall=all(g(st,'replay_rate_min_in_stall_window_degps')<5);
eqStall=max(g(st,'eq_delta_acc_resid_max_in_stall_degps2')); eqOk=max(g(ok,'eq_delta_acc_resid_max_degps2'));
kinStall=max(g(st,'kinematic_rel_resid_max_in_stall')); kinOk=max(g(ok,'kinematic_rel_resid_max'));
iterStall=max(g(st,'implicit_iter_max_in_stall')); iterOk=max(g(ok,'implicit_iter_max'));
resStall=max(g(st,'implicit_resid_max')); resOk=max(g(ok,'implicit_resid_max'));
validBad=any(g(st,'valid_min')<.5);
freeze=kinStall>0.5; closureOdd=validBad || iterStall>2*max(iterOk,1) || resStall>10*max(resOk,eps);
if loggedStall && replayStall && eqStall<=2*max(eqOk,eps)
    cls="A";
elseif loggedStall && ~replayStall && (freeze || closureOdd)
    cls="B";
elseif loggedStall && ~replayStall && eqStall>2*max(eqOk,eps)
    cls="C";
else
    cls="D";
end
c=struct('class',cls,'logged_stall_all',loggedStall,'replay_stall_all',replayStall, ...
    'eq_resid_stall_max_degps2',eqStall,'eq_resid_nostall_max_degps2',eqOk, ...
    'kinematic_stall_max',kinStall,'kinematic_nostall_max',kinOk,'whole_vehicle_freeze',freeze, ...
    'implicit_iter_stall_max',iterStall,'implicit_iter_nostall_max',iterOk, ...
    'implicit_resid_stall_max',resStall,'implicit_resid_nostall_max',resOk,'valid_drop',validBad, ...
    'closure_anomaly',closureOdd);
end

function plots(K,out,S)
figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
fig=figure('Visible','off','Color','w','Position',[10 10 1300 1150]);
tl=tiledlayout(fig,4,1,'TileSpacing','compact','Padding','compact');
title(tl,'G1: Plant steering around the 47.35 s stall (E1 target: stall, E2 hold\_wn: no stall)');
A=K.E1_target; B=K.E2_hold_wn; red=[.85 .2 .15]; blue=[.1 .35 .75];
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
plot(ax,A.t,rad2deg(A.dd),'.-','Color',red,'DisplayName','E1 logged rate');
plot(ax,A.tr,rad2deg(A.xr(:,2)),'--','Color',red,'DisplayName','E1 replay (steering equations)');
plot(ax,B.t,rad2deg(B.dd),'.-','Color',blue,'DisplayName','E2 logged rate');
plot(ax,B.tr,rad2deg(B.xr(:,2)),'--','Color',blue,'DisplayName','E2 replay');
xregion(ax,S(1),S(2),'FaceColor',[.9 .9 .9],'HandleVisibility','off'); ylabel(ax,'steering rate / (deg/s)'); legend(ax,'Location','best');
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
stairs(ax,A.t,rad2deg(A.u),'Color',[.5 .5 .5],'DisplayName','E1 applied command');
plot(ax,A.t,rad2deg(A.zh),'-','Color',[.9 .6 .1],'DisplayName','E1 z_h (logged)');
plot(ax,A.tr,rad2deg(A.xr(:,3)),'--','Color',[.9 .6 .1],'DisplayName','E1 z_h (replay)');
xregion(ax,S(1),S(2),'FaceColor',[.9 .9 .9],'HandleVisibility','off'); ylabel(ax,'deg'); legend(ax,'Location','best');
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
plot(ax,A.mid,rad2deg(A.eqres),'.-','Color',red,'DisplayName','E1 \Delta\delta-dot/\Deltat minus equation');
plot(ax,B.mid,rad2deg(B.eqres),'.-','Color',blue,'DisplayName','E2');
yyaxis(ax,'right'); plot(ax,A.mid,A.kin,'.-','Color',[.3 .3 .3],'DisplayName','E1 kinematic rel. residual'); ylabel(ax,'kinematic rel. residual');
yyaxis(ax,'left'); ylabel(ax,'deg/s^2');
xregion(ax,S(1),S(2),'FaceColor',[.9 .9 .9],'HandleVisibility','off'); legend(ax,'Location','best');
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
stairs(ax,A.t,A.iter,'Color',red,'DisplayName','E1 implicit iterations');
stairs(ax,B.t,B.iter,'Color',blue,'DisplayName','E2 implicit iterations');
yyaxis(ax,'right'); plot(ax,A.mid,A.dt,'.','Color',[.3 .3 .3],'DisplayName','E1 solver step'); set(ax,'YScale','log'); ylabel(ax,'step / s');
yyaxis(ax,'left'); ylabel(ax,'iterations'); xlabel(ax,'time / s');
xregion(ax,S(1),S(2),'FaceColor',[.9 .9 .9],'HandleVisibility','off'); legend(ax,'Location','best');
for a=findall(fig,'Type','axes')', xlim(a,[47.0 47.8]); end
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]); set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
tl.Title.Color=[.1 .1 .1]; tl.Title.FontWeight='bold';
exportgraphics(fig,fullfile(figdir,'fig01_stall_mechanism.png'),'Resolution',130); close(fig);
end
