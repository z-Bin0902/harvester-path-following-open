function varargout=retention_fit(op,varargin)
switch string(op)
 case "probes"
  q=varargin{1};speeds=varargin{2};remaining=varargin{3};o=shared_rl.retention_sampling('probes',speeds,remaining);
  a=shared_rl.policy('evaluate',q,o);rows=struct([]);k=0;
  for v=speeds,for r=remaining,k=k+1;value=rad2deg(a.command(k));
   row=struct('speed',v,'remaining',r,'step_deg',value,'passed',abs(value)<=.02);
   if isempty(rows),rows=row;else,rows(end+1)=row;end
  end,end
  varargout={rows};
 case "anchor"
  items=varargin{1};q=varargin{2};p=varargin{3};mask=false(1,1800);target=zeros(1,1800,'single');rows=struct([]);
  episodes=cellfun(@(t)t.episode_id,items);uniqueEpisodes=unique(episodes,'stable');
  for e=1:numel(uniqueEpisodes)
   ids=find(episodes==uniqueEpisodes(e));[row,detail]=shared_rl.speed_curve_fit('startup',items(ids),q,"TRAIN",e,"ANCHOR_2300",p.acceptance);
   if isempty(rows),rows=row;else,rows(end+1)=row;end
   ticks=detail.tick;eligible=false(size(ticks));
   eligible(ticks<=2)=row.first_passed && row.first_three_passed;
   eligible(ticks>=3 & ticks<10)=row.early_passed;
   mid=ticks>=10 & ticks<60;eligible(mid)=sqrt(mean(detail.error_deg(mid).^2))<=.20;
   eligible(ticks>=60)=row.late_passed;
   mask(ids)=eligible;target(ids)=single(deg2rad(detail.actor_delta_deg)/q.cfg.step);
  end
  varargout={struct('mask',mask,'target',target,'rows',rows,'episodes',uniqueEpisodes)};
 case "gate"
  items=varargin{1};q=varargin{2};anchor=varargin{3};p=varargin{4};rows=struct([]);
  episodes=cellfun(@(t)t.episode_id,items);
  for e=1:numel(anchor.episodes)
   ts=items(episodes==anchor.episodes(e));[a,~]=shared_rl.speed_curve_fit('startup',ts,q,"TRAIN",e,"GATE_400",p.acceptance);
   limit=min(.04,1.10*anchor.rows(e).late_rmse_deg);
   row=struct('initial_index',e,'late_rmse_deg',a.late_rmse_deg,'limit_deg',limit,'passed',a.late_rmse_deg<=limit);
   if isempty(rows),rows=row;else,rows(end+1)=row;end
  end
  probes=shared_rl.retention_fit('probes',q,p.train_probe_speeds,p.probe_remaining);
  varargout={struct('late_rows',rows,'probes',probes,'late_passed',sum([rows.passed]), ...
   'probe_passed',sum([probes.passed]),'passed',all([rows.passed]) && all([probes.passed]))};
 case "phase"
  items=varargin{1};q=varargin{2};source=varargin{3};arm=varargin{4};p=varargin{5};
  speeds=round(cellfun(@(t)double(t.obs.history(11,end))*q.cfg.scale.vx,items),5);rows=struct([]);
  for v=unique(speeds)
   [r,~]=shared_rl.speed_curve_fit('phase',items(speeds==v),q,source,arm,p.acceptance);
   for k=1:numel(r),r(k).speed=v;end
   rows=[rows,r]; %#ok<AGROW>
  end
  varargout={rows};
 otherwise,error('SharedRL:Operation','Unknown operation.');
end
end
