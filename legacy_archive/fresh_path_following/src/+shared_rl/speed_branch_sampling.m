function varargout=speed_branch_sampling(op,varargin)
switch string(op)
 case "prepare"
  items=varargin{1};recovery=varargin{2};q=varargin{3};
  x=shared_rl.speed_curve_sampling('prepare',items,1800,recovery,q.cfg);x.episodes=cellfun(@(t)t.episode_id,items);
  x.old_episodes=unique(x.episodes(1:1800),'stable');x.first10=zeros(12,10);x.episode_index=zeros(1,numel(items));
  o=shared_rl.retention_sampling('observations',items);a=shared_rl.speed_branch_policy('evaluate',q,o);
  target=cellfun(@(t)t.applied_command-double(t.obs.previous),items);x.score=abs(rad2deg(a.effective*q.cfg.step-target));
  firstScore=zeros(1,12);
  for e=1:12
   ids=find(x.episodes==x.old_episodes(e));x.episode_index(ids)=e;
   for tick=0:9,j=ids(x.tick(ids)==tick);assert(isscalar(j));x.first10(e,tick+1)=j;end
   err=x.score(x.first10(e,:));firstScore(e)=max([max(err(1:3))/.32,sqrt(mean(err.^2))/.20]);
  end
  [~,order]=sort(firstScore,'descend');x.hard_episodes=order(1:ceil(.2*12));
  x.frozen_ranking_policy_id=q.identity;varargout={x};
 case "sample"
  x=varargin{1};stream=varargin{2};step=varargin{3};
  es=[mod((step-1)*2+(0:1),12)+1,x.hard_episodes(randi(stream,numel(x.hard_episodes),1,2))];
  ids=reshape(x.first10(es,:).',1,[]);hard=[false(1,20),true(1,20)];
  old=(1:x.count)<=1800;fresh=~old & ~x.recovery;
  for spec=[10,60,8;60,inf,16].'
   source=find(old & x.tick>=spec(1) & x.tick<spec(2));n=spec(3);
   for j=1:n,h=j>n/2;ids(end+1)=draw(source,h,x,stream);hard(end+1)=h;end %#ok<AGROW>
  end
  for phase=["STRAIGHT","ENTRY_EXIT","CONSTANT","REVERSAL"]
   for vi=1:3
    vel=[.8,1.25,2];n=2;if vi==3,n=4;end
    source=find(fresh & x.phase==phase & abs(x.speed-vel(vi))<1e-5);
    [chosen,h]=stratified(source,n,phase=="STRAIGHT",x,stream,step);
    ids=[ids,chosen];hard=[hard,h]; %#ok<AGROW>
   end
  end
  added=any(x.recovery & (1:x.count)>13137);
  if added,specs=[.8,4,0;1.25,4,0;2,8,0;1.6,8,1;2,8,1];
  else,specs=[.8,8,0;1.25,8,0;2,16,0];end
  for k=1:size(specs,1)
   source=find(x.recovery & abs(x.speed-specs(k,1))<1e-5 & (((1:x.count)>13137)==logical(specs(k,3))));
   [chosen,h]=stratified(source,specs(k,2),false,x,stream,step);ids=[ids,chosen];hard=[hard,h]; %#ok<AGROW>
  end
  assert(numel(ids)==128 && all(x.episode_index(ids(1:40))>0));varargout={ids,hard};
 case "observations",varargout={shared_rl.retention_sampling('observations',varargin{1})};
 case "probes",varargout={shared_rl.equilibrium_sampling('probes',varargin{:})};
 otherwise,error('SharedRL:Operation','Unknown sampling operation.');
end
end
function [ids,hard]=stratified(source,n,straight,x,stream,step)
strata=2+2*double(straight);ids=zeros(1,n);hard=false(1,n);
for j=1:n
 visit=(step-1)*n+j-1;slot=mod(visit,strata);sg=1-2*mod(slot,2);
 a=source(x.side(source)==sg);
 if straight,a=a((x.tick(a)<10)==(slot<2));end
 h=mod(floor(visit/strata),2)==1;ids(j)=draw(a,h,x,stream);hard(j)=h;
end
end
function id=draw(source,hard,x,stream)
assert(~isempty(source),'SharedRL:JointCoverage','An explicitly required joint stratum is empty.');
if hard,[~,order]=sort(x.score(source),'descend');source=source(order(1:max(1,ceil(.2*numel(source)))));end
id=source(randi(stream,numel(source)));
end
