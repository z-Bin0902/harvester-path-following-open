function varargout=equilibrium_sampling(op,varargin)
switch string(op)
 case "prepare"
  items=varargin{1};recovery=varargin{2};c=varargin{3};
  x=shared_rl.retention_sampling('prepare',items,recovery,c);
  episodes=cellfun(@(t)t.episode_id,items);x.episodes=episodes;
  old=1:numel(items)<=1800;new=~old & ~recovery;
  ep=unique(episodes(old),'stable');x.first_cycle=[];
  for tick=0:2,for e=1:12,id=find(old & episodes==ep(e) & x.tick==tick);assert(isscalar(id));x.first_cycle(end+1)=id;end,end
  x.sequence_starts={[],[],[],[]};
  for k=1:numel(items)-9
   ts=items(k:k+9);
   if numel(unique(episodes(k:k+9)))~=1 || any(diff(x.tick(k:k+9))~=1),continue;end
   if any(cellfun(@(t)t.terminated || t.truncated,ts(1:9))),continue;end
   if all(old(k:k+9)) && x.tick(k)==0,kind=1;
   elseif all(old(k:k+9)) && x.tick(k)>=60,kind=2;
   elseif all(new(k:k+9)) && any(x.phase(k:k+9)~="STRAIGHT"),kind=3;
   elseif all(recovery(k:k+9)),kind=4;
   else,continue;end
   assert(max(abs(cellfun(@(t)t.applied_command,ts(1:9))-cellfun(@(t)double(t.obs.previous),ts(2:10))))<1e-6);
   x.sequence_starts{kind}(end+1)=k;
  end
  assert(all(cellfun(@(a)~isempty(a),x.sequence_starts)));
  for k=3:4,assert(all(ismember([.8,1.25,2],unique(x.speed(x.sequence_starts{k})))));end
  varargout={x};
 case "sample"
  x=varargin{1};stream=varargin{2};step=varargin{3};p=varargin{4};
  slots=mod((step-1)*12+(0:11),36)+1;ids=x.first_cycle(slots);
  for g=2:4,a=x.groups{g};ids=[ids,a(randi(stream,numel(a),1,p.old_quotas(g)))];end %#ok<AGROW>
  for g=5:8
   for j=1:4
    vel=[2,2,.8,1.25];source=x.groups{g};
    if g==5
     startup=mod(step+j,2)==0;
     source=source((x.tick(source)<10)==startup);
    end
    ids(end+1)=pick(source,vel(j),x,stream,step+g+j); %#ok<AGROW>
   end
  end
  source=x.groups{9};prior=source(source<=13137);added=source(source>13137);
  if isempty(added)
   vel=[repmat(2,1,8),repmat(.8,1,4),repmat(1.25,1,4)];
   for j=1:16,ids(end+1)=pick(prior,vel(j),x,stream,step+j);end %#ok<AGROW>
  else
   vel=[2,2,2,2,.8,.8,1.25,1.25];
   for j=1:8,ids(end+1)=pick(prior,vel(j),x,stream,step+j);end %#ok<AGROW>
   vel=[2,2,2,2,1.6,1.6,1.6,1.6];
   for j=1:8,ids(end+1)=pick(added,vel(j),x,stream,step+j);end %#ok<AGROW>
  end
  assert(numel(ids)==64);ids=ids(randperm(stream,64));seq=zeros(10,8);
  for g=1:4
   for j=1:2
    a=x.sequence_starts{g};
    if g==1,start=a(mod((step-1)*2+j-1,numel(a))+1);
    elseif g==2,start=a(randi(stream,numel(a)));
    else
     v=2;if j==2,vv=unique(x.speed(a));vv(vv==2)=[];v=vv(mod(step-1,numel(vv))+1);end
     a=a(abs(x.speed(a)-v)<1e-5);start=a(randi(stream,numel(a)));
    end
    seq(:,(g-1)*2+j)=start+(0:9).';
   end
  end
  varargout={ids,seq};
 case "observations"
  varargout={shared_rl.retention_sampling('observations',varargin{1})};
 case "probes"
  speeds=varargin{1};remaining=varargin{2};o=struct('history',zeros(13,11,0,'single'), ...
   'mask',zeros(11,0,'single'),'preview',zeros(7,0,'single'),'previous',zeros(1,0,'single'));
  for v=speeds,for r=remaining,for len=1:11
   f=zeros(13,1,'single');f([3,13])=1;f([4,11])=v/2;
   h=zeros(13,11,'single');h(:,12-len:11)=repmat(f,1,len);
   o.history(:,:,end+1)=h;o.mask(:,end+1)=single((1:11)>11-len).';
   o.preview(:,end+1)=single([zeros(6,1);r]);o.previous(end+1)=0;
  end,end,end
  varargout={o};
 otherwise,error('SharedRL:Operation','Unknown sampling operation.');
end
end
function id=pick(source,v,x,stream,cycle)
source=source(abs(x.speed(source)-v)<1e-5);assert(~isempty(source));
sg=2*mod(cycle,2)-1;a=source(x.side(source)==sg);if isempty(a),a=source;end
id=a(randi(stream,numel(a)));
end
