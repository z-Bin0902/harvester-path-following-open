function [loss,g,detail]=speed_branch_objective(w,b,aux,c)
%SPEED_BRANCH_OBJECTIVE Equal metric groups; zero pressure within target bands.
z=shared_rl.speed_branch_actor(w,b.obs,c);[~,a]=shared_rl.action(tanh(z),b.obs.previous,c);
err=(a-b.action)*rad2deg(c.step);terms=[];kind=[];
for j=1:4
 ids=(j-1)*10+(1:10);ep=aux.episode(ids(1));limits=aux.reference.first_limits(:,ep);
 values=[abs(err(ids(1))),max(abs(err(ids(1:3))),[],'all'),sqrt(mean(err(ids).^2,'all')+1e-12)];
 terms=[terms,max(values./limits.'-1,0).^2];kind=[kind,ones(1,3)]; %#ok<AGROW>
end
for stage=2:3
 selected=aux.old & aux.tick>=10 & aux.tick<60;if stage==3,selected=aux.old & aux.tick>=60;end
 for e=unique(aux.episode(selected))
  mask=selected & aux.episode==e;limit=aux.reference.middle_limits(e);if stage==3,limit=aux.reference.late_limits(e);end
  value=sqrt(mean(err(mask).^2,'all')+1e-12);terms=[terms,max(value/limit-1,0).^2];kind(end+1)=stage; %#ok<AGROW>
 end
end
for k=1:numel(aux.reference.phase_limits)
 r=aux.reference.phase_limits(k);mask=~aux.old & abs(aux.speed-r.speed)<1e-5;
 if r.source=="RECOVERY",mask=mask & aux.recovery;stage=5;else,mask=mask & ~aux.recovery & aux.phase==r.phase;stage=4;end
 if ~any(mask),continue;end
 value=sqrt(mean(err(mask).^2,'all')+1e-12);terms=[terms,max(value/r.train_limit_deg-1,0).^2];kind(end+1)=stage; %#ok<AGROW>
end
loss=mean(terms,'all');g=dlgradient(loss,w);parts=loss*zeros(1,5);
for k=1:5,if any(kind==k),parts(k)=mean(terms(kind==k),'all');end,end
detail=[parts,mean(single(extractdata(terms)>0),'all'),numel(kind)];
end
