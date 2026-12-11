function road=shared_road(c)
if isfield(c,'road'),road=track_route(c.road,6);return;end
p=reference_path_library(char(c.path),c.geometry);spacing=.04;
s=(0:spacing:p.totalLength)';if s(end)<p.totalLength-1e-10,s=[s;p.totalLength];end
g=p.segments;
if string(c.path)=="compound_omega"
    tab=[p.samples.X(:),p.samples.Y(:),unwrap(p.samples.psi(:)),p.samples.kappa(:)];
    values=interp1(p.samples.s(:),tab,s);
    boundaries=[g.s0]';ix=[2 5 6 9;10 13 14 17];gates=reshape(boundaries(ix),size(ix));
else
    values=zeros(numel(s),4);
    for j=1:numel(s),q=reference_path_eval(p,s(j));values(j,:)=[q.X q.Y q.psi q.kappa];end
    arcs=g([g.kappa]~=0);start=[arcs.s0]';stop=start+[arcs.length]';gates=[start start stop stop];
end
road=struct('samples',[s values],'spacing',spacing,'gates',gates,'length',p.totalLength);
end
