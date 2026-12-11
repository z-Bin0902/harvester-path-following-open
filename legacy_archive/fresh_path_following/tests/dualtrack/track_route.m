function route = track_route(seed,count)
% Extend a common prefix with individually shaped Omega turns and curved crop rows.
rs=RandStream('mt19937ar','Seed',seed); u=@()rand(rs);
cfg=reference_config();cfg.radiusMin=4.15;cfg.radiusMax=8.2;
chain=zeros(0,3); gates=zeros(6,6);
add(39+14*u(),0,0);
for j=1:6
    if j<=2, radius=5.2+.6*u(); else, radius=4.2+3.85*u(); end
    ramp=1.9+1.15*u(); spacing=2.75+1.05*u();
    opts=struct('radius',radius,'length',38,'rowSpacing',spacing,'transitionLength',ramp,'sampleStep',.04);
    while true
        try,one=reference_compound_omega_path(opts,cfg);break
        catch err
            if ~strcmp(err.identifier,'PFCS:ReferenceCompoundOmega:TransitionLength') || opts.transitionLength<.6,rethrow(err);end
            opts.transitionLength=.78*opts.transitionLength;
        end
    end
    seg=one.segments(2:8); signK=(-1)^(j-1);
    entry=sum(chain(:,1));lens=[seg.length];d=[0 cumsum(lens)];
    gates(j,:)=[entry,entry+d(4),entry+d(5),entry+d(8),radius,spacing];
    for k=1:7,add(seg(k).length,signK*seg(k).kappa0,signK*seg(k).kappa1);end
    if j==6
        add(40+12*u(),0,0);
    elseif ismember(j,[2 3 5])
        add(37+14*u(),0,0);
        lengthS=4+3*u(); bend=(.031+.032*u())*(-1)^j;
        add(lengthS,0,bend);add(lengthS,bend,0);add(lengthS,0,-bend);add(lengthS,-bend,0);
        add(20+25*u(),0,0);
    else
        add(46+24*u(),0,0);
    end
end
start=[0;cumsum(chain(1:end-1,1))];allseg=[start,chain];
% All geometry uses a uniform station grid, with analytic heading integration per primitive.
spacing=.04;L=sum(chain(:,1));ss=(0:spacing:L)';if ss(end)<L-1e-8,ss(end+1)=L;end
head0=[0;cumsum(.5*chain(1:end-1,1).*sum(chain(1:end-1,2:3),2))];
    function [k,h]=curve(s)
        idx=discretize(s,[start;Inf]);local=s-start(idx);
        slope=(chain(idx,3)-chain(idx,2))./chain(idx,1);
        k=chain(idx,2)+local.*slope;h=head0(idx)+chain(idx,2).*local+.5*slope.*local.^2;
    end
[kap,head]=curve(ss);[~,hm]=curve(.5*(ss(1:end-1)+ss(2:end)));
flat=[ss,[0;cumsum(diff(ss).*cos(hm))],[0;cumsum(diff(ss).*sin(hm))],head,kap];
sites=(gates(:,2)+gates(:,3))/2;
patch=interp1(ss,flat(:,2:3),sites);
if count==2
    L=gates(2,4)+32;last=interp1(ss,flat,L);flat=[flat(ss<L-1e-9,:);last];
    allseg=allseg(start<L,:);allseg(end,2)=L-allseg(end,1);
elseif count~=6,error('dualtrack:length','Expected two or six turns.');end
route=struct('samples',flat,'segments',allseg,'gates',gates(1:count,:),'terrainCenters',patch, ...
    'length',L,'spacing',spacing,'seed',seed);
    function add(len,k0,k1)
        chain(end+1,:)=[len,k0,k1];
    end
end
