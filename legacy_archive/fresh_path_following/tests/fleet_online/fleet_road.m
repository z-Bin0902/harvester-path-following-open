function road=fleet_road(seed)
% Four maneuver families are sampled without fixing the number or sequence of Omegas.
rs=RandStream('mt19937ar','Seed',seed); u=@()rand(rs);
cfg=reference_config();cfg.radiusMin=6;cfg.radiusMax=15;
nOmega=4+floor(8*u());nU=3+floor(5*u());nS=4+floor(6*u());nQuarter=3+floor(6*u());
types=[ones(1,nOmega),2*ones(1,nU),3*ones(1,nS),4*ones(1,nQuarter)];types=types(randperm(rs,numel(types)));
chain=zeros(0,3);gates=zeros(0,6);maneuvers=zeros(0,5);target=4200+550*u();
rows=.75+.5*rand(rs,1,numel(types)+1);turns=cell(size(types));signs=zeros(size(types));
for j=1:numel(types)
    R=7+5*u();s=2*(u()>.5)-1;signs(j)=s;ramp=2.4+1.5*u();
    switch types(j)
        case 1
            opts=struct('radius',R,'length',12,'rowSpacing',3.0+1.5*u(),'transitionLength',ramp,'sampleStep',.05);
            one=reference_compound_omega_path(opts,cfg);seg=one.segments(2:8);
            primitive=[[seg.length]',[seg.kappa0]',[seg.kappa1]'];gate=[R opts.rowSpacing];
        case {2,4}
            phi=pi;if types(j)==4,phi=pi*(.34+.30*u());end
            primitive=[ramp 0 1/R;phi*R-ramp 1/R 1/R;ramp 1/R 0];gate=[R NaN];
        case 3
            l=5+6*u();k=.033+.055*u();hold=2+7*u();
            primitive=[l 0 k;hold k k;l k 0;l 0 -k;hold -k -k;l -k 0];gate=[1/k NaN];
    end
    primitive(:,2:3)=s*primitive(:,2:3);turns{j}=struct('p',primitive,'gate',gate);
end
curved=sum(cellfun(@(t)sum(t.p(:,1)),turns));rows=(target-curved)*rows/sum(rows);
for j=1:numel(types)
    chain(end+1,:)=[rows(j) 0 0];entry=sum(chain(:,1));q=turns{j};ds=[0;cumsum(q.p(:,1))];
    chain=[chain;q.p];maneuvers(end+1,:)=[entry entry+ds(end) types(j) signs(j) q.gate(1)]; %#ok<AGROW>
    if types(j)==1,gates(end+1,:)=[entry entry+ds(4) entry+ds(5) entry+ds(8) q.gate];end %#ok<AGROW>
end
chain(end+1,:)=[rows(end) 0 0];
start=[0;cumsum(chain(1:end-1,1))];head0=[0;cumsum(.5*chain(1:end-1,1).*sum(chain(1:end-1,2:3),2))];
spacing=.05;L=sum(chain(:,1));ss=(0:spacing:L)';if ss(end)<L-1e-8,ss(end+1)=L;end
[k,h]=curve(ss);[~,hm]=curve(.5*(ss(1:end-1)+ss(2:end)));
road=struct('samples',[ss,[0;cumsum(diff(ss).*cos(hm))],[0;cumsum(diff(ss).*sin(hm))],h,k], ...
    'segments',[start chain],'gates',gates,'maneuvers',maneuvers,'length',L,'spacing',spacing,'seed',seed);
    function [k,h]=curve(s)
        i=discretize(s,[start;Inf]);l=s-start(i);b=(chain(i,3)-chain(i,2))./chain(i,1);
        k=chain(i,2)+b.*l;h=head0(i)+chain(i,2).*l+.5*b.*l.^2;
    end
end
