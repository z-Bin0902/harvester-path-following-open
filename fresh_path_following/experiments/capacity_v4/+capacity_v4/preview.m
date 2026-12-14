function [future,curve]=preview(a,v,ref,mid,I,slope,bias)
% Local response to a changed common-speed target relative to the original
% constant-target AR forecast. Propagate both PI states under the same bounds.
% This is a local incremental predictor, not a measurement of future traction.
n=numel(v);s=a.v;delta=0;future=v;
for j=1:n
    nom=2*v(j)-s;vel=[s,s+delta]+bias;set=[2,ref];
    I=max(-.24,min(.55,I+.045*(set-vel)));
    desire=set+.48*(set-vel)+I;
    mid=max(1.3,min(2.7,mid+max(-.09,min(.09,desire-mid))));
    dnext=delta+slope*(mid(2)-mid(1)-delta);
    future(j)=max(.3,min(3.4,v(j)+.5*(delta+dnext)));
    delta=dnext;s=nom;
end
% Same public preview grid used by ValueTrack.observe, resampled by
% predicted distance. Both candidates, including nominal, use the same rule.
u=min(numel(a.k)-1,[0;cumsum(future)]/max(.2,a.v));
i=min(numel(a.k)-1,1+floor(u));c=a.k(i)+(u-i+1).*(a.k(i+1)-a.k(i));
curve=[c(1:end-1),c(2:end)]';
end
