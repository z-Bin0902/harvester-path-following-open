function [g,info]=equilibrium_gradient(common,dynamic,protected,fraction)
%EQUILIBRIUM_GRADIENT Reject conflicting auxiliary descent; bound its norm.
fields=fieldnames(common);cn=normOf(common);dn=normOf(dynamic);dots=zeros(1,3);
for j=1:3
 for k=1:numel(fields),f=fields{k};dots(j)=dots(j)+sum(double(extractdata(dynamic.(f))).*double(extractdata(protected{j}.(f))),'all');end
end
factor=min(1,fraction*cn/max(dn,eps));disabled=any(dots<0);
if disabled,factor=0;end
g=common;for k=1:numel(fields),f=fields{k};g.(f)=common.(f)+factor*dynamic.(f);end
info=[cn,dn,factor,double(disabled),dots,factor*dn];
assert(factor*dn<=fraction*cn+1e-10);
end
function n=normOf(g)
n=0;f=fieldnames(g);for k=1:numel(f),a=double(extractdata(g.(f{k})));assert(all(isfinite(a),'all'));n=n+sum(a.^2,'all');end;n=sqrt(n);
end
