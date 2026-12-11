function [index,station,ey,heading]=track_project(path,xy,last)
% Local segment projection, independent cursors for measurement and evaluation.
tab=path.samples;n=size(tab,1);idx=max(1,last-17):min(n-1,last+95);
dx=tab(idx+1,2)-tab(idx,2);dy=tab(idx+1,3)-tab(idx,3);
px=xy(1)-tab(idx,2);py=xy(2)-tab(idx,3);
a=min(1,max(0,(px.*dx+py.*dy)./(dx.^2+dy.^2)));
[~,k]=min((px-a.*dx).^2+(py-a.*dy).^2);index=idx(k);
station=tab(index,1)+a(k)*(tab(index+1,1)-tab(index,1));
heading=tab(index,4)+a(k)*(tab(index+1,4)-tab(index,4));
ey=-(px(k)-a(k)*dx(k))*sin(heading)+(py(k)-a(k)*dy(k))*cos(heading);
end
