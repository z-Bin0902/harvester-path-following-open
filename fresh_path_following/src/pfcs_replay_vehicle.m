function h = pfcs_replay_vehicle(ax,frame,color,geometry,h)
%PFCS_REPLAY_VEHICLE Draw a rear-steered schematic using recorded body pose.
% Axle spacing/track/body dimensions are physical; cab/header shapes are icons.
if nargin<5 || isempty(h)
    hold(ax,'on');
    h.body = patch(ax,nan,nan,color,'FaceAlpha',.72,'EdgeColor',color*.55);
    h.cab = patch(ax,nan,nan,[.80 .91 .97],'EdgeColor',[.15 .25 .30]);
    h.header = patch(ax,nan,nan,color*.65,'EdgeColor',color*.45);
    for w = 1:4
        h.wheel(w) = patch(ax,nan,nan,[.10 .13 .16],'EdgeColor',[.02 .04 .06]);
    end
    h.direction = plot(ax,nan,nan,'w-','LineWidth',1.4);
    h.cp = plot(ax,nan,nan,'o','Color',color,'MarkerFaceColor','w','MarkerSize',5);
    h.force = quiver(ax,nan,nan,nan,nan,0,'Color',[.60 .12 .67], ...
        'LineWidth',1.8,'MaxHeadSize',.8);
end
% Center at structural x=1.4 m; a schematic outline, not a CAD reconstruction.
setPolygon(h.body,rectangle(1.4,0,geometry.bodyLength,geometry.bodyWidth),frame);
setPolygon(h.cab,rectangle(2.4,0,1.3,1.45),frame);
setPolygon(h.header,rectangle(4,0,.38,geometry.bodyWidth+.35),frame);
centers = [geometry.L geometry.tf/2;geometry.L -geometry.tf/2; ...
    0 geometry.tr/2;0 -geometry.tr/2];
angles = [0 0 frame.rear_angles];
lengths = 2*[geometry.frontRadius geometry.frontRadius geometry.rearRadius geometry.rearRadius];
for w = 1:4
    xy = rectangle(0,0,lengths(w),.30);
    xy = rotate(xy,angles(w))+centers(w,:);
    setPolygon(h.wheel(w),xy,frame);
end
xy = rotate([1.7 0;3.2 0;2.8 .22;3.2 0;2.8 -.22],frame.psi)+frame.rear;
set(h.direction,'XData',xy(:,1),'YData',xy(:,2));
set(h.cp,'XData',frame.cp(1),'YData',frame.cp(2));
forceVector = rotate([0 frame.force/500],frame.psi);
forceOrigin = rotate([1.4 0],frame.psi)+frame.rear;
set(h.force,'XData',forceOrigin(1),'YData',forceOrigin(2), ...
    'UData',forceVector(1),'VData',forceVector(2));
end

function xy = rectangle(x,y,len,width)
xy = [x-len/2 y-width/2;x+len/2 y-width/2; ...
    x+len/2 y+width/2;x-len/2 y+width/2];
end

function xy = rotate(xy,a)
xy = xy*[cos(a) sin(a);-sin(a) cos(a)];
end

function setPolygon(handle,xy,frame)
xy = rotate(xy,frame.psi)+frame.rear;
set(handle,'XData',xy(:,1),'YData',xy(:,2));
end
