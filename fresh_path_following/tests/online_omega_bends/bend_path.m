function path = bend_path(options, count)
% Extend the existing native double-Omega samples by rigidly moving whole row turns.
validateattributes(count,{'numeric'},{'scalar','integer','>=',2});
base=reference_path_library('compound_omega',options);
path=base;
for j=3:count
    first=2+8*mod(j-1,2);
    block=base.segments(first:first+7);
    anchor=[block(1).X0;block(1).Y0]; last=path.endPose;
    rotation=last(3)-block(1).psi0;
    M=[cos(rotation),-sin(rotation);sin(rotation),cos(rotation)];
    shift=last(1:2)'-M*anchor;
    start=block(1).s0; stop=block(end).s0+block(end).length;
    ds=path.totalLength-start;
    for k=1:numel(block)
        xy=M*[block(k).X0;block(k).Y0]+shift;
        block(k).X0=xy(1);block(k).Y0=xy(2);block(k).psi0=block(k).psi0+rotation;
        block(k).s0=block(k).s0+ds;
    end
    keep=base.samples.s>start+1e-8 & base.samples.s<=stop+1e-8;
    coords=M*[base.samples.X(keep)';base.samples.Y(keep)']+shift;
    path.samples.s=[path.samples.s;base.samples.s(keep)+ds];
    path.samples.X=[path.samples.X;coords(1,:)'];path.samples.Y=[path.samples.Y;coords(2,:)'];
    path.samples.psi=[path.samples.psi;base.samples.psi(keep)+rotation];
    path.samples.kappa=[path.samples.kappa;base.samples.kappa(keep)];
    path.segments=[path.segments;block(:)];path.totalLength=path.samples.s(end);
    path.endPose=[path.samples.X(end),path.samples.Y(end),path.samples.psi(end)];
end
path.nSegments=numel(path.segments);
path.omega.expected_row_y_m=path.startPose(2)+(0:count)*options.rowSpacing;
assert(path.nSegments==8*count+1 && all(diff(path.samples.s)>0));
assert(abs(path.endPose(2)-path.omega.expected_row_y_m(end))<1e-5);
end
