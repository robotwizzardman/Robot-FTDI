function hit=neck_cylinder_collision(A,B,J1,J2,radius,clearance)
% Segment AB versus finite SOLID cylinder J1-J2 (flat end caps).
% Collision includes penetration and distance strictly below clearance.
% Batch B has one segment endpoint per row. No toolbox is required.
n=size(B,1);if size(A,1)==1,A=repmat(A,n,1);end
axisVector=J2-J1; height=norm(axisVector);assert(height>0 && radius>0 && clearance>0);
direction=axisVector/height;
% Bounding capsule cheaply rejects distant segments; not used as final geometry.
candidate=neck_segment_distance2(A,B,repmat(J1,n,1),repmat(J2,n,1))<(radius+clearance)^2;
hit=false(n,1);ids=find(candidate);if isempty(ids),return;end
P=A(ids,:)-J1;U=B(ids,:)-A(ids,:);
% Squared distance to a convex solid is convex along the segment.
% Golden section minimizes on [0,1], including both endpoints explicitly.
lo=zeros(numel(ids),1);hi=ones(numel(ids),1);g=(sqrt(5)-1)/2;
x=hi-g*(hi-lo);y=lo+g*(hi-lo);
fx=distance2(P+x.*U);fy=distance2(P+y.*U);
for k=1:64
    left=fx<=fy;
    hi(left)=y(left);lo(~left)=x(~left);
    x=hi-g*(hi-lo);y=lo+g*(hi-lo);
    fx=distance2(P+x.*U);fy=distance2(P+y.*U);
end
best=min(min(fx,fy),min(distance2(P),distance2(P+U)));
hit(ids)=best<clearance^2;
    function d=distance2(V)
        z=V*direction.';
        radial=sqrt(sum((V-z.*direction).^2,2));
        radialGap=max(radial-radius,0);
        axialGap=max(max(-z,z-height),0);
        d=radialGap.^2+axialGap.^2;
    end
end
