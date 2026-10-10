function distance2 = neck_segment_distance2(A,B,C,D)
% Squared shortest distance between CLOSED segments AB and CD, row-wise.
% A/C may be single rows, B/D may contain a batch of points.
u=B-A; v=D-C; w=A-C;
if size(w,1)==1 && size(u,1)>1,w=repmat(w,size(u,1),1);end
a=sum(u.*u,2); b=sum(u.*v,2); c=sum(v.*v,2);
d=sum(u.*w,2); e=sum(v.*w,2);
clamp=@(x) max(0,min(1,x));
% A minimum on the boundary is an endpoint-to-segment distance.
t=clamp(e./max(c,realmin));
distance2=sum((w-t.*v).^2,2);
t=clamp((e+b)./max(c,realmin));
distance2=min(distance2,sum((w+u-t.*v).^2,2));
s=clamp(-d./max(a,realmin));
distance2=min(distance2,sum((w+s.*u).^2,2));
s=clamp((b-d)./max(a,realmin));
distance2=min(distance2,sum((w+s.*u-v).^2,2));
% The remaining possibility is an interior minimum of both segments.
% Cross product avoids cancellation in a*c-b*b near parallel directions.
normal=cross(u,v,2); determinant=sum(normal.*normal,2);
sNumerator=sum(cross(v,w,2).*normal,2);
tNumerator=sum(cross(u,w,2).*normal,2);
interior=determinant>0 & sNumerator>=0 & sNumerator<=determinant ...
    & tNumerator>=0 & tNumerator<=determinant;
lineDistance2=sum(w.*normal,2).^2./max(determinant,realmin);
distance2(interior)=min(distance2(interior),lineDistance2(interior));
end
