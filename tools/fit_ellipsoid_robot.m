function result = fit_ellipsoid_robot(points,lower,upper)
% Port of src/magnetometer_calibration.cpp; same six-parameter objective.
% No rotation, weighting, filtering or outlier rejection. No toolbox needed.
if nargin<2, lower=[0.05;0.05;0.05;-10;-10;-10]; end
if nargin<3, upper=[20;20;20;10;10;10]; end
points=double(points); lower=lower(:); upper=upper(:);
assert(size(points,2)==3 && size(points,1)>=6 && all(isfinite(points(:))), ...
    'Need at least six finite XYZ points.');
assert(numel(lower)==6 && numel(upper)==6 && all(isfinite([lower;upper])) && ...
    all(lower<=upper) && all(lower(1:3)>0),'Invalid BVLS bounds.');
origin=mean(points,1); delta=points-origin;
scale=sqrt(sum(delta(:).^2)/size(points,1));
assert(isfinite(scale) && scale>0,'No point spread.');
u=delta/scale;
design=[u.^2,u];
% QR compression is mathematically identical to the streaming C++ QR.
[~,compressed]=qr([design,ones(size(points,1),1)],0);
A=compressed(1:6,1:6); b=compressed(1:6,7);
assert(all(abs(diag(A))>1e-10*sqrt(size(points,1))), 'Insufficient 3D spread.');
solution=bvls_robot(A,b,lower,upper);
assert(strcmp(solution.status,'Converged'),'BVLS failed: %s',solution.status);
c=solution.x;
center=-c(4:6)./(2*c(1:3));
level=1+sum(c(1:3).*center.^2);
result.center=origin+scale*center';
result.semiAxes=scale*sqrt(level./c(1:3))';
assert(all(isfinite([result.center,result.semiAxes])) && all(result.semiAxes>0), ...
    'Invalid ellipsoid parameters.');
boundTolerance=1e-8*max(1,abs(c));
result.boundLimited=any(abs(c-lower)<=boundTolerance | abs(c-upper)<=boundTolerance);
radius=sqrt(sum(((points-result.center)./result.semiAxes).^2,2));
result.radialRms=sqrt(mean((radius-1).^2));
result.coefficients=c;
result.iterations=solution.iterations;
result.origin=origin; result.scale=scale;
end
