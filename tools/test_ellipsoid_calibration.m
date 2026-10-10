% Synthetic half-ellipsoid test of the robot's actual bounded LS model.
% Run this script; edit parameters below to repeat with other geometries.
pointCount=7500;
trueCenter=[-200,80,150]; % mgauss; chosen synthetic parameters, not a measured fit
trueSemiAxes=[500,650,400]; % a,b,c in mgauss; axes have no rotation
halfAxis=3;              % 1=X, 2=Y, 3=Z
halfSign=1;              % +1: positive half relative to center; -1: negative half
randomSeed=42;
noiseMultiplier=1;       % 0 for a noiseless recovery test
% Measured base mag_scaled variances, session 1790327429316, online=2:
noiseVariance=[10.125905,8.678980,20.714687]; % mgauss^2, not standard deviations
showFigures=true;

addpath(fileparts(mfilename('fullpath')));
validateattributes(pointCount,{'numeric'},{'scalar','integer','>=',6});
assert(ismember(halfAxis,1:3) && ismember(halfSign,[-1,1]));
assert(all(trueSemiAxes>0) && all(noiseVariance>=0) && noiseMultiplier>=0);
rng(randomSeed,'twister');
% Uniform directions on a sphere, reflected into one hemisphere. Scaling
% gives ellipsoid coverage uniform in direction, not uniform surface area.
direction=randn(pointCount,3);
direction=direction./sqrt(sum(direction.^2,2));
direction(:,halfAxis)=halfSign*abs(direction(:,halfAxis));
cleanPoints=trueCenter+direction.*trueSemiAxes;
noise=noiseMultiplier*randn(pointCount,3).*sqrt(noiseVariance);
% Do not clip after adding noise: small crossings of the dividing plane are valid.
% Match the float input precision used by the C++ calibration function.
points=double(single(cleanPoints+noise));
fit=fit_ellipsoid_robot(points);
parameterNames={'x0';'y0';'z0';'a';'b';'c'};
truth=[trueCenter,trueSemiAxes]';
estimated=[fit.center,fit.semiAxes]';
error=estimated-truth;
% Normalize center error to its corresponding true radius (centers may be zero).
errorPercent=100*error./[trueSemiAxes,trueSemiAxes]';
comparison=table(truth,estimated,error,errorPercent,'RowNames',parameterNames);
disp(comparison);
fprintf('Center errors normalized by radii; radius errors relative to true radii.\n');
fprintf('BVLS iterations: %d; radial RMS: %.6f; boundLimited: %d\n', ...
    fit.iterations,fit.radialRms,fit.boundLimited);
fprintf('Target noise variances: %.6f %.6f %.6f mgauss^2\n', ...
    noiseMultiplier^2*noiseVariance);
fprintf('Realized noise variances: %.6f %.6f %.6f mgauss^2\n',var(noise,0,1));
fprintf('Noise model: independent Gaussian samples, matching variance only.\n');
fprintf('Measured temporal correlation, drift and outliers are NOT reproduced.\n');
if fit.boundLimited
    warning('Fit touches coefficient bounds; convergence does not establish accuracy.');
end

delete(findall(groot,'Type','figure','Tag','RobotEllipsoidTest'));
visibility='on'; if ~showFigures, visibility='off'; end
fig=figure('Name','Kalibracja BVLS - test polowy elipsoidy','NumberTitle','off', ...
    'Tag','RobotEllipsoidTest','Color','w','Visible',visibility,'Position',[100,100,1400,650]);
layout=tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
left=nexttile(layout,1);
scatter3(left,points(:,1),points(:,2),points(:,3),5,[0.85,0.15,0.15],'filled');
title(left,sprintf('Wejscie: %d punktow + szum, polowa osi %d (znak %+d)', ...
    pointCount,halfAxis,halfSign));
right=nexttile(layout,2); hold(right,'on');
[sx,sy,sz]=sphere(60);
surf(right,fit.center(1)+fit.semiAxes(1)*sx, ...
    fit.center(2)+fit.semiAxes(2)*sy,fit.center(3)+fit.semiAxes(3)*sz, ...
    'FaceColor',[0.1,0.4,0.9],'FaceAlpha',0.4,'EdgeColor','none','DisplayName','Dopasowanie BVLS');
% Ground truth is visible only for assessment; it is never passed to the fitter.
[tx,ty,tz]=sphere(18);
mesh(right,trueCenter(1)+trueSemiAxes(1)*tx,trueCenter(2)+trueSemiAxes(2)*ty, ...
    trueCenter(3)+trueSemiAxes(3)*tz,'FaceColor','none','EdgeColor',[0.1,0.6,0.2], ...
    'DisplayName','Prawdziwa elipsoida');
title(right,sprintf('Wynik BVLS | RMS promienia %.4f | ograniczenie aktywne: %d', ...
    fit.radialRms,fit.boundLimited));
legend(right,'show','Location','best');
% Same axis limits/camera on both panels, including the unobserved half.
lowerLimit=min([trueCenter-trueSemiAxes;fit.center-fit.semiAxes;min(points,[],1)],[],1);
upperLimit=max([trueCenter+trueSemiAxes;fit.center+fit.semiAxes;max(points,[],1)],[],1);
margin=0.05*(upperLimit-lowerLimit);
for ax=[left,right]
    grid(ax,'on'); axis(ax,'equal'); view(ax,35,25);
    xlabel(ax,'X [mgauss]'); ylabel(ax,'Y [mgauss]'); zlabel(ax,'Z [mgauss]');
    xlim(ax,[lowerLimit(1)-margin(1),upperLimit(1)+margin(1)]);
    ylim(ax,[lowerLimit(2)-margin(2),upperLimit(2)+margin(2)]);
    zlim(ax,[lowerLimit(3)-margin(3),upperLimit(3)+margin(3)]);
end
sgtitle(layout,sprintf('Prawda: srodek [%g %g %g], polosie [%g %g %g] mgauss', ...
    trueCenter,trueSemiAxes));
