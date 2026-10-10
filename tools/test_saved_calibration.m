% Fit real saved_data recordings using the unchanged robot BVLS MATLAB port.
% Input CSV files and the robot's calibration files are never modified.
showFigures=true;
exportResults=true;
scriptDirectory=fileparts(mfilename('fullpath'));
addpath(scriptDirectory);
dataDirectory=fullfile(scriptDirectory,'..','saved_data');
outputDirectory=fullfile(scriptDirectory,'..','build','calibration_saved_data');
fileNames={'mag_base.csv','mag_rod.csv','mag_skull.csv'};
sensorNames={'Base','Neck','Head'};
if exportResults && ~isfolder(outputDirectory), mkdir(outputDirectory); end
delete(findall(groot,'Type','figure','Tag','RobotSavedCalibration'));
visibility='on'; if ~showFigures, visibility='off'; end
summary=table();
for i=1:numel(fileNames)
    path=fullfile(dataDirectory,fileNames{i});
    T=readtable(path,'Delimiter',',');
    assert(all(ismember({'index','mx','my','mz'},T.Properties.VariableNames)), ...
        'Unexpected header: %s',path);
    assert(all(isfinite(T.index)) && all(diff(T.index)==1), ...
        'Nonconsecutive/invalid indices in %s',path);
    points=double(single(T{:,{'mx','my','mz'}})); % C++ float input precision
    assert(all(isfinite(points(:))), 'Invalid point in %s',path);
    assert(size(points,1)<=20000, 'More than 20000 points in %s',path);
    fprintf('\n=== %s: %d points ===\n',sensorNames{i},size(points,1));
    try
        fit=fit_ellipsoid_robot(points);
    catch exception
        fprintf(2,'FIT FAILED: %s\n',exception.message);
        continue;
    end
    corrected=(points-fit.center)./fit.semiAxes;
    radius=sqrt(sum(corrected.^2,2));
    radialResidual=radius-1;
    mseNormalized=mean(radialResidual.^2); % Dimensionless, robot radialRms^2
    rmseNormalized=sqrt(mseNormalized);
    % Actual minimized objective, before converting quadratic to center/radii.
    u=(points-fit.origin)/fit.scale;
    algebraicResidual=[u.^2,u]*fit.coefficients-1;
    mseAlgebraic=mean(algebraicResidual.^2);
    % Radial projection in original units (NOT shortest orthogonal distance).
    valid=radius>eps;
    displacement=points(valid,:)-fit.center;
    surfacePoint=fit.center+displacement./radius(valid);
    mseRadialUnits=mean(sum((points(valid,:)-surfacePoint).^2,2));
    rmseRadialUnits=sqrt(mseRadialUnits);
    maxRadialResidual=max(abs(radialResidual));
    fprintf('Center: %.6f %.6f %.6f\n',fit.center);
    fprintf('Semi-axes: %.6f %.6f %.6f\n',fit.semiAxes);
    fprintf('Normalized radial MSE: %.9g; RMSE: %.6f (%.3f%%)\n', ...
        mseNormalized,rmseNormalized,100*rmseNormalized);
    fprintf('Radial MSE [CSV units^2]: %.9g; RMSE [CSV units]: %.6f\n', ...
        mseRadialUnits,rmseRadialUnits);
    fprintf('Algebraic MSE (BVLS objective): %.9g\n',mseAlgebraic);
    fprintf('Bound limited: %d; iterations: %d; max normalized radial error: %.5f\n', ...
        fit.boundLimited,fit.iterations,maxRadialResidual);
    if fit.boundLimited
        fprintf(2,'WARNING: coefficient bounds are active; the fit may be poorly constrained.\n');
    end
    row=table(string(sensorNames{i}),size(points,1),fit.center(1),fit.center(2),fit.center(3), ...
        fit.semiAxes(1),fit.semiAxes(2),fit.semiAxes(3),mseNormalized,rmseNormalized, ...
        mseRadialUnits,rmseRadialUnits,mseAlgebraic,fit.boundLimited, ...
        'VariableNames',{'sensor','count','x0','y0','z0','a','b','c','mse_normalized', ...
        'rmse_normalized','mse_radial_csv_units','rmse_radial_csv_units','mse_algebraic','bound_limited'});
    summary=[summary;row]; %#ok<AGROW>
    fig=figure('Name',['BVLS saved_data - ',sensorNames{i}],'NumberTitle','off', ...
        'Tag','RobotSavedCalibration','Visible',visibility,'Color','w','Position',[100,100,1400,650]);
    layout=tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
    left=nexttile(layout,1);
    scatter3(left,points(:,1),points(:,2),points(:,3),5,[0.85,0.15,0.15],'filled');
    title(left,sprintf('%s: %d punktow z CSV',sensorNames{i},size(points,1)));
    right=nexttile(layout,2); hold(right,'on');
    [sx,sy,sz]=sphere(60);
    surf(right,fit.center(1)+fit.semiAxes(1)*sx,fit.center(2)+fit.semiAxes(2)*sy, ...
        fit.center(3)+fit.semiAxes(3)*sz,'FaceColor',[0.1,0.4,0.9],'FaceAlpha',0.3, ...
        'EdgeColor','none','DisplayName','Elipsoida BVLS');
    scatter3(right,points(:,1),points(:,2),points(:,3),4,[0.85,0.15,0.15], ...
        'filled','DisplayName','Pomiary');
    title(right,sprintf('MSE radialne = %.5g | RMSE = %.2f%% | granica BVLS: %d', ...
        mseNormalized,100*rmseNormalized,fit.boundLimited));
    legend(right,'show','Location','best');
    low=min([min(points,[],1);fit.center-fit.semiAxes],[],1);
    high=max([max(points,[],1);fit.center+fit.semiAxes],[],1);
    margin=0.05*(high-low);
    for ax=[left,right]
        grid(ax,'on'); axis(ax,'equal'); view(ax,35,25);
        xlabel(ax,'X [jednostki CSV]'); ylabel(ax,'Y [jednostki CSV]'); zlabel(ax,'Z [jednostki CSV]');
        xlim(ax,[low(1)-margin(1),high(1)+margin(1)]);
        ylim(ax,[low(2)-margin(2),high(2)+margin(2)]);
        zlim(ax,[low(3)-margin(3),high(3)+margin(3)]);
    end
    sgtitle(layout,sprintf('%s | srodek [%.2f %.2f %.2f] | polosie [%.2f %.2f %.2f]', ...
        sensorNames{i},fit.center,fit.semiAxes));
    if exportResults
        exportgraphics(fig,fullfile(outputDirectory,[sensorNames{i},'.png']),'Resolution',120);
    end
end
disp(summary);
fprintf('MSE evaluates fit to these samples, not error against a known true ellipsoid.\n');
fprintf('No smoothing, weighting or outlier rejection was applied.\n');
if exportResults && ~isempty(summary)
    writetable(summary,fullfile(outputDirectory,'fit_summary.csv'));
end
