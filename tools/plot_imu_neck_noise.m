% Szum IMU neck przy nieruchomym robocie (dane z imu_debug.csv z 23.10, 497 probek, ok. 16 s).
% Wejscie: imu_neck_static.csv (katalog glowny Robot-FTDI).
% Jedno okno 3x3: wiersze akcelerometr, zyroskop, magnetometr; kolumny osie X, Y, Z.
% Rysunek ma rozmiar szerokosci strony LaTeX i jest eksportowany do wektorowego PDF.
% Plik zapisany w UTF-8 (polskie znaki), wymaga MATLAB R2020a lub nowszego.

clear; clc;

FIG_WIDTH_CM  = 16;     % szerokosc rysunku = \textwidth (wstawiac z width=\textwidth)
FIG_HEIGHT_CM = 15;
FONT_SIZE     = 8;      % w pt; przy width=\textwidth zostaje w dokumencie bez skalowania
EXPORT_PDF    = true;   % zapis do imu_neck_noise.pdf obok skryptu

here = fileparts(mfilename('fullpath'));
T = readtable(fullfile(here, '..', 'imu_neck_static.csv'));

MAG_LSB_PER_GAUSS = 6842;               % LIS3MDL, zakres +-4 Gs
t = T.t_s;
mag = [T.mag_x_lsb T.mag_y_lsb T.mag_z_lsb] / MAG_LSB_PER_GAUSS * 1000;   % mGs
acc = [T.accel_x_g T.accel_y_g T.accel_z_g];
gyr = [T.gyro_x_dps T.gyro_y_dps T.gyro_z_dps];

signals = {acc, 'Akcelerometr', 'g',   '%.4f';
           gyr, 'Żyroskop',     '°/s', '%.3f';
           mag, 'Magnetometr',  'mGs', '%.1f'};
axesNames = {'X', 'Y', 'Z'};

fprintf('IMU neck, %d próbek, %.1f s, średnie dt = %.1f ms\n\n', height(T), t(end) - t(1), 1000 * mean(diff(t)));
fprintf('%-16s %12s %12s\n', 'sygnał', 'średnia', 'odch. std');

fig = figure('Name', 'IMU neck - szum', 'Color', 'w', 'Units', 'centimeters', ...
    'Position', [2 2 FIG_WIDTH_CM FIG_HEIGHT_CM]);
layout = tiledlayout(fig, 3, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
for r = 1:3
    for k = 1:3
        ax = nexttile(layout);
        name = sprintf('%s %s', signals{r, 2}, axesNames{k});
        plotWithMean(ax, t, signals{r, 1}(:, k), name, axesNames{k}, signals{r, 3}, signals{r, 4}, FONT_SIZE);
        if k == 1, ylabel(ax, sprintf('%s [%s]', signals{r, 2}, signals{r, 3})); end
        if r == 3, xlabel(ax, 't [s]'); else, ax.XTickLabel = {}; end
    end
end

if EXPORT_PDF
    out = fullfile(here, 'imu_neck_noise.pdf');
    exportgraphics(fig, out, 'ContentType', 'vector', 'BackgroundColor', 'white');
    fprintf('\nZapisano %s\n', out);
end

function plotWithMean(ax, t, y, name, axisName, unit, fmt, fontSize)
    m = mean(y); s = std(y);
    plot(ax, t, y, '-', 'Color', [0.00 0.35 0.75], 'LineWidth', 0.5); hold(ax, 'on');
    yline(ax, m, '-', 'Color', [0.85 0.10 0.10], 'LineWidth', 1.0);
    hold(ax, 'off'); grid(ax, 'on'); box(ax, 'on');
    set(ax, 'FontSize', fontSize, 'TitleFontSizeMultiplier', 1.0, 'LabelFontSizeMultiplier', 1.0, ...
        'TickLabelInterpreter', 'tex', 'XLim', [t(1) t(end)]);
    title(ax, sprintf(['%s:  \\mu = ' fmt ',  \\sigma = ' fmt ' %s'], axisName, m, s, unit), 'FontWeight', 'normal');
    fprintf(['%-16s ' strrep(fmt, '%', '%12') ' ' strrep(fmt, '%', '%12') ' %s\n'], name, m, s, unit);
end
