% Load magnetometer data
data = readmatrix('mag_skull.csv');
mx = data(:,1);
my = data(:,2);
mz = data(:,3);

% ============================================================
% Plot raw data — XY, YZ, ZX planes
% ============================================================
figure('Name', 'Raw Magnetometer Data');

subplot(1,3,1);
plot(mx, my, '.', 'MarkerSize', 3, 'Color', [0.2 0.5 1]);
axis equal; grid on;
xlabel('X (uT)'); ylabel('Y (uT)');
title('XY plane');

subplot(1,3,2);
plot(my, mz, '.', 'MarkerSize', 3, 'Color', [0.2 0.5 1]);
axis equal; grid on;
xlabel('Y (uT)'); ylabel('Z (uT)');
title('YZ plane');

subplot(1,3,3);
plot(mz, mx, '.', 'MarkerSize', 3, 'Color', [0.2 0.5 1]);
axis equal; grid on;
xlabel('Z (uT)'); ylabel('X (uT)');
title('ZX plane');

% ============================================================
% Hard iron calibration
% ============================================================
hard_iron = [mean(mx); mean(my); mean(mz)];
fprintf('Hard iron offset:\n  X = %.4f\n  Y = %.4f\n  Z = %.4f\n', ...
    hard_iron(1), hard_iron(2), hard_iron(3));

mx_c = mx - hard_iron(1);
my_c = my - hard_iron(2);
mz_c = mz - hard_iron(3);

% ============================================================
% Soft iron calibration
% ============================================================
A = [mx_c.^2, my_c.^2, mz_c.^2, ...
     mx_c.*my_c, mx_c.*mz_c, my_c.*mz_c];
b_vec = ones(size(mx_c));
coeffs = A \ b_vec;

M = [coeffs(1)        coeffs(4)/2    coeffs(5)/2;
     coeffs(4)/2      coeffs(2)      coeffs(6)/2;
     coeffs(5)/2      coeffs(6)/2    coeffs(3)  ];

[V, D] = eig(M);
soft_iron = V * diag(1./sqrt(diag(D))) * V';

mag_data_c = [mx_c, my_c, mz_c];
mag_cal = (soft_iron * mag_data_c')';
scale = mean(sqrt(sum(mag_cal.^2, 2)));
soft_iron = soft_iron / scale;

fprintf('\nSoft iron matrix:\n');
fprintf('  [%.6f  %.6f  %.6f]\n', soft_iron(1,:));
fprintf('  [%.6f  %.6f  %.6f]\n', soft_iron(2,:));
fprintf('  [%.6f  %.6f  %.6f]\n', soft_iron(3,:));

% ============================================================
% Apply calibration
% ============================================================
mag_cal = (soft_iron * [mx_c, my_c, mz_c]')';
mx_cal = mag_cal(:,1);
my_cal = mag_cal(:,2);
mz_cal = mag_cal(:,3);

% radius of calibrated sphere
r = mean(sqrt(mx_cal.^2 + my_cal.^2 + mz_cal.^2));

% circle for overlaying on 2D plots
theta = linspace(0, 2*pi, 360);
cx = r * cos(theta);
cy = r * sin(theta);

% ============================================================
% Plot calibrated data — XY, YZ, ZX planes with red circle
% ============================================================
figure('Name', 'Calibrated Magnetometer Data');

subplot(1,3,1);
hold on;
plot(mx_cal, my_cal, '.', 'MarkerSize', 3, 'Color', [0.2 0.5 1]);
plot(cx, cy, 'r-', 'LineWidth', 1.5);
hold off;
axis equal; grid on;
xlabel('X (uT)'); ylabel('Y (uT)');
title('XY plane calibrated');

subplot(1,3,2);
hold on;
plot(my_cal, mz_cal, '.', 'MarkerSize', 3, 'Color', [0.2 0.5 1]);
plot(cx, cy, 'r-', 'LineWidth', 1.5);
hold off;
axis equal; grid on;
xlabel('Y (uT)'); ylabel('Z (uT)');
title('YZ plane calibrated');

subplot(1,3,3);
hold on;
plot(mz_cal, mx_cal, '.', 'MarkerSize', 3, 'Color', [0.2 0.5 1]);
plot(cx, cy, 'r-', 'LineWidth', 1.5);
hold off;
axis equal; grid on;
xlabel('Z (uT)'); ylabel('X (uT)');
title('ZX plane calibrated');

% ============================================================
% 3D plots — raw and calibrated with red sphere
% ============================================================
figure('Name', '3D Magnetometer Data');

subplot(1,2,1);
plot3(mx, my, mz, '.', 'MarkerSize', 3, 'Color', [0.2 0.5 1]);
axis equal; grid on;
xlabel('X (uT)'); ylabel('Y (uT)'); zlabel('Z (uT)');
title('Raw');
rotate3d on;

subplot(1,2,2);
hold on;
plot3(mx_cal, my_cal, mz_cal, '.', 'MarkerSize', 3, 'Color', [0.2 0.5 1]);

% draw red wireframe sphere
[sx, sy, sz] = sphere(30);
surf(r*sx, r*sy, r*sz, ...
    'FaceAlpha', 0, ...
    'EdgeColor', 'r', ...
    'EdgeAlpha', 0.3, ...
    'LineWidth', 0.5);
hold off;
axis equal; grid on;
xlabel('X (uT)'); ylabel('Y (uT)'); zlabel('Z (uT)');
title('Calibrated');
rotate3d on;

% ============================================================
% Print values to paste into Config
% ============================================================
fprintf('\n// Paste into Lsm6ds3Device::Config:\n');
fprintf('cfg.mag_offset = glm::vec3(%.6ff, %.6ff, %.6ff);\n', ...
    hard_iron(1), hard_iron(2), hard_iron(3));
fprintf('cfg.mag_matrix = glm::mat3(\n');
fprintf('    %.6ff, %.6ff, %.6ff,\n', soft_iron(1,1), soft_iron(1,2), soft_iron(1,3));
fprintf('    %.6ff, %.6ff, %.6ff,\n', soft_iron(2,1), soft_iron(2,2), soft_iron(2,3));
fprintf('    %.6ff, %.6ff, %.6ff);\n', soft_iron(3,1), soft_iron(3,2), soft_iron(3,3));