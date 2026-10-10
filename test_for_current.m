% Motor current simulation using state space / transfer function
% L = 0.85mH, R = 2.5 ohm, V = 12V, 25% duty cycle, 1kHz PWM

L    = 0.85e-3;  % H
R    = 2.5;      % ohm
V    = 12;       % V

f_pwm = 1000;         % Hz
T_pwm = 1/f_pwm;     % 1ms period
duty  = 0.25;         % 25%
t_on  = duty   * T_pwm;
t_off = (1-duty) * T_pwm;

% time vector — 5 periods, 100ns resolution
dt    = 1e-7;
t     = 0:dt:5*T_pwm;

% PWM voltage signal — freewheel during off (0V)
V_pwm = zeros(1, length(t));
for k = 1:length(t)
    t_mod = mod(t(k), T_pwm);
    if t_mod < t_on
        V_pwm(k) = V;
    else
        V_pwm(k) = 0;  % freewheel
    end
end

% state space system
A = -R/L;
B = 1/L;
C = 1;
D = 0;

sys = ss(A, B, C, D);

% simulate with lsim
[i, t_out] = lsim(sys, V_pwm, t);

% print stats
fprintf('Peak current:    %.3f A\n', max(i));
fprintf('Average current: %.3f A\n', mean(i(round(end/2):end)));
fprintf('Time constant:   %.3f ms\n', (L/R) * 1e3);

% plot
figure;

subplot(2,1,1);
plot(t * 1e3, V_pwm, 'r', 'LineWidth', 1.5);
xlabel('Time (ms)');
ylabel('Voltage (V)');
title('Applied voltage — 12V, 25% duty cycle, 1kHz, freewheel');
grid on;
ylim([-2 14]);

subplot(2,1,2);
plot(t_out * 1e3, i, 'b', 'LineWidth', 1.5);
xlabel('Time (ms)');
ylabel('Current (A)');
title('Motor current — L=0.85mH, R=2.5\Omega');
grid on;



% instantaneous power
P_inst = i' .* V_pwm;

% running average power over one PWM cycle
n_cycle = round(T_pwm / dt);
P_avg   = zeros(1, length(t));
for k = 1:length(t)
    start_idx = max(1, k - n_cycle + 1);
    P_avg(k)  = mean(P_inst(start_idx:k));
end

subplot(3,1,1);
plot(t * 1e3, V_pwm, 'r', 'LineWidth', 1.5);
xlabel('Time (ms)'); ylabel('Voltage (V)');
title('Applied voltage — 12V, 25% duty cycle, 1kHz');
grid on; ylim([-2 14]);

subplot(3,1,2);
plot(t_out * 1e3, i, 'b', 'LineWidth', 1.5);
xlabel('Time (ms)'); ylabel('Current (A)');
title('Motor current — L=0.85mH, R=2.5\Omega');
grid on;

% instantaneous power
P_inst  = i' .* V_pwm;
P_heat  = (i'.^2) * R;

% running average over one PWM cycle
n_cycle = round(T_pwm / dt);
P_avg   = zeros(1, length(t));
P_avg_heat = zeros(1, length(t));
for k = 1:length(t)
    start_idx = max(1, k - n_cycle + 1);
    P_avg(k)      = mean(P_inst(start_idx:k));
    P_avg_heat(k) = mean(P_heat(start_idx:k));
end

figure;

subplot(3,1,1);
plot(t * 1e3, V_pwm, 'r', 'LineWidth', 1.5);
xlabel('Time (ms)'); ylabel('Voltage (V)');
title('Applied voltage — 12V, 25% duty cycle, 1kHz');
grid on; ylim([-2 14]);

subplot(3,1,2);
plot(t_out * 1e3, i, 'b', 'LineWidth', 1.5);
xlabel('Time (ms)'); ylabel('Current (A)');
title('Motor current — L=0.85mH, R=2.5\Omega');
grid on;

subplot(3,1,3);
hold on;
plot(t * 1e3, P_avg,      'g', 'LineWidth', 1.5);
plot(t * 1e3, P_avg_heat, 'r', 'LineWidth', 1.5);
hold off;
xlabel('Time (ms)'); ylabel('Power (W)');
title('Average apparent power vs heat dissipation');
legend('Apparent power (ui)', 'Heat dissipation (i^2R)');
grid on;

fprintf('Steady state apparent power: %.3f W\n', mean(P_avg(round(end/2):end)));
fprintf('Steady state heat dissipation: %.3f W\n', mean(P_avg_heat(round(end/2):end)));          