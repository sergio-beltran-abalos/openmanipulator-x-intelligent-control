%% Cargar datos
clear all; close all; clc;
data = readtable('hw_pid_narx_log.csv');

t = data.t;
ref = data.setpoint_rad;
pos = data.pos_rad;

%% Gráfica de seguimiento
figure;
plot(t, ref, 'r--', 'LineWidth', 2);
hold on;
plot(t, pos, 'b', 'LineWidth', 1.5);
grid on;

xlabel('Tiempo [s]');
ylabel('Posición [rad]');
title('Seguimiento de referencia');
legend('Referencia','Posición medida','Location','best');
