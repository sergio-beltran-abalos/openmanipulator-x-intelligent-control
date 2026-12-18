clear
clc
close all
%% ==========================================================
% PREPARAR VARIABLES
%% ==========================================================
T = readtable('hw_sin_torque_joint4full.csv');
t0 = 2.010151;
T = T(T.t>=t0,:);
t = T.t;
Ts_muestreo = mean(diff(t));
u = T.curr_meas4;
q = T.q4;
qref = T.pos_ref4;
dq = T.dq4;
dqref = T.dq_ref4;
e = qref-q;

% SUPUESTO DE UNIDADES (no especificado en el dataset):
% Se asume que 'curr_meas4' esta en miliamperios [mA], ya convertido por
% el driver (a diferencia de otros logs del proyecto donde la variable
% se llamaba explicitamente '..._ticks'). Esto se usa unicamente para
% poner en contexto la magnitud de la corriente resultante al final;
% no afecta el calculo de RMSE en si.

u_ts = timeseries(u,t);
y_medido = timeseries(q,t);
pos_ts = timeseries(qref,t);
dqref_ts = timeseries(dqref,t);
assignin('base','u_ts',u_ts);
assignin('base','y_medido',y_medido);
assignin('base','pos_ts',pos_ts);
assignin('base','dqref_ts',dqref_ts);
assignin('base','Ts',Ts_muestreo);
fprintf('Duración datos: %.2f s  (usar como StopTime del modelo)\n', t(end)-t(1));

%% ==========================================================
% PARAMETROS GA — SOLO CONTROLADOR PI (Kp, Ki)
%% ==========================================================
% JUSTIFICACION de los limites de busqueda (lb, ub):
%   - lb = [0, 0]: un PI fisicamente estable requiere Kp>=0 y Ki>=0;
%     una ganancia negativa invertiria el signo de la correccion y
%     el lazo se volveria inestable por construccion (no tiene sentido
%     explorar esa region).
%   - ub(1)=250 (Kp): en una corrida previa con PID+FF, el GA convergio
%     a Kp=117. Se amplia el techo a ~2x ese valor porque, al quitar el
%     termino derivativo (Kd) y el feedforward (Kff), el PI puro suele
%     necesitar mas ganancia proporcional para compensar la falta de
%     esos terminos y mantener una respuesta rapida.
%   - ub(2)=40 (Ki): en la corrida previa Ki convergio a 9.1. Se deja un
%     margen amplio (~4x) porque el termino integral es el que corrige
%     el error en estado estacionario sin el apoyo del feedforward;
%     conviene que el GA tenga espacio para aumentarlo si lo necesita,
%     sin dejarlo tan alto que garantice inestabilidad por sobre-
%     integracion (wind-up). Valores mucho mayores rara vez son
%     necesarios en lazos de posicion con este tipo de actuador.
lb = [0   0];
ub = [250 40];

% JUSTIFICACION de nPop y nGen:
%   - Con solo 2 variables de diseño (antes eran 4 con PID+FF), el
%     espacio de busqueda es mucho mas simple. Una regla practica para
%     GA es usar una poblacion de entre 10x y 20x el numero de variables
%     de decision; aqui se usa nPop=20 (10x el numero de variables),
%     suficiente para mantener diversidad genetica sin gastar tiempo de
%     computo innecesario en un espacio de busqueda de baja dimension.
%   - nGen=30: al ser un problema mas simple que el de 4 variables (que
%     usaba 20 generaciones), se dan mas generaciones (30) porque cada
%     una es computacionalmente mas barata de explorar (menos
%     combinaciones posibles) y para asegurar convergencia clara del
%     costo antes de detenerse.
nPop = 20;
nGen = 30;

%% ==========================================================
% ALGORITMO GENETICO
%% ==========================================================
opts = optimoptions('ga');
opts.PopulationSize = nPop;
opts.MaxGenerations = nGen;
opts.Display = 'iter';
[xbest,fbest] = ga(@fitness,...
                   2,...              % Kp, Ki unicamente
                   [],[],[],[],...
                   lb,...
                   ub,...
                   [],...
                   opts);
fprintf('\n');
fprintf('===============================\n');
fprintf('Kp  = %.4f\n',xbest(1));
fprintf('Ki  = %.4f\n',xbest(2));
fprintf('Costo = %.6f\n',fbest);
fprintf('===============================\n');

%% ==========================================================
% VALIDACION FINAL
%% ==========================================================
assignin('base','Kp',xbest(1));
assignin('base','Ki',xbest(2));
out = sim('simulacion_narxito_cl_2025b_ppt.slx');

figure
plot(out.q.Time, out.q.Data, 'LineWidth', 2)
hold on
plot(pos_ts.Time, pos_ts.Data, '--', 'LineWidth', 2)
xlabel('Tiempo [s]')
ylabel('Posición [rad]')
legend('NARX (PI+GA)','Referencia')
grid on
title('Validación PI sintonizado con GA - Junta 4')

%% ==========================================================
% RMSE FINAL (con proteccion contra NaN/desalineacion de tiempo)
%% ==========================================================
t_val    = out.q.Time(:);
q_val    = out.q.Data(:);
qref_val = interp1(pos_ts.Time(:), pos_ts.Data(:), t_val, 'previous');

mask_valido = ~isnan(q_val) & ~isnan(qref_val);
n_descartadas = sum(~mask_valido);
if n_descartadas > 0
    fprintf('Aviso: se descartaron %d muestras con NaN de %d totales.\n', ...
        n_descartadas, numel(q_val));
end

e_val = qref_val(mask_valido) - q_val(mask_valido);

if isempty(e_val)
    error('No hay muestras validas: revisa si la simulacion diverge con Kp=%.2f, Ki=%.2f.', xbest(1), xbest(2));
end

RMSE = sqrt(mean(e_val.^2));
fprintf('\n=== Resultado final: PI + GA, Junta 4 ===\n');
fprintf('Kp = %.4f | Ki = %.4f\n', xbest(1), xbest(2));
fprintf('RMSE = %.5f rad\n', RMSE);
fprintf('==========================================\n');

%%
%% Verificar esfuerzo de control real generado con estas ganancias
u_val = out.corriente.Data;
fprintf('Corriente comandada: max=%.2f | RMS=%.2f | (unidades asumidas: mA)\n', ...
    max(abs(u_val)), sqrt(mean(u_val.^2)));

%% ==========================================================
% FUNCION FITNESS — SOLO PI
%% ==========================================================
function J = fitness(x)
assignin('base','Kp',x(1));
assignin('base','Ki',x(2));
out = sim('simulacion_narxito_cl_2025b_ppt.slx',...
'ReturnWorkspaceOutputs','on');
t = out.error.Time;
e = out.error.Data;
u = out.corriente.Data;

% Indices de desempeño
ITAE = trapz(t, t.*abs(e));   % penaliza error sostenido en el tiempo
U2   = trapz(t, u.^2);        % penaliza esfuerzo de control (energia)

% Pesos: alpha domina (precision es prioridad), gamma es pequeño para
% no sacrificar seguimiento solo por ahorrar corriente, pero suficiente
% para evitar que el GA elija ganancias que saturen el actuador.
alpha = 1;
gamma = 5e-3;

J = alpha*ITAE + gamma*U2;
end
