function prepare_data()
% Load the original Joint 4 identification record into the Simulink workspace.
source_dir = fileparts(mfilename('fullpath'));
T = readtable(fullfile(source_dir, 'hw_sin_torque_joint4full.csv'));
T = T(T.t >= 2.010151, :);
t = T.t;
Ts = mean(diff(t));
u_ts = timeseries(T.curr_meas4, t);
y_medido = timeseries(T.q4, t);
pos_ts = timeseries(T.pos_ref4, t);
dqref_ts = timeseries(T.dq_ref4, t);
assignin('base', 'Ts', Ts);
assignin('base', 'u_ts', u_ts);
assignin('base', 'y_medido', y_medido);
assignin('base', 'pos_ts', pos_ts);
assignin('base', 'dqref_ts', dqref_ts);
fprintf('Loaded %d samples; mean interval %.6f s.\n', height(T), Ts);
end
