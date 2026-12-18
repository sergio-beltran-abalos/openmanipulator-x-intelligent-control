function metrics = validate_reported_pi(output_png)
% Evaluate the published PI gains with the recovered Simulink model.
source_dir = fileparts(mfilename('fullpath'));
prepare_data();
assignin('base', 'Kp', 92.7);
assignin('base', 'Ki', 8.99);
out = sim(fullfile(source_dir, 'simulacion_narxito_cl_2025b_ppt.slx'), ...
    'ReturnWorkspaceOutputs', 'on');
reference = evalin('base', 'pos_ts');
t = out.q.Time(:);
q = out.q.Data(:);
qref = interp1(reference.Time(:), reference.Data(:), t, 'previous');
valid = isfinite(q) & isfinite(qref);
assert(any(valid), 'No valid aligned simulation samples.');
metrics.rmse_rad = sqrt(mean((qref(valid) - q(valid)).^2));
metrics.valid_samples = nnz(valid);
metrics.total_samples = numel(valid);
fprintf('Recovered PI model RMSE: %.5f rad (%d/%d valid samples)\n', ...
    metrics.rmse_rad, metrics.valid_samples, metrics.total_samples);
if nargin > 0
    fig = figure('Visible', 'off', 'Position', [100 100 1100 600], 'Color', 'w');
    plot(t(valid), qref(valid), '--', 'Color', [0.30 0.33 0.40], 'LineWidth', 1.7);
    hold on
    plot(t(valid), q(valid), 'Color', [0.08 0.38 0.65], 'LineWidth', 1.6);
    grid on
    xlabel('Time (s)');
    ylabel('Joint 4 angle (rad)');
    title(sprintf('Recovered GA-PI model | RMSE %.5f rad', metrics.rmse_rad));
    legend('Reference', 'Simulated response', 'Location', 'best');
    exportgraphics(fig, output_png, 'Resolution', 160);
    close(fig);
end
end
