function margin = torque_speed_plot(outdir)
% Knee motor operating points of the stance phase against the torque-speed
% limit. Returns the smallest torque margin of the driving half (N*m).
p = default_params();
heights = [0.10 0.18];
w = linspace(0, 200, 400);
fig = figure('visible', 'off');
hold on;
plot(w, motor_limit(p, w), 'k-', 'LineWidth', 1.5);
colors = [0.12 0.47 0.71; 0.84 0.37 0.0];
labels = {'limit, 24 V bus, 20 A'};
margin = inf;
for i = 1:numel(heights)
    sim = slip_sim(p, heights(i), 0, 0);
    s = leg_loads(p, sim);
    drive = sim.dr > 0;      % the motor delivers power while the leg extends
    plot(abs(s.w_motor(drive)), s.tau_motor(drive), 'Color', colors(i, :), 'LineWidth', 1.5);
    plot(abs(s.w_motor(~drive)), s.tau_motor(~drive), '--', 'Color', colors(i, :));
    labels{end + 1} = sprintf('%.0f cm, extending', 100 * heights(i)); %#ok<AGROW>
    labels{end + 1} = sprintf('%.0f cm, compressing (braking)', 100 * heights(i)); %#ok<AGROW>
    margin = min(margin, min(motor_limit(p, s.w_motor(drive)) - s.tau_motor(drive)));
end
xlabel('motor speed (rad/s)'); ylabel('motor torque (N m)');
title('Knee motor, 700 N/m virtual spring, 3:1');
legend(labels, 'Location', 'northeast'); grid on; ylim([0 2.6]);
print(fig, fullfile(outdir, 'torque_speed.png'), '-dpng', '-r120');
close(fig);
end
