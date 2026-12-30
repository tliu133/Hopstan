% Regenerates everything in matlab/results. Works in MATLAB and in Octave:
%   octave --no-gui matlab/run_all.m
here = fileparts(mfilename('fullpath'));
addpath(here);
outdir = fullfile(here, 'results');
if ~exist(outdir, 'dir'), mkdir(outdir); end

sweep = sizing_sweep(outdir);
fprintf('hopping in place, touchdown length 17 cm\n');
fprintf('%7s %6s %8s %8s %7s %7s %7s %7s\n', 'height', 'k', 'stance', 'compr.', 'force', 'knee', 'motor', 'current');
sel = sweep(abs(sweep(:, 3) - 17) < 1e-6 & (sweep(:, 1) == 10 | sweep(:, 1) == 18), :);
fprintf('%5.0fcm %6.0f %6.0fms %6.1fcm %6.0fN %6.1fNm %5.1fNm %6.1fA\n', sel(:, [1 2 4 6 8 9 10 11])');

margin = torque_speed_plot(outdir);
fprintf('smallest torque margin while extending: %.2f N*m\n', margin);

td = touchdown_angle_sweep(outdir);
i = find(td(:, 1) == 18 & abs(td(:, 2) - 0.6) < 1e-9);
fprintf('0.6 m/s at 18 cm: touchdown angle %.1f deg, foot %.1f cm ahead\n', td(i, 3), td(i, 4));
