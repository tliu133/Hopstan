function table = touchdown_angle_sweep(outdir)
% Touchdown angle that repeats the hop at each forward speed, compared with
% the neutral point v*Ts/2 used by the controller.
p = default_params();
speeds = 0:0.1:0.8;
heights = [0.05 0.10 0.18];
table = [];
for h = heights
    guess = 0;
    for v = speeds
        if v == 0
            alpha = 0;
        else
            f = @(a) speed_change(p, h, v, a);
            lo = max(guess - 0.02, 1e-4); hi = guess + 0.12;
            alpha = fzero(f, [lo hi], optimset('TolX', 1e-8));
        end
        sim = slip_sim(p, h, v, alpha);
        neutral = asin(v * sim.t_stance / 2 / p.r0);
        table(end + 1, :) = [100 * h, v, alpha * 180 / pi, 100 * p.r0 * sin(alpha), ...
            neutral * 180 / pi, 1000 * sim.t_stance, sim.vx_next - v, 100 * (sim.h_next - h)]; %#ok<AGROW>
        guess = alpha;
    end
end
write_table(fullfile(outdir, 'touchdown_angle.csv'), {'height_cm', 'speed_m_per_s', 'angle_deg', ...
    'foot_cm', 'neutral_deg', 'stance_ms', 'speed_error', 'height_error_cm'}, table);
end

function dv = speed_change(p, h, v, a)
sim = slip_sim(p, h, v, a);
dv = sim.vx_next - v;
end
