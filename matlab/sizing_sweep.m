function table = sizing_sweep(outdir)
% Sweep spring stiffness, touchdown leg length and hop height for hopping in
% place, and write one row per case to sizing_sweep.csv.
p = default_params();
heights = [0.05 0.10 0.15 0.18];
stiffness = [500 600 700 800 900];
lengths = [0.16 0.17 0.18];

names = {'height_cm', 'k_N_per_m', 'r0_cm', 'stance_ms', 'flight_ms', 'compression_cm', ...
         'r_min_cm', 'force_N', 'knee_Nm', 'motor_Nm', 'current_A', 'direct_drive_A', ...
         'motor_rpm', 'voltage_V', 'heat_J_per_hop', 'mean_heat_W', 'feasible'};
table = [];
for r0 = lengths
    for h = heights
        for k = stiffness
            q = p; q.r0 = r0; q.k = k;
            sim = slip_sim(q, h, 0, 0);
            s = leg_loads(q, sim);
            feasible = min(sim.r) > q.r_min && max(s.i_motor) < q.i_limit && ...
                       all(abs(s.tau_motor) <= motor_limit(q, s.w_motor) | s.tau_motor .* s.w_motor > 0);
            table(end + 1, :) = [100 * h, k, 100 * r0, 1000 * sim.t_stance, 1000 * sim.t_flight, ...
                100 * sim.compression, 100 * min(sim.r), max(sim.force), max(s.tau_knee), ...
                max(s.tau_motor), max(s.i_motor), max(s.tau_knee) / q.Kt, ...
                max(abs(s.w_motor)) * 60 / (2 * pi), max(s.voltage), s.heat_knee, ...
                s.heat_knee / (sim.t_stance + sim.t_flight), feasible]; %#ok<AGROW>
        end
    end
end
write_table(fullfile(outdir, 'sizing_sweep.csv'), names, table);
end
