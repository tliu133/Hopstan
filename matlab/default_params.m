function p = default_params()
% Parameters of the SLIP sizing study. Motor data: MAD 5010 110KV, torque
% constant and resistance as measured in the Berkeley Humanoid Lite project.
p.g  = 9.81;
p.m  = 0.90;        % robot mass, kg
p.l  = 0.10;        % thigh and shank length, m
p.r0 = 0.17;        % leg length at touchdown, m
p.k  = 700;         % virtual spring, N/m
p.N  = 3;           % capstan ratio
p.Kt = 0.1176;      % N*m/A (current amplitude)
p.R  = 0.62;        % phase resistance, ohm
p.Vbus = 24;        % V
p.i_board = 40;     % A, peak rating of the driver board
p.i_limit = 20;     % A, firmware limit
p.r_min = 0.07;     % folded leg, m
end
