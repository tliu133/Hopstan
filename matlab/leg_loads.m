function s = leg_loads(p, sim)
% Joint and motor loads along a stance phase of slip_sim.
% The leg has two equal links. phi is the angle between the thigh and the line
% from hip to foot, the knee angle is 2*phi:
%   r = 2 l cos(phi),  tau_knee = F l sin(phi)
c = min(sim.r / (2 * p.l), 1);
phi = acos(c);
s.phi = phi;
s.tau_knee = sim.force .* p.l .* sin(phi);
s.dq_knee = -sim.dr ./ (p.l * sin(phi));       % 2*dphi
s.dq_thigh = sim.dth + s.dq_knee / 2;          % magnitude, body not rotating
s.tau_motor = s.tau_knee / p.N;
% The knee motor sits on the hip axis, so its cable also pulls on the thigh.
% An axial leg force needs no net hip torque: the hip motor has to cancel the
% knee motor torque and carries the same peak load.
s.tau_hip_motor = -s.tau_motor;
s.w_motor = p.N * s.dq_knee;                   % plus the small hip term
s.i_motor = s.tau_motor / p.Kt;
s.heat_knee = trapz(sim.t, s.i_motor .^ 2) * 1.5 * p.R;   % J per hop
s.voltage = abs(s.i_motor * p.R + p.Kt / 1.5 * s.w_motor);
s.v_available = p.Vbus / sqrt(3);
end
