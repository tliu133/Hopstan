function out = slip_sim(p, h, vx, alpha)
% One hop of the planar spring-loaded inverted pendulum, apex to apex.
%   h      foot clearance at the apex with the leg at its touchdown length, m
%   vx     forward speed at the apex, m/s
%   alpha  touchdown angle, rad, positive with the foot ahead of the hip
% In stance the coordinates are the leg length r and the angle th of the hip
% about the foot, measured from the vertical and positive forward.
z_td = p.r0 * cos(alpha);
drop = p.r0 + h - z_td;
if drop <= 0
    error('slip_sim:height', 'the apex is below the touchdown height');
end
vz = -sqrt(2 * p.g * drop);
th0 = -alpha;
er = [sin(th0); cos(th0)];            % foot to hip
et = [cos(th0); -sin(th0)];
v = [vx; vz];
y0 = [p.r0; er' * v; th0; (et' * v) / p.r0];

opts = odeset('RelTol', 1e-9, 'AbsTol', 1e-10, 'MaxStep', 1e-3, ...
              'Events', @(t, y) liftoff(t, y, p));
[t, y] = ode45(@(t, y) stance(t, y, p), [0 1], y0, opts);

out.t = t;
out.r = y(:, 1);  out.dr = y(:, 2);
out.th = y(:, 3); out.dth = y(:, 4);
out.force = p.k * (p.r0 - out.r);
out.t_stance = t(end);
out.compression = p.r0 - min(out.r);

er = [sin(y(end, 3)); cos(y(end, 3))];
et = [cos(y(end, 3)); -sin(y(end, 3))];
v = er * y(end, 2) + et * y(end, 1) * y(end, 4);
z = y(end, 1) * er(2);
out.vx_next = v(1);
out.h_next = z + max(v(2), 0)^2 / (2 * p.g) - p.r0;
out.t_flight = (sqrt(2 * p.g * drop) + max(v(2), 0)) / p.g;
out.completed = t(end) < 1 && v(2) > 0;
end

function dy = stance(~, y, p)
r = y(1); dr = y(2); th = y(3); dth = y(4);
dy = [dr; p.k / p.m * (p.r0 - r) - p.g * cos(th) + r * dth^2; ...
      dth; (p.g * sin(th) - 2 * dr * dth) / r];
end

function [value, terminal, direction] = liftoff(~, y, p)
% Leg back at its rest length, or the hip at the ground (a fall).
value = [y(1) - p.r0; y(1) * cos(y(3)) - 0.02];
terminal = [1; 1];
direction = [1; -1];
end
