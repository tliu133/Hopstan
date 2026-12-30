function tau = motor_limit(p, w)
% Torque limit at speed w: phase voltage amplitude Vbus/sqrt(3), back-EMF
% amplitude Kt/1.5*w, and the current limit of the firmware.
i = (p.Vbus / sqrt(3) - p.Kt / 1.5 * abs(w)) / p.R;
tau = p.Kt * min(max(i, 0), p.i_limit);
end
