function G = pidGains()
%pidGains Gains of the two-loop PID balance law (models/controllers/PidController.slx).
%   Written by analysis/pidDesign.m, trial 5. Do not edit by hand: change the design script and run it.
%   u = Kp1*theta1 + Kd1*dtheta1 + Kp0*(theta0 - theta0Ref) + Ki0*int(theta0 - theta0Ref) + Kd0*dtheta0,
%   plus the friction compensation uc*tanh(u/uSmooth).
G.Kp1 = 47.84;   % V/rad, pendulum loop, proportional
G.Kd1 = 4.592;   % V s/rad, pendulum loop, derivative (on the estimated dtheta1)
G.Kp0 = 1.223;   % V/rad, arm loop, proportional
G.Ki0 = 0.112;   % V/(rad s), arm loop, integral
G.Kd0 = 1.91;   % V s/rad, arm loop, derivative (on the estimated dtheta0)
G.iLimit = 3;   % V, clamp on the arm integral (anti-windup)
G.resetTheta1 = deg2rad(30);   % rad, the arm integral is held at 0 while |theta1| is larger (not balancing)
G.uc = 1.8;   % V, friction compensation
G.uSmooth = 0.2;   % V, smoothing of the compensation sign
G = rigOverride(G, "pid");   % the rig runs its own values when gainSet is "rig" (params/rigGains.m)
end
