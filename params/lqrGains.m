function G = lqrGains()
%lqrGains Gains of the LQR balance law (models/controllers/lqrLaw.m).
%   Written by analysis/lqrDesign.m, trial 8: Bryson limits theta0 180 deg, theta1 12 deg, dtheta0 3 rad/s, dtheta1 1.5 rad/s, u 2.4 V.
%   Do not edit by hand: change the trial in the design script and run it.
G.K = [-0.691829 -45.7816 -2.34315 -3.95274];   % V/rad, V/rad, V/(rad/s), V/(rad/s)
G.uc = 1.8;   % V, friction compensation
G.uSmooth = 0.2;   % V, smoothing of the compensation sign
G = rigOverride(G, "lqr");   % the rig runs its own values when gainSet is "rig" (params/rigGains.m)
end
