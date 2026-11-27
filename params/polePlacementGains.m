function G = polePlacementGains()
%polePlacementGains Gains of the pole-placement balance law (models/controllers/polePlacementLaw.m).
%   Written by analysis/polePlacementDesign.m: pendulum pair 25 rad/s, zeta 0.95, arm poles -2 and -2.6 rad/s, placed on the 5 ms discrete model.
%   Do not edit by hand: change the design script and run it.
G.K = [-1.10455 -45.8231 -2.07978 -3.33026];   % V/rad, V/rad, V/(rad/s), V/(rad/s)
G.uc = 1.8;   % V, friction compensation
G.uSmooth = 0.2;   % V, smoothing of the compensation sign
G = rigOverride(G, "polePlacement");   % the rig runs its own values when gainSet is "rig" (params/rigGains.m)
end
