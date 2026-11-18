function G = lqrGains()
%lqrGains Gains of the LQR balance law (models/controllers/lqrLaw.m).
%   Not designed yet: zero gains, so the LQR gives 0 V like the FP-45
%   placeholder. analysis/lqrDesign.m overwrites this file with the design.
G.K = [0 0 0 0];        % V/rad, V/rad, V/(rad/s), V/(rad/s)
G.uc = 0;               % V, friction compensation
G.uSmooth = 0.2;        % V, smoothing of the compensation sign
end
