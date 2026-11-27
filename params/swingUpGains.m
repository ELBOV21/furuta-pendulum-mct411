function G = swingUpGains()
%swingUpGains Knobs of the energy-pumping swing-up (models/controllers/swingUpLaw.m, FP-64).
%   Starting values from physics; analysis/swingUpDesign.m tunes them.
G.e0 = 0.05;       % energy target in units of 2*delta: a little above "just reaches upright", for the friction losses
G.kE = 20;         % 1/e0: the push fades over the last e0 below the target
G.aPump = 90;      % rad/s^2, arm acceleration while pumping: strong enough to beat the gear play (40 stalls at 4.5 deg of play)
G.wSign = 1;       % rad/s, smoothing of the pumping direction sign
G.aKick = 60;      % rad/s^2, arm acceleration from rest, to start the swing
G.eKick = 0.002;   % kick while e < -1 + eKick (pendulum within about 5 deg of hanging, still)
G.wc = 8;          % rad/s, arm centring spring: stiff enough to keep the arm inside 70 deg while pumping
G.zc = 0.7;        % damping of the arm centring
G.wFric = 0.1;     % rad/s, smoothing of the arm friction sign in the motor inverse
G.wStick = 0.2;    % rad/s, below about this arm speed the breakaway friction applies
G.aSign = 5;       % rad/s^2, smoothing of the commanded direction while the arm is still
G.uDrop = 0.25;    % V, brush drop Vb (0.13) plus the driver loss (0.12)
G.uMax = 11;       % V, voltage limit of the swing-up (the rig clamp)
end
