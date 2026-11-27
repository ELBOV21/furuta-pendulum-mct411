function G = swingUpGains()
%swingUpGains Knobs of the energy-pumping swing-up (models/controllers/swingUpLaw.m, FP-64).
%   Starting values from physics; analysis/swingUpDesign.m tunes them.
G.e0 = 0.05;       % energy target in units of 2*delta: a little above "just reaches upright", for the friction losses
G.kE = 20;         % 1/e0: the push fades over the last e0 below the target
G.aPump = 120;     % rad/s^2, arm acceleration while pumping: strong enough to beat the gear play (40 stalls at 4.5 deg
                   % of play; with 90 the energy stuck below -0.25 at 4 deg of play, FP-68)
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

% Recover mode (models/controllers/recoverLaw.m, FP-66): brake the arm and bring it back to the middle
G.wRecover = 6;    % rad/s, return spring: back in the middle in about 1.1 s
G.zRecover = 1.5;  % overdamped, for a strong brake: the rig's bad catch (arm 49 deg, moving out) stops at
                   % 89 deg on the backlash plant, 31 deg short of the trip; w 4, z 1 let it reach 109
G.uRecover = 11;   % V, full voltage to brake a runaway arm; the return itself asks for much less
end
