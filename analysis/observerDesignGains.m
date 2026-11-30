function E = observerDesignGains(D, P)
%observerDesignGains Observer of observerStep from its design choices (FP-108).
%   E = observerDesignGains(D) computes the steady-state Kalman gain on the
%   upright linear model at P.Ts, on the current measurement:
%     D.uNoise    V rms, unknown voltage in the model (friction, driver)
%     D.accNoise  rad/s rms per step, unknown change of the two velocities
%     D.armPlay   rad rms, how far the motor-side arm encoder is off the arm
%                 (the gear play), on top of the encoder's counts
%     D.n         steps to predict ahead
%   The measurement noise is the counts' rounding, step^2/12.
%   E has the fields of params/observerGains.m, with enabled = 0.

arguments
    D (1,1) struct
    P (1,1) struct = furutaParams()
end
sys = furutaLinearModel(P, "upright");
d = c2d(ss(sys.A, sys.B, sys.C, 0), P.Ts);
Q = d.B*d.B'*D.uNoise^2 + diag([1e-12 1e-12 D.accNoise^2 D.accNoise^2]);
R = diag([(2*pi/P.countsArm)^2/12 + D.armPlay^2, (2*pi/P.countsPendulum)^2/12]);
E.enabled = 0;
E.Ad = d.A;
E.Bd = d.B;
E.C = d.C;
E.L = dlqe(d.A, eye(4), d.C, Q, R);
E.n = D.n;
E.enter = deg2rad(30);
E.exit = deg2rad(40);
end
