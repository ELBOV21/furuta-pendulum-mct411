function S = rigGains()
%rigGains The values the rig runs where they differ from the simulation design (FP-62, FP-64).
%   S = rigGains() returns, per parameter file, the fields that replace the
%   design values when gainSet is "rig" (prepareRigBuild and rigBuild set it
%   for the board's build; simulations and tests use the design):
%     S.lqr, S.pid, S.polePlacement   balance-law gains (lqrGains, pidGains, polePlacementGains)
%     S.requirements                  capture region of the supervisor (controlRequirements)
%   rigOverride applies them. The designs are in the report; why the rig
%   needs other values is below and in docs/design-decisions.md.
%
%   Why: the gearbox has about 2-4 deg of play between the motor encoder and
%   the arm, which adds 5-10 ms of delay the design model did not have, and
%   the pendulum zero is off by about 1 deg (set by the first reading after
%   power-up). The design gains rattled the gears and drifted the arm, so
%   the rig runs a gentler pendulum loop and no friction compensation (the
%   compensation's switching chattered in the play).

%% LQR: Bryson theta0 25 deg, theta1 20 deg, dtheta0 4, dtheta1 4 rad/s, u 0.6 V, lqrd at 5 ms.
% Arm limit 25 deg, not 180: with a 1 deg pendulum offset the gentle LQR at 180 deg drifted to
% the trip in the backlash model. Design (trial 8): K = [-0.691829 -45.7816 -2.34315 -3.95274], uc 1.8.
S.lqr.K = [-1.29496 -39.1764 -2.26541 -3.22836];   % V/rad, V/rad, V/(rad/s), V/(rad/s)
S.lqr.uc = 0;                                       % V, friction compensation off

%% Pole placement: poles -11.2 (mirror of the falling pole +11.17), -12 (the plant's stable
% pendulum pole kept), -18 (fast), -2 (arm). Design: pair 25 rad/s, zeta 0.95, arm -2 and -2.6,
% K = [-1.10455 -45.8231 -2.07978 -3.33026], uc 1.8. Balanced 97 s; caught 10 of 11 swing-ups.
S.polePlacement.K = [-1.68065 -37.8991 -2.24809 -3.12242];
S.polePlacement.uc = 0;

%% PID: the gentle LQR's pendulum loop, a stiffer arm loop against the ~1 deg pendulum zero
% error (run K tripped on arm drift with Kp0 0.18, Ki0 0.1). Design (trial 5): Kp1 47.84,
% Kd1 4.592, Kp0 1.223, Ki0 0.112, Kd0 1.91, uc 1.8. Best rig balance so far 17.7 s (FP-76 open).
S.pid.Kp1 = 35.6827;   % V/rad
S.pid.Kd1 = 2.93987;   % V s/rad
S.pid.Kp0 = 1.0;       % V/rad
S.pid.Ki0 = 0.3;       % V/(rad s)
S.pid.Kd0 = 2.0;       % V s/rad
S.pid.uc = 0;

%% Capture region: 12 deg and 2 rad/s catch the swing-up on the backlash plant; the design
% region (20 deg, 3 rad/s) handed over states the gentle rig gains could not hold (FP-64).
S.requirements.captureTheta1 = deg2rad(12);   % rad
S.requirements.captureDtheta1 = 2;            % rad/s
end
