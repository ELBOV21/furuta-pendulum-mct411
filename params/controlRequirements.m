function R = controlRequirements()
%controlRequirements Performance targets every balancing controller is judged against.
%   R = controlRequirements() returns the requirements of FP-44 as a struct,
%   in SI units (angles in rad). The reasoning behind each number is in
%   docs/requirements.md. PID, pole placement and LQR (FP-47 to FP-49) are
%   designed and tested against the same values.
%
%   Status: proposed 2026-11-14, from the open-loop analysis (FP-42, FP-43)
%   and the rig limits. To be agreed by roles C and D; change the numbers
%   here and in docs/requirements.md together.

%% Standard disturbance: release from a tilt, at rest, arm at 0
R.disturbanceTheta1 = deg2rad(5);      % rad, initial pendulum angle of the standard test

%% Response to the standard disturbance
R.maxTheta1 = deg2rad(8);              % rad, largest |theta1| after release
R.settlingBand = deg2rad(1);           % rad, theta1 counts as settled inside +-this band
R.settlingTime = 1.5;                  % s, time to stay inside the settling band
R.maxOvershoot = 0.30;                 % fraction of the initial tilt that theta1 may cross past 0
R.maxTheta0 = deg2rad(60);             % rad, largest |theta0| (cable +-180 deg, soft limit 150 deg)
R.armReturnBand = deg2rad(5);          % rad, arm counts as returned inside +-this band
R.armReturnTime = 4;                   % s, time for theta0 to return inside the band
R.maxVoltage = 6;                      % V, largest |u| (half the 12.1 V supply)

%% Steady state while balancing
R.theta1Rms = deg2rad(0.5);            % rad, rms of theta1 once settled
R.theta0Drift = deg2rad(5);            % rad, largest |theta0| once settled

%% Capture region: where the supervisor hands over from swing-up to balancing
R.captureTheta1 = deg2rad(20);         % rad, |theta1| below this
R.captureDtheta1 = 3;                  % rad/s, and |dtheta1| below this (confirm with the LQR)
R.captureDtheta1Toward = 5;            % rad/s, a pendulum moving toward upright is caught up to this speed: the
                                       % swing-up arrives at about 5 rad/s and spun over the top up to 65 times
                                       % when only 2 rad/s was accepted (run Q); held from 12 deg at 5 rad/s
R.captureDtheta0 = 6.5;                % rad/s, the arm must be this slow too, ...
R.captureTheta0 = deg2rad(40);         % rad, ... and this near the middle. A swing-up handed over with the arm at
                                       % 5.3 rad/s swung it to 136 deg (backlash plant, FP-64), and a rig catch
                                       % at 49 deg moving out ran to the 120 deg trip (FP-66): then 3 rad/s and
                                       % 30 deg. But the swing-up brings the pendulum 6-9 deg from upright and
                                       % nearly still with the arm at 32-38 deg and 5-6 rad/s, every pass: with
                                       % 30 deg / 4 rad/s half the swing-ups were never caught. 40 deg / 6.5 rad/s
                                       % caught 19 of 20 on the backlash plant, all held, arm at most 100 deg;
                                       % Recover brakes a catch that still runs out (FP-68)

%% Recover: bring the arm back before it reaches the safety trip (FP-66)
R.recoverTheta0 = deg2rad(100);        % rad, recover when the arm would stop past this if braked now
R.recoverBrake = 60;                   % rad/s^2, braking the motor surely gives (it reaches 65 at 10 V)
R.recoverDoneTheta0 = deg2rad(10);     % rad, back in the middle: within this ...
R.recoverDoneDtheta0 = 0.5;            % rad/s, ... and nearly still; then the swing-up tries again

R.fallTheta1 = deg2rad(30);            % rad, once balancing, the supervisor gives up only past this
                                       % |theta1|, whatever the speed: without this hysteresis the
                                       % rig's shake (|dtheta1| to 5 rad/s near upright) switched the
                                       % motor off every few steps (FP-74, 2026-11-21)

R = rigOverride(R, "requirements");   % the rig catches with its own region when gainSet is "rig" (params/rigGains.m)
end
