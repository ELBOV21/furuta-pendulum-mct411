function P = furutaParams()
%furutaParams Physical parameters of the Furuta pendulum rig, in SI units.
%   P = furutaParams() returns a struct with every number the models and
%   scripts use. Each value states its unit and its source:
%     identified  measured on the rig (motor tests of 2026-10-22, see the
%                 "Motor Parameter Identification - JGB37-520" doc)
%     measured    measured on the assembled rig (2026-10-31), replace with
%                 the CAD value when it is available
%     CAD         from hardware/cad (SolidWorks model, 2026-11-14) with the
%                 measured masses, see analysis/PendulumMassProperties.slx
%     estimate    not measured yet; replace after the rig tests (FP-61)
%   Friction and the motor's lumped gains are at the output shaft (arm side).

%% Motor and gearbox: JGB37-520 with Cytron MD10C driver (identified)
P.Ng = 56;                         % gear ratio, encoder count over one output turn (exact)
P.Rm = 9.04;                       % ohm, stall + steady-speed fit (+-0.19 ohm, +-2 % shunt)
P.Ke = 0.0170;                     % V*s/rad, motor side, mean of both directions (+-6 % by direction)
P.Kt = P.Ke;                       % N*m/A, equal to Ke in SI units
P.Vb = 0.13;                       % V, brush drop, steady-speed + stall fit
P.keAsymmetry = 0.06;              % Ke is 6 % above the mean CW, 6 % below CCW

%% Driver and supply (identified)
P.Vmax = 12.1;                     % V, supply, measured at the motor at duty 1.0
P.driverGain = 1.00;               % motor voltage = driverGain*duty*Vmax + driverOffset
P.driverOffset = -0.12;            % V, fit over duty 0.2 to 1.0
P.dutyStart = 0.17;                % duty that starts the motor from rest (0.18 CCW, 0.16 CW)
P.dutyStop = 0.06;                 % duty below which a turning motor stops

%% Arm (identified; J0 and b0 from the arm step test of 2026-11-01, 6 runs)
P.L0 = 0.077;                      % m, motor axis to pendulum joint (measured, about)
P.J0 = 5.2e-3;                     % kg*m^2, arm and rotor through the gearbox (identified, +-4.4 %);
                                   % alpha fit minus m1*L0^2, with kU, kB and Tc0 held fixed
P.b0 = 5.9e-3;                     % N*m*s/rad, motor, gearbox and arm viscous friction (identified,
                                   % +-16 %); weakly set, kB is 17 times larger
P.Tc0 = 0.039;                     % N*m, running Coulomb friction (identified, 0.037 CCW / 0.041 CW)
P.Ts0 = 0.19;                      % N*m, breakaway friction from rest (identified, one run per direction)
P.stickBand = 0.01;                % rad/s, arm counts as stopped below this speed in the
                                   % stick-slip friction model (simulation setting)
% Gearbox backlash (FP-62), used when the analytic plant runs with backlash = 1. The arm encoder
% is the motor's, so it reads the motor side; the arm side follows through a gap.
P.backlash = deg2rad(2);           % rad, total play at the arm (measured by hand, 2026-11-20, about)
P.Jarm = 1.2e-4;                   % kg*m^2, arm without the rotor (estimate: CAD arm box 6.1e-5 plus
                                   % the hub and the sensor board at the tip); the rest of J0 is the
                                   % rotor through the gearbox, 98 % of it
P.Jmotor = P.J0 - P.Jarm;          % kg*m^2, rotor and gears through the gearbox, at the arm side
P.gearStiffness = 83;              % N*m/rad, tooth contact once the play is taken up (simulation
                                   % setting: 100 Hz with the arm and pendulum on it)
P.gearDamping = 0.13;              % N*m*s/rad, contact damping (simulation setting, about 0.5 of critical)
P.armBox = [0.105 0.030 0.012];    % m, arm drawn as a box in the Simscape plant: length,
                                   % width, height (CAD: 70 mm in front of the motor axis,
                                   % 35 mm behind it)
P.armBoxOffset = 0.0175;           % m, box centre from the motor axis along the arm (CAD)
P.armBoxMass = 0.05;               % kg, mass given to the arm box; it does not change the
                                   % dynamics (the arm turns about a fixed vertical axis, only
                                   % J0 matters)

%% Pendulum (printed hub, rod and end disc with a coin inside it)
P.Lp = 0.097;                      % m, full pendulum length, for drawing (measured)
P.m1 = 0.015;                      % kg, printed part 7 g + coin 8 g (measured)
P.l1 = 0.061;                      % m, joint to centre of mass (CAD gives 61.2 mm with uniform
                                   % plastic density; 61 mm agreed 2026-11-18)
P.J1 = 1.07e-5;                    % kg*m^2, about the centre of mass (identified: free swing,
                                   % 609ZZ bearing, 3 runs from 30 deg, about +-10 %; CAD 1.04e-5).
                                   % beta = J1 + m1*l1^2 is the measured value, +-1.6 %
P.b1 = 6.4e-5;                     % N*m*s/rad, pendulum bearing viscous friction (identified,
                                   % same runs, +-3 %)
P.Tc1 = 4.5e-5;                    % N*m, pendulum bearing dry friction (identified, same runs,
                                   % +-8 %); in the stick-slip friction model only
                                   % (analysis/pendulumFreeSwing.m, data/2026-11-18_none_freeswing_run6-8)

P.g = 9.81;                        % m/s^2

%% Groups that appear in the equations of motion
P.alpha = P.J0 + P.m1*P.L0^2;      % kg*m^2, arm inertia seen by the motor
P.beta = P.J1 + P.m1*P.l1^2;       % kg*m^2, pendulum inertia about its joint
P.gamma = P.m1*P.L0*P.l1;          % kg*m^2, coupling
P.delta = P.m1*P.g*P.l1;           % N*m, gravity
P.kU = P.Ng*P.Kt/P.Rm;             % N*m/V, voltage to torque (0.105)
P.kB = P.Ng^2*P.Kt*P.Ke/P.Rm;      % N*m*s/rad, back-EMF damping (0.100)

%% Safety limits enforced by the controller's safety gate (design choice)
P.uLimit = 10;                     % V, largest voltage the controller ever sends: below the
                                   % supply (Vmax), above the 6 V balancing requirement so the
                                   % swing-up has headroom
P.theta0Limit = deg2rad(150);      % rad, arm soft limit: past it the motor turns off (SafeStop),
                                   % before the pendulum cable winds up

%% Sensing and sampling
P.Ts = 0.005;                      % s, controller sample time (requirement, docs/requirements.md);
                                   % the ESP32 runs both sensors and the motor at 5 ms, worst
                                   % gap 5.01 ms; not yet tested with a controller running
P.countsArm = 4*11*P.Ng;           % counts/rev, 11 PPR Hall encoder, quadrature, after gearbox (2464, measured)
P.encoderSignArm = -1;             % counts fall for CCW (positive theta0); identified
P.dirPositive = 0;                 % driver Dir pin level that turns the arm CCW; identified
                                   % 2026-10-31 (motor leads reversed since the motor tests)
P.countsPendulum = 2^14;           % counts/rev, MT6701 magnetic angle sensor, 14-bit angle over I2C
P.encoderSignPendulum = -1;        % -1: the MT6701 counts fall when theta1 rises. Measured
                                   % 2026-11-20 (FP-74) with armPendulumCoupling: turning the arm
                                   % by hand, the hanging pendulum accelerated against the model's
                                   % sign (ratio -0.72, model +1.06) with +1, which the push test
                                   % of FP-71 had passed; the first motor-on try pushed the wrong way
P.velocityCutoff = 30;             % Hz, low-pass on the velocity estimate; 15 Hz until the estimate
                                   % divided by the measured step interval (FP-107), then 30 Hz: half the
                                   % velocity error on the rig, +7 deg phase margin (analysis/velocityFilter.m)
end
