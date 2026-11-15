function P = furutaParams()
%furutaParams Physical parameters of the Furuta pendulum rig, in SI units.
%   P = furutaParams() returns a struct with every number the models and
%   scripts use. Each value states its unit and its source:
%     identified  measured on the rig (motor tests of 2026-10-22, see the
%                 "Motor Parameter Identification - JGB37-520" doc)
%     estimate    not measured yet; replace after the rig tests (FP-61)
%   Friction and the motor's lumped gains are at the output shaft (arm side).

%% Motor and gearbox: JGB37-520 with Cytron MD10C driver (identified)
P.Ng = 56;                         % gear ratio, encoder count over one output turn (exact)
P.Rm = 9.04;                       % ohm, stall + steady-speed fit (+-0.19 ohm, +-2 % shunt)
P.Ke = 0.0170;                     % V*s/rad, motor side, mean of both directions (+-6 % by direction)
P.Kt = P.Ke;                       % N*m/A, equal to Ke in SI units
P.Vb = 0.13;                       % V, brush drop, steady-speed + stall fit
P.keAsymmetry = 0.06;              % Ke is 6 % above the mean CW (Dir 0), 6 % below CCW (Dir 1)

%% Driver and supply (identified)
P.Vmax = 12.1;                     % V, supply, measured at the motor at duty 1.0
P.driverGain = 1.00;               % motor voltage = driverGain*duty*Vmax + driverOffset
P.driverOffset = -0.12;            % V, fit over duty 0.2 to 1.0
P.dutyStart = 0.17;                % duty that starts the motor from rest (0.18 CCW, 0.16 CW)
P.dutyStop = 0.06;                 % duty below which a turning motor stops

%% Arm (motor + gearbox friction identified; arm itself estimated)
P.L0 = 0.15;                       % m, motor axis to pendulum joint (estimate, measure)
armMass = 0.10;                    % kg (estimate, weigh)
tipMass = 0.03;                    % kg, pendulum encoder and bearing (estimate, weigh)
rotorInertia = 1.0e-6;             % kg*m^2, motor side (estimate; J0 comes from the step test)
P.J0 = armMass*P.L0^2/3 + tipMass*P.L0^2 + rotorInertia*P.Ng^2;   % kg*m^2 (estimate)
P.b0 = 3.1e-3;                     % N*m*s/rad, motor + gearbox viscous friction (identified, +-15 %);
                                   % arm bearing to be added after the step test
P.Tc0 = 0.039;                     % N*m, running Coulomb friction (identified, 0.037 CCW / 0.041 CW)
P.Ts0 = 0.19;                      % N*m, breakaway friction from rest (identified, one run per direction)
P.stickBand = 0.01;                % rad/s, arm counts as stopped below this speed in the
                                   % stick-slip friction model (simulation setting)

%% Pendulum (estimate: uniform rod; identify with the free-swing test)
P.Lp = 0.25;                       % m, full pendulum length, for drawing (estimate)
P.m1 = 0.050;                      % kg (estimate, weigh)
P.l1 = P.Lp/2;                     % m, joint to centre of mass (estimate, balance on an edge)
P.J1 = P.m1*P.Lp^2/12;             % kg*m^2, about the centre of mass (estimate)
P.b1 = 5.0e-5;                     % N*m*s/rad, pendulum bearing (estimate)

P.g = 9.81;                        % m/s^2

%% Groups that appear in the equations of motion
P.alpha = P.J0 + P.m1*P.L0^2;      % kg*m^2, arm inertia seen by the motor
P.beta = P.J1 + P.m1*P.l1^2;       % kg*m^2, pendulum inertia about its joint
P.gamma = P.m1*P.L0*P.l1;          % kg*m^2, coupling
P.delta = P.m1*P.g*P.l1;           % N*m, gravity
P.kU = P.Ng*P.Kt/P.Rm;             % N*m/V, voltage to torque (0.105)
P.kB = P.Ng^2*P.Kt*P.Ke/P.Rm;      % N*m*s/rad, back-EMF damping (0.100)

%% Sensing and sampling
P.Ts = 0.01;                       % s, controller sample time used in the motor tests
                                   % (ESP32 loop-rate test T06 still open)
P.countsArm = 4*11*P.Ng;           % counts/rev, 11 PPR Hall encoder, quadrature, after gearbox (2464, measured)
P.encoderSignArm = -1;             % counts fall for CCW (positive theta0); identified
P.dirPositive = 1;                 % driver Dir pin level that turns the arm CCW; identified
P.countsPendulum = 4*600;          % counts/rev, 600 PPR optical encoder, quadrature (estimate, part not chosen)
P.velocityCutoff = 15;             % Hz, low-pass on the velocity estimate (design choice)
end
