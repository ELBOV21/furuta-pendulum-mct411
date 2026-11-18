classdef tMotorModel < matlab.unittest.TestCase
    %tMotorModel Motor and friction model against the bench tests of 2026-10-22.
    %   Measured values are the means of both directions from the motor
    %   identification tests (steady-speed sweep, stall test, dead-zone).

    properties
        P
    end

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture( ...
                matlab.unittest.fixtures.ProjectFixture(projectRoot));
            testCase.P = furutaParams();
        end
    end

    methods (Test)
        function linearWithoutBrushDrop(testCase)
            P = testCase.P;
            P.Vb = 0;
            u = [-12 -3 0.5 6 12];
            w = [-5 2 0 -1 10];
            testCase.verifyEqual(motorTorque(u, w, P), P.kU*u - P.kB*w, AbsTol=1e-12);
        end

        function brushDropBlocksSmallVoltage(testCase)
            P = testCase.P;
            testCase.verifyEqual(motorTorque([-0.9 0.5 0.9]*P.Vb, 0, P), [0 0 0]);
            testCase.verifyGreaterThan(motorTorque(1.1*P.Vb, 0, P), 0);
        end

        function steadySpeedMatchesSweep(testCase)
            % Steady speed: motor torque = running friction
            P = testCase.P;
            voltage = [2.325 3.555 4.725 7.125 9.505 12.1];     % V
            measured = [1.875 3.125 4.325 6.775 9.3 11.85];     % rad/s
            predicted = zeros(size(voltage));
            for k = 1:numel(voltage)
                net = @(w) motorTorque(voltage(k), w, P) + frictionTorques([w; 0], 0, P)'*[1; 0];
                predicted(k) = fzero(net, [P.stickBand 30]);
            end
            testCase.verifyEqual(predicted, measured, RelTol=0.05);
        end

        function stallCurrentMatchesStallTest(testCase)
            P = testCase.P;
            voltage = [1.705 2.3 2.9];                          % V
            measured = [0.1685 0.248 0.302];                    % A
            [~, current] = motorTorque(voltage, 0, P);
            testCase.verifyEqual(current, measured, RelTol=0.05);
        end

        function frictionSticksBelowBreakaway(testCase)
            P = testCase.P;
            tauF = frictionTorques([0; 0], 0.8*P.Ts0, P);
            testCase.verifyEqual(tauF(1), -0.8*P.Ts0, AbsTol=1e-12);
            tauF = frictionTorques([0; 0], -1.5*P.Ts0, P);
            testCase.verifyEqual(tauF(1), P.Ts0, AbsTol=1e-12);
        end

        function frictionWhileMoving(testCase)
            P = testCase.P;
            dq = [-2; 3];
            % stick-slip model: the pendulum bearing adds its dry friction (FP-61)
            tauF = frictionTorques(dq, 0, P);
            testCase.verifyEqual(tauF, [P.Tc0 + 2*P.b0; -3*P.b1 - P.Tc1*tanh(3/P.stickBand)], AbsTol=1e-12);
            % viscous model (linear design): no dry friction on either joint
            tauF = frictionTorques(dq, 0, P, "viscous");
            testCase.verifyEqual(tauF, [2*P.b0; -3*P.b1], AbsTol=1e-12);
        end

        function pendulumDryFrictionIsSmoothAtRest(testCase)
            % the smoothed sign gives no torque at rest and the full Tc1 once moving
            P = testCase.P;
            tauF = frictionTorques([0; 0], 0, P);
            testCase.verifyEqual(tauF(2), 0, AbsTol=1e-15);
            tauF = frictionTorques([0; -10*P.stickBand], 0, P);
            testCase.verifyEqual(tauF(2), P.Tc1 + 10*P.stickBand*P.b1, RelTol=1e-6);
        end

        function deadZoneMatchesRamp(testCase)
            % Arm alone, duty ramped like the dead-zone test: 0.01 steps, 2 s each.
            % Measured: starts at duty 0.16-0.18, stops at 0.06.
            P = testCase.P;
            dt = 1e-3;
            duties = [0:0.01:0.25, 0.24:-0.01:0];
            w = 0;
            startDuty = NaN;
            stopDuty = NaN;
            for k = 1:numel(duties)
                u = P.driverGain*duties(k)*P.Vmax + P.driverOffset*(duties(k) > 0);
                for step = 1:round(2/dt)
                    tauF = frictionTorques([w; 0], motorTorque(u, 0, P), P);
                    w = w + dt*(motorTorque(u, w, P) + tauF(1))/P.J0;
                end
                moving = abs(w) >= P.stickBand;
                if isnan(startDuty) && moving
                    startDuty = duties(k);
                elseif ~isnan(startDuty) && isnan(stopDuty) && ~moving
                    stopDuty = duties(k);
                end
            end
            testCase.verifyEqual(startDuty, 0.17, AbsTol=0.011);
            testCase.verifyEqual(stopDuty, 0.06, AbsTol=0.011);
        end
    end
end
