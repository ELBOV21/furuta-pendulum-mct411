classdef tFitFreeSwing < matlab.unittest.TestCase
    %tFitFreeSwing fitFreeSwing recovers known inertia and friction (FP-61).
    %   Simulated swings with a known beta, b1 and Tc1, held, released and
    %   quantised like the MT6701 (14 bits, random offset), are fitted and
    %   must give the values back. Guards the free-swing analysis before it
    %   is trusted on rig data.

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

    properties (TestParameter)
        swing = struct( ...
            viscousOnly=[30, 2e-5, 0], ...
            dryOnly=[30, 0, 1e-4], ...
            mixed=[30, 1e-5, 5e-5], ...
            large=[60, 2e-5, 5e-5])
    end

    methods (Test)
        function recoversInertiaAndFriction(testCase, swing)
            P = testCase.P;
            [t, theta] = testCase.simulateSwing(deg2rad(swing(1)), swing(2), swing(3));
            r = fitFreeSwing(t, theta, P);
            testCase.verifyEqual(r.beta, P.beta, RelTol=0.002);
            testCase.verifyEqual(r.J1, P.J1, RelTol=0.01);
            % the energy fit is the starting estimate: within about 10 %
            testCase.verifyEqual(r.b1, swing(2), AbsTol=3e-6);
            testCase.verifyEqual(r.Tc1, swing(3), AbsTol=1e-5);
            testCase.verifyLessThan(r.rmsAmplitudeError, deg2rad(0.2));
            % the simulation fit gives the parameters: within about 1 %
            [friction, err] = fitSwingFriction(r, P);
            testCase.verifyEqual(friction(1), swing(3), AbsTol=2e-6);
            testCase.verifyEqual(friction(2), swing(2), AbsTol=5e-7);
            testCase.verifyLessThan(err, deg2rad(0.1));
        end

        function refusesARecordingWithoutASwing(testCase)
            t = (0:999)'*0.005;
            testCase.verifyError(@() fitFreeSwing(t, 1 + 0*t, testCase.P), "fitFreeSwing:noSwing");
        end
    end

    methods
        function [t, theta] = simulateSwing(testCase, a0, b1, Tc1)
            % 25 s at 200 Hz: held for 1 s, then released; 14-bit sensor
            P = testCase.P;
            delta = P.m1*P.g*P.l1;
            t = (0:4999)'*0.005;
            held = t < 1;
            dyn = @(~, x) [x(2); (-delta*sin(x(1)) - b1*x(2) - Tc1*tanh(x(2)/1e-3))/P.beta];
            [~, x] = ode45(dyn, t(~held) - 1, [a0; 0], odeset(RelTol=1e-9, AbsTol=1e-11));
            phi = [a0*ones(nnz(held), 1); x(:, 1)];
            step = 2*pi/P.countsPendulum;
            raw = mod(round((phi + 1.234)/step), P.countsPendulum);
            theta = unwrap(raw*step);
        end
    end
end
