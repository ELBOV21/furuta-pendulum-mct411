classdef tSafetyTrip < matlab.unittest.TestCase
    %tSafetyTrip The software trip between the controller and the motor driver (FP-74).
    %   The trip is the last thing between a wrong voltage and the rig: it
    %   must clamp, cut on each fault, stay cut until MotorEnable goes to 0,
    %   and not trip in normal balancing. Checked here before the motor runs.

    properties
        io
        Ts
    end

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture( ...
                matlab.unittest.fixtures.ProjectFixture(projectRoot));
            testCase.io = rigHardware().io;
            testCase.Ts = furutaParams().Ts;
        end
    end

    methods (Test)
        function motorEnableZeroGivesZero(testCase)
            [u, state] = testCase.step(3, 0, 0, 0, 4, 0, safetyTrip());
            testCase.verifyEqual(u, 0);
            testCase.verifyEqual(state.code, 0);
        end

        function clampsToMaxVoltage(testCase)
            testCase.verifyEqual(testCase.step(7, 0, 0, 0, 4, 1, safetyTrip()), 4);
            testCase.verifyEqual(testCase.step(-7, 0, 0, 0, 4, 1, safetyTrip()), -4);
            testCase.verifyEqual(testCase.step(2.5, 0, 0, 0, 4, 1, safetyTrip()), 2.5);
        end

        function eachFaultTrips(testCase)
            io = testCase.io;
            % 1 arm angle, 2 arm speed, 3 a failed read (baseline 5 at start)
            [~, s1] = testCase.step(1, 1.01*io.tripArmLimit, 0, 0, 4, 1, safetyTrip());
            [~, s2] = testCase.step(1, 0, -1.01*io.tripArmSpeed, 0, 4, 1, safetyTrip());
            [~, s3] = testCase.step(1, 0, 0, 5, 4, 1, safetyTrip());
            [u3, s3] = testCase.step(1, 0, 0, 6, 4, 1, s3);
            testCase.verifyEqual([s1.code, s2.code, s3.code], [1, 2, 3]);
            testCase.verifyEqual(u3, 0);
        end

        function pinnedTooLongTrips(testCase)
            steps = round(testCase.io.tripPinnedTime/testCase.Ts);
            state = safetyTrip();
            for k = 1:steps
                [u, state] = testCase.step(9, 0, 0, 0, 4, 1, state);
            end
            testCase.verifyEqual([u, state.code], [4, 0]);   % at the limit: still on
            [u, state] = testCase.step(9, 0, 0, 0, 4, 1, state);
            testCase.verifyEqual([u, state.code], [0, 4]);
        end

        function aBreakResetsThePinnedTimer(testCase)
            state = safetyTrip();
            for k = 1:200
                v = 9*(mod(k, 50) ~= 0);                     % pinned, with a break every 0.25 s
                [~, state] = testCase.step(v, 0, 0, 0, 4, 1, state);
            end
            testCase.verifyEqual(state.code, 0);
        end

        function tripStaysUntilMotorEnableIsZero(testCase)
            [~, state] = testCase.step(1, 2, 0, 0, 4, 1, safetyTrip());          % arm past the limit
            [u, state] = testCase.step(1, 0, 0, 0, 4, 1, state);                 % arm back: still cut
            testCase.verifyEqual([u, state.code], [0, 1]);
            [u, state] = testCase.step(1, 0, 0, 0, 4, 0, state);                 % MotorEnable = 0
            testCase.verifyEqual([u, state.code], [0, 0]);
            u = testCase.step(1, 0, 0, 0, 4, 1, state);                          % and 1 again
            testCase.verifyEqual(u, 1);
        end

        function balancingInSimulationDoesNotTrip(testCase)
            % The standard disturbance at the start clamp: the trip must stay quiet
            P = furutaParams();
            P.uLimit = testCase.io.maxVoltageStart;
            out = runScenario("disturbance", ControllerP=P, StopTime=6);
            state = safetyTrip();
            for k = 1:numel(out.t)
                [~, state] = testCase.step(out.u(k), out.xHat(k, 1), out.xHat(k, 3), 0, ...
                    testCase.io.maxVoltageStart, 1, state);
                testCase.assertEqual(state.code, 0, sprintf("tripped at t = %.3f s", out.t(k)));
            end
        end
    end

    methods
        function [u, state] = step(testCase, u, theta0, dtheta0, failedReads, maxVoltage, motorEnable, state)
            [u, state] = safetyTrip(u, theta0, dtheta0, failedReads, maxVoltage, motorEnable, state, ...
                testCase.io, testCase.Ts);
        end
    end
end
