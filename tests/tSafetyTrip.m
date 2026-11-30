classdef tSafetyTrip < matlab.unittest.TestCase
    %tSafetyTrip The software trip between the controller and the motor driver (FP-74).
    %   The trip is the last thing between a wrong voltage and the rig: it
    %   must clamp, cut on each fault, re-arm only once it is safe again (a
    %   sensor fault only through MotorEnable = 0), and not trip in normal
    %   balancing. Checked here before the motor runs.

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
            % 1 arm angle, 2 arm speed, 3 missed reads in a row (baseline 5 at start)
            [~, s1] = testCase.step(1, 1.01*io.tripArmLimit, 0, 0, 4, 1, safetyTrip());
            s2 = safetyTrip();
            for k = 1:round(io.tripSpeedTime/testCase.Ts) + 1                 % fast for longer than tripSpeedTime
                [~, s2] = testCase.step(1, 0, -1.01*io.tripArmSpeed, 0, 4, 1, s2);
            end
            [~, s3] = testCase.step(1, 0, 0, 5, 4, 1, safetyTrip());
            for k = 1:io.tripReadsInARow
                [u3, s3] = testCase.step(1, 0, 0, 5 + k, 4, 1, s3);
            end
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

        function motorEnableZeroClearsATrip(testCase)
            [~, state] = testCase.step(1, testCase.pastArmLimit(), 0, 0, 4, 1, safetyTrip());   % arm past the limit
            [u, state] = testCase.step(1, 0, 0, 0, 4, 1, state);                 % arm back, still asking: still cut
            testCase.verifyEqual([u, state.code], [0, 1]);
            [u, state] = testCase.step(1, 0, 0, 0, 4, 0, state);                 % MotorEnable = 0
            testCase.verifyEqual([u, state.code], [0, 0]);
            u = testCase.step(1, 0, 0, 0, 4, 1, state);                          % and 1 again
            testCase.verifyEqual(u, 1);
        end

        function shortSpeedRattleDoesNotTrip(testCase)
            % the gear play: the speed estimate above the limit for a few steps
            state = safetyTrip();
            for k = 1:round(testCase.io.tripSpeedTime/testCase.Ts)
                [~, state] = testCase.step(1, 0, 1.02*testCase.io.tripArmSpeed, 0, 4, 1, state);
            end
            [u, state] = testCase.step(1, 0, 0, 0, 4, 1, state);
            testCase.verifyEqual([u, state.code], [1, 0]);
        end

        function rearmsWhenSafeForRearmTime(testCase)
            io = testCase.io;
            [~, state] = testCase.step(1, testCase.pastArmLimit(), 0, 0, 4, 1, safetyTrip());   % trip 1
            quiet = round(io.rearmTime/testCase.Ts);
            for k = 1:quiet - 1                                                  % pendulum fallen: 0 V asked, arm still
                [u, state] = testCase.step(0, 0.5, 0, 0, 4, 1, state);
            end
            testCase.verifyEqual([u, state.code], [0, 1]);                       % not yet
            [~, state] = testCase.step(0, 0.5, 0, 0, 4, 1, state);
            testCase.verifyEqual(state.code, 0);                                 % re-armed
            u = testCase.step(2, 0, 0, 0, 4, 1, state);                          % the next try drives the motor
            testCase.verifyEqual(u, 2);
        end

        function doesNotRearmWhileUnsafe(testCase)
            io = testCase.io;
            steps = 2*round(io.rearmTime/testCase.Ts);
            cases = {[1.01*io.rearmVoltage 0 0], "controller asking hard"; [0 1.01*io.rearmArmLimit 0], "arm outside the re-arm limit"; ...
                [0 0 1.01*io.rearmSpeed], "arm still moving"};
            for c = 1:size(cases, 1)
                v = cases{c, 1};
                [~, state] = testCase.step(1, testCase.pastArmLimit(), 0, 0, 4, 1, safetyTrip());
                for k = 1:steps
                    [u, state] = testCase.step(v(1), v(2), v(3), 0, 4, 1, state);
                end
                testCase.verifyEqual([u, state.code], [0, 1], cases{c, 2});
            end
        end

        function rearmsWhileTheSwingUpAsksForItsKick(testCase)
            % the swing-up keeps asking for its kick (5.1 V) after a trip; before FP-66 it never re-armed
            io = testCase.io;
            [~, state] = testCase.step(1, testCase.pastArmLimit(), 0, 0, 4, 1, safetyTrip());
            for k = 1:round(io.rearmTime/testCase.Ts)
                [u, state] = testCase.step(5.1, 0.5, 0, 0, 11, 1, state);
            end
            testCase.verifyEqual([u, state.code], [5.1, 0]);                     % re-armed on the last step: the kick passes
        end

        function recoverBringsTheArmBackFromPastTheLimit(testCase)
            % tripped past the limit; the Recover mode asks gently for the middle: it re-arms and drives
            io = testCase.io;
            past = 1.05*io.tripArmLimit;
            [~, state] = testCase.step(3, past, 0, 0, 11, 1, safetyTrip());      % pushing outward: trip 1
            testCase.verifyEqual(state.code, 1);
            for k = 1:round(io.rearmTime/testCase.Ts)
                [~, state] = testCase.step(-6.2, past, 0, 0, 11, 1, state);
            end
            [u, state] = testCase.step(-6.2, past, -0.3, 0, 11, 1, state);       % starts to move back
            testCase.verifyEqual([u, state.code], [-6.2, 0]);
        end

        function pastTheLimitOnlyAGentleReturnIsAllowed(testCase)
            io = testCase.io;
            past = 1.05*io.tripArmLimit;
            % asking hard for the middle, still or moving back: trips
            [~, state] = testCase.step(-1.01*io.rearmVoltage, past, 0, 0, 11, 1, safetyTrip());
            testCase.verifyEqual(state.code, 1, "hard request");
            % gentle for the middle, but the arm moving outward (motor wired the wrong way): trips
            [~, state] = testCase.step(-3, past, 2, 0, 11, 1, safetyTrip());
            testCase.verifyEqual(state.code, 1, "moving outward");
            % gentle, outward request: trips
            [~, state] = testCase.step(3, past, 0, 0, 11, 1, safetyTrip());
            testCase.verifyEqual(state.code, 1, "outward request");
            % gentle return, arm moving back: allowed
            [u, state] = testCase.step(-3, past, -2, 0, 11, 1, safetyTrip());
            testCase.verifyEqual([u, state.code], [-3, 0], "gentle return");
        end

        function sensorFaultStaysUntilMotorEnableIsZero(testCase)
            [~, state] = testCase.step(1, 0, 0, 5, 4, 1, safetyTrip());
            last = 5 + testCase.io.tripReadsInARow;
            for failed = 6:last
                [~, state] = testCase.step(1, 0, 0, failed, 4, 1, state);        % trip 3
            end
            for k = 1:2*round(testCase.io.rearmTime/testCase.Ts)
                [u, state] = testCase.step(0, 0, 0, last, 4, 1, state);          % safe, but no re-arm
            end
            testCase.verifyEqual([u, state.code], [0, 3]);
            [~, state] = testCase.step(0, 0, 0, last, 4, 0, state);
            testCase.verifyEqual(state.code, 0);
            [u, state] = testCase.step(1, 0, 0, last, 4, 1, state);              % MOTOR on again: runs
            testCase.verifyEqual([u, state.code], [1, 0]);
        end

        function ridesThroughMissedReads(testCase)
            % two in a row, well apart: 5 in any second (200 steps) pass, the sixth trips
            state = safetyTrip();
            failed = 0;
            [~, state] = testCase.step(1, 0, 0, failed, 4, 1, state);
            for k = 1:1000                                                       % 2 missed every 100 steps: 4 in a second
                failed = failed + double(any(mod(k, 100) == [0 1]));
                [u, state] = testCase.step(1, 0, 0, failed, 4, 1, state);
                testCase.assertEqual([u, state.code], [1, 0], sprintf("step %d", k));
            end
        end

        function tooManyMissedReadsInASecondTrip(testCase)
            state = safetyTrip();
            [~, state] = testCase.step(1, 0, 0, 0, 4, 1, state);
            failed = 0;
            for k = 1:120                                                        % one missed every 20 steps
                failed = failed + double(mod(k, 20) == 0);
                [u, state] = testCase.step(1, 0, 0, failed, 4, 1, state);
                testCase.assertEqual(state.code, 3*double(failed > testCase.io.tripReadsPerSecond), sprintf("%d missed", failed));
            end
            testCase.verifyEqual([u, state.code, failed], [0, 3, 6]);
        end

        function aDeadSensorTripsInThreeSteps(testCase)
            % ... and again in three steps if MOTOR is switched on with it still dead
            state = safetyTrip();
            [~, state] = testCase.step(1, 0, 0, 0, 4, 1, state);
            failed = 0;
            for again = 1:2
                for k = 1:3
                    failed = failed + 1;
                    [u, state] = testCase.step(1, 0, 0, failed, 4, 1, state);
                    testCase.verifyEqual(state.code, 3*double(k == 3));
                end
                testCase.verifyEqual(u, 0);
                failed = failed + 1;
                [~, state] = testCase.step(1, 0, 0, failed, 4, 0, state);        % MOTOR off
            end
        end

        function missedReadsKeepTheLastAngle(testCase)
            glitch = testCase.io.glitchCounts;
            state = pendulumReading();
            [raw, missed, state] = pendulumReading(int32(0), int32(0), state, glitch);
            testCase.verifyEqual([raw, int32(missed)], int32([-1 1]));           % nothing good yet
            [raw, missed, state] = pendulumReading(int32(16380), int32(1), state, glitch);
            testCase.verifyEqual([raw, int32(missed)], int32([16380 0]));
            [raw, missed, state] = pendulumReading(int32(5), int32(1), state, glitch);
            testCase.verifyEqual([raw, int32(missed)], int32([5 0]));            % over the wrap: not a jump
            [raw, missed, state] = pendulumReading(int32(0), int32(0), state, glitch);
            testCase.verifyEqual([raw, int32(missed)], int32([5 1]));            % failed: held
            [raw, missed, state] = pendulumReading(int32(8000), int32(1), state, glitch);
            testCase.verifyEqual([raw, int32(missed)], int32([5 1]));            % impossible jump: held
            [raw, missed, state] = pendulumReading(int32(8001), int32(1), state, glitch);
            testCase.verifyEqual([raw, int32(missed)], int32([8001 1]));         % third in a row: taken, still missed
            [raw, missed] = pendulumReading(int32(8003), int32(1), state, glitch);
            testCase.verifyEqual([raw, int32(missed)], int32([8003 0]));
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

        function theta0 = pastArmLimit(testCase)
            % An arm angle just past the trip limit, but inside the 150 deg soft limit.
            % A fixed 2 rad stopped tripping when the limit went to 120 deg (FP-64).
            theta0 = 1.01*testCase.io.tripArmLimit;
        end
    end
end
