classdef tTwinGhost < matlab.unittest.TestCase
    %tTwinGhost The model ghost of the twin: its clock, its voltage, its resyncs (FP-83).
    %   The telemetry here is made by the same model the ghost runs, so a
    %   correct ghost follows it exactly; then a heavier pendulum, which it must not.

    properties
        P
        Columns
    end

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.ProjectFixture(projectRoot));
            testCase.P = furutaParams();
            testCase.Columns = RigLink.Columns;
        end
    end

    methods (Test)
        function followsItsOwnModelExactly(testCase)
            % the voltage of frame k acts from step k to k+1, as on the board
            rows = testCase.telemetry(testCase.P, 400);
            ghost = TwinGhost(Horizon=10);
            feed(ghost, rows, 20);
            testCase.verifyEqual(ghost.Resyncs, 1);
            testCase.verifyLessThan(max(abs(ghost.PeakError)), 1e-9);
            testCase.verifyEqual(ghost.Step, rows(end, testCase.Columns == "step"));
        end

        function fillsInLostFrames(testCase)
            % every other frame lost: the ghost runs the missing step with the last voltage
            rows = testCase.telemetry(testCase.P, 400, Hold=2);
            ghost = TwinGhost(Horizon=10);
            feed(ghost, rows(1:2:end, :), 7);
            testCase.verifyLessThan(max(abs(ghost.PeakError)), 1e-9);
        end

        function showsAWrongModel(testCase)
            % the rig's pendulum 20 % heavier than the model's: the ghost drifts from it
            Pheavy = testCase.P;
            Pheavy.m1 = 1.2*Pheavy.m1;
            rows = testCase.telemetry(Pheavy, 200);
            ghost = TwinGhost(Horizon=10);
            feed(ghost, rows, 20);
            testCase.verifyGreaterThan(rad2deg(ghost.PeakError(2)), 0.5);
        end

        function resyncsEveryHorizon(testCase)
            Pheavy = testCase.P;
            Pheavy.m1 = 1.2*Pheavy.m1;
            rows = testCase.telemetry(Pheavy, 201);     % 1 s after the first frame
            ghost = TwinGhost(Horizon=0.2);
            feed(ghost, rows, 20);
            testCase.verifyEqual(ghost.Resyncs, 1 + 5);
            testCase.verifyGreaterThan(ghost.LastHorizonPeak(2), 0);
            testCase.verifyEqual(ghost.Error, [0 0]);  % the last frame resynced it
        end

        function resyncTakesTheNextFrame(testCase)
            rows = testCase.telemetry(testCase.P, 100);
            ghost = TwinGhost(Horizon=10);
            feed(ghost, rows(1:50, :), 10);
            ghost.resync();
            ghost.advance(rows(51, :));
            xHat = rows(51, ismember(testCase.Columns, ["xHat1", "xHat2", "xHat3", "xHat4"]));
            testCase.verifyEqual(ghost.State', xHat);
            testCase.verifyEqual(ghost.Resyncs, 2);
        end

        function restartsAfterALongGap(testCase)
            rows = testCase.telemetry(testCase.P, 100);
            rows(51:end, testCase.Columns == "step") = rows(51:end, testCase.Columns == "step") + 1000;   % 5 s with no frames
            ghost = TwinGhost(Horizon=10);
            feed(ghost, rows, 10);
            testCase.verifyEqual(ghost.Resyncs, 2);
        end

        function ignoresFramesItHasSeen(testCase)
            rows = testCase.telemetry(testCase.P, 100);
            ghost = TwinGhost(Horizon=10);
            ghost.advance(rows(1:60, :));
            state = ghost.State;
            ghost.advance(rows(41:60, :));             % the console asks for the last few again
            testCase.verifyEqual(ghost.State, state);
        end
    end

    methods
        function rows = telemetry(testCase, P, n, opts)
            % n frames of a plant P swinging under a voltage, as the board would send them
            arguments
                testCase
                P
                n
                opts.Hold (1,1) double = 1           % steps each voltage is held
            end
            c = testCase.Columns;
            rows = zeros(n, numel(c));
            x = [0; 2.5; 0; 0];                      % 143 deg from upright, at rest
            for k = 1:n
                u = 4*sin(2*pi*floor((k - 1)/opts.Hold)*opts.Hold*testCase.P.Ts*1.5);
                rows(k, c == "step") = 1000 + k;
                rows(k, ismember(c, ["xHat1", "xHat2", "xHat3", "xHat4"])) = x';
                rows(k, c == "theta0") = x(1);
                rows(k, c == "theta1") = x(2);
                rows(k, c == "uMotor") = u;
                x = rk4(x, u, P, testCase.P.Ts);
            end
        end
    end
end

function feed(ghost, rows, chunk)
% in chunks, as the console reads them
for k = 1:chunk:size(rows, 1)
    ghost.advance(rows(k:min(k + chunk - 1, end), :));
end
end

function x = rk4(x, u, P, h)
k1 = furutaDynamics(x, u, P);
k2 = furutaDynamics(x + h/2*k1, u, P);
k3 = furutaDynamics(x + h/2*k2, u, P);
k4 = furutaDynamics(x + h*k3, u, P);
x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
