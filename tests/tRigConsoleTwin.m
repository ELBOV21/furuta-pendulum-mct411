classdef tRigConsoleTwin < matlab.unittest.TestCase
    %tRigConsoleTwin The twin in the console, on a replayed rig run (FP-83).

    properties
        Console
    end

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.ProjectFixture(projectRoot));
        end
    end

    methods (TestMethodSetup)
        function connectToAReplay(testCase)
            testCase.Console = rigConsole(Replay="2026-11-28_lqr_swingUp_run1.mat", ReplayStart=10);   % the swing-up of this 60 s run
            testCase.addTeardown(@() close(testCase.Console));
            connect = findobj(testCase.Console, Type="uibutton", Text="CONNECT");
            connect.ButtonPushedFcn(connect, []);
            pause(4);                                   % the timers run during the pause
        end
    end

    methods (Test)
        function twinFollowsWithinATenthOfASecond(testCase)
            % sampled 20 times: the twin mostly shows a frame of the last 0.5 s, and the median lag
            % (newest frame's arrival to the twin drawing it) is under 0.1 s
            U = testCase.Console.UserData;
            link = U.link();
            % (just after a MATLAB stall the link reads a burst and the twin shows the frame before
            % it until its next tick, so not every sample can be recent)
            lag = zeros(20, 1);
            recent = false(20, 1);
            for k = 1:20
                pause(0.1);
                rows = link.recent(0.5);
                recent(k) = min(abs(rows(:, 3) - U.twin.Theta0) + abs(rows(:, 4) - U.twin.Theta1)) < 1e-12;
                lag(k) = U.lag();
            end
            testCase.verifyGreaterThanOrEqual(mean(recent), 0.8, sprintf("%d of 20 recent", nnz(recent)));
            testCase.verifyLessThan(median(lag), 0.1, sprintf("median lag %.3f s", median(lag)));
        end

        function ghostRunsAndResyncs(testCase)
            U = testCase.Console.UserData;
            testCase.verifyGreaterThan(U.ghost.Resyncs, 10);   % every 0.2 s for 4 s
            testCase.verifyFalse(any(isnan(U.ghost.LastHorizonPeak)));
            labels = findobj(testCase.Console, "Type", "uilabel");
            testCase.verifyTrue(any(startsWith(string({labels.Text}), "model error over")));
        end

        function viewOffStopsTheTwin(testCase)
            U = testCase.Console.UserData;
            dropdowns = findobj(testCase.Console, "Type", "uidropdown");
            view_ = dropdowns(arrayfun(@(d) any(d.Items == "Twin only"), dropdowns));
            view_.Value = "Off";
            view_.ValueChangedFcn(view_, []);
            frozen = [U.twin.Theta0, U.twin.Theta1];
            pause(1);
            testCase.verifyEqual([U.twin.Theta0, U.twin.Theta1], frozen);
            view_.Value = "Twin only";
            view_.ValueChangedFcn(view_, []);
            pause(1);
            testCase.verifyNotEqual([U.twin.Theta0, U.twin.Theta1], frozen);
        end
    end
end
