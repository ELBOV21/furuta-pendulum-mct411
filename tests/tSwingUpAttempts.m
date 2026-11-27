classdef tSwingUpAttempts < matlab.unittest.TestCase
    %tSwingUpAttempts Counting and judging swing-up attempts (analysis/swingUpAttempts, FP-68).

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.ProjectFixture(projectRoot));
        end
    end

    methods (Test)
        function rigRunRBaseline(testCase)
            % Run R (2026-11-22, before FP-66): 23 attempts, 16 caught, 6 ran past the trip limit
            [T, v] = swingUpAttempts(loadHardwareRun("2026-11-22_poleplacement_swingUp_run2.mat"));
            testCase.verifyEqual(height(T), 23);
            testCase.verifyEqual(v.caught, 16);
            testCase.verifyEqual(nnz(T.outcome == "limit"), 6);
            testCase.verifyFalse(v.pass);
        end

        function eachOutcome(testCase)
            % A made-up run: caught at 2 s; caught at 12 s (slow); arm past the limit;
            % Recover; stopped by the operator at 1 s (aborted); still swinging at the end
            Ts = 0.005;
            S = ControlMode.SwingUp; B = ControlMode.Stabilize; I = ControlMode.Idle; C = ControlMode.Recover;
            pieces = {S 2 0; B 3 0; S 12 0; B 3 0; S 3 2.5; B 3 0; S 3 0; C 2 0; S 1 0; I 1 0; S 11 0};
            mode = ControlMode.empty(0, 1);
            theta0 = zeros(0, 1);
            for k = 1:size(pieces, 1)
                n = round(pieces{k, 2}/Ts);
                mode = [mode; repmat(pieces{k, 1}, n, 1)]; %#ok<AGROW>
                theta0 = [theta0; pieces{k, 3}*ones(n, 1)]; %#ok<AGROW>
            end
            run.t = (0:numel(mode) - 1)'*Ts;
            run.mode = mode;
            run.xHat = [theta0, zeros(numel(mode), 3)];
            [T, v] = swingUpAttempts(run, ArmLimit=2);
            testCase.verifyEqual(string(T.outcome)', ["caught", "slow", "limit", "recover", "aborted", "notCaught"]);
            testCase.verifyEqual(v.attempts, 5);
            testCase.verifyEqual(v.caught, 1);
            testCase.verifyFalse(v.pass, "fewer than 10 attempts never pass");
        end

        function aTripCountsAsTheLimit(testCase)
            Ts = 0.005;
            n = round(2/Ts);
            run.t = (0:2*n - 1)'*Ts;
            run.mode = [repmat(ControlMode.SwingUp, n, 1); repmat(ControlMode.Stabilize, n, 1)];
            run.xHat = zeros(2*n, 4);
            run.hardware.trip = [zeros(n, 1); 1; zeros(n - 1, 1)];    % trip just after the catch
            T = swingUpAttempts(run);
            testCase.verifyEqual(string(T.outcome), "limit");
        end
    end
end
