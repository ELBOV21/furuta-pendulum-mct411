classdef tVelocityFilter < matlab.unittest.TestCase
    %tVelocityFilter The velocity estimate and its cutoff (FP-72).
    %   The cutoff of P.velocityCutoff was chosen with an offline copy of the
    %   controller's filter (velocityEstimate) on hardware runs: that copy
    %   must match what the board computed, and the margins with the filter
    %   in the loop must stay comfortable.

    properties
        P
        G
        swing
    end

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture( ...
                matlab.unittest.fixtures.ProjectFixture(projectRoot));
            testCase.P = furutaParams();
            testCase.G = lqrGains();
            testCase.swing = load(fullfile(projectRoot, "data", ...
                "2026-11-20_none_swing_run1.mat")).run;
        end
    end

    methods (Test)
        function replayMatchesTheBoard(testCase)
            % The board ran the 15 Hz filter: the offline copy gives the same numbers
            run = testCase.swing;
            v = velocityEstimate([run.theta0, run.theta1], 15, run.Ts);
            testCase.verifyEqual(v, run.xHat(:, 3:4), AbsTol=1e-9);
        end

        function rampGivesItsSpeed(testCase)
            Ts = testCase.P.Ts;
            t = (0:399)'*Ts;
            theta = [0.5*t, wrapToPi(pi - 2*t)];        % the pendulum crosses +-pi
            v = velocityEstimate(theta, 15, Ts);
            testCase.verifyEqual(v(end, :), [0.5, -2], AbsTol=1e-6);
        end

        function realGapsEqualTsGiveTheSameEstimate(testCase)
            Ts = testCase.P.Ts;
            theta = sin((0:199)'*Ts*10);
            [v, vRealDt] = velocityEstimate(theta, 15, Ts, repmat(Ts*1e6, 200, 1));
            testCase.verifyEqual(vRealDt, v, AbsTol=1e-12);
        end

        function chosenCutoffKeepsMargins(testCase)
            T = velocityFilterMargins(testCase.P.velocityCutoff, testCase.G.K, testCase.P);
            testCase.verifyLessThan(T.largestPole, 1);
            testCase.verifyGreaterThan(T.phaseMarginDeg, 45);
            testCase.verifyGreaterThan(T.delayMarginMs, 4*testCase.P.Ts*1e3);
        end

        function lowerCutoffCostsPhaseMargin(testCase)
            T = velocityFilterMargins([5 15 Inf], testCase.G.K, testCase.P);
            testCase.verifyTrue(issorted(T.phaseMarginDeg));
        end

        function chosenCutoffIsNearTheHardwareBest(testCase)
            % On the real swing, the chosen cutoff is within 15 % of the
            % smallest error of the estimate the controller runs
            T = swingVelocityError(testCase.swing, [5 8 10 15 20 30 50 Inf], 30);
            chosen = T.rmsError(T.cutoffHz == testCase.P.velocityCutoff);
            testCase.verifyLessThan(chosen, 1.15*min(T.rmsError));
        end
    end
end
