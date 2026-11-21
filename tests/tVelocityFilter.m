classdef tVelocityFilter < matlab.unittest.TestCase
    %tVelocityFilter The velocity estimate and its cutoff (FP-72, FP-107).
    %   The estimate divides by the measured time since the previous sample
    %   (velocityStep), because the rig's steps are not evenly spaced. The
    %   cutoff of P.velocityCutoff was chosen with an offline copy of the
    %   filter (velocityEstimate) on hardware runs: that copy must match what
    %   the board computed, and the margins with the filter in the loop must
    %   stay comfortable.

    properties
        P
        G
        swing
        swingMeasuredDt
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
            testCase.swingMeasuredDt = load(fullfile(projectRoot, "data", ...
                "2026-11-20_none_swing_run2.mat")).run;
        end
    end

    methods (Test)
        function unevenSamplesGiveTheTrueSpeed(testCase)
            % The rig's steps alternate 6.37 / 3.63 ms (FP-107): dividing by
            % the measured interval gives a ramp's speed exactly, dividing by
            % Ts is 27 % off every other step
            P = testCase.P;
            dt = repmat([6.37e-3; 3.63e-3], 200, 1);
            t = cumsum(dt);
            theta = [0.5*t, wrapToPi(pi - 2*t)]';
            measured = [0; 0];
            fixed = [0; 0];
            for k = 2:numel(t)
                measured = velocityStep(measured, theta(:, k - 1), theta(:, k), dt(k), P);
                fixed = velocityStep(fixed, theta(:, k - 1), theta(:, k), P.Ts, P);
            end
            testCase.verifyEqual(measured, [0.5; -2], AbsTol=1e-9);
            testCase.verifyGreaterThan(abs(fixed(2) + 2), 0.05);
        end

        function implausibleIntervalFallsBackToTs(testCase)
            P = testCase.P;
            expected = velocityStep([0; 0], [0; 0], [1e-3; 2e-3], P.Ts, P);
            for dt = [0, NaN, -P.Ts, 0.1*P.Ts, 50*P.Ts]
                testCase.verifyEqual(velocityStep([0; 0], [0; 0], [1e-3; 2e-3], dt, P), expected);
            end
        end

        function replayWithGapsIsTheBoardCode(testCase)
            % velocityEstimate with the measured gaps computes what the
            % controller's velocityStep computes
            run = testCase.swing;
            P = testCase.P;
            [~, replay] = velocityEstimate([run.theta0, run.theta1], P.velocityCutoff, P.Ts, run.gapUs);
            velocity = [0; 0];
            board = zeros(numel(run.t), 2);
            for k = 2:numel(run.t)
                velocity = velocityStep(velocity, [run.theta0(k - 1); run.theta1(k - 1)], ...
                    [run.theta0(k); run.theta1(k)], run.gapUs(k)*1e-6, P);
                board(k, :) = velocity';
            end
            testCase.verifyEqual(replay, board, AbsTol=1e-9);
        end

        function boardDividesByTheMeasuredInterval(testCase)
            % Run D (FP-107 controller, 15 Hz at the time): the board's
            % estimate is the replay over the measured gaps, not over Ts
            run = testCase.swingMeasuredDt;
            [overTs, overDt] = velocityEstimate([run.theta0, run.theta1], 15, run.Ts, run.gapUs);
            testCase.verifyEqual(run.xHat(:, 3:4), overDt, AbsTol=1e-6);
            testCase.verifyGreaterThan(max(abs(run.xHat(:, 3:4) - overTs), [], "all"), 0.1);
        end

        function replayMatchesTheBoard(testCase)
            % The board ran the 15 Hz filter over Ts (before FP-107): the
            % offline copy gives the same numbers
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

        function chosenCutoffHalvesTheHardwareError(testCase)
            % On run D, the chosen cutoff with the measured interval has at
            % most 60 % of the error of 15 Hz over Ts (the FP-72 estimator)
            % and at most 5 ms of lag
            run = testCase.swingMeasuredDt;
            chosen = swingVelocityError(run, testCase.P.velocityCutoff, [5 25]);
            before = swingVelocityError(run, 15, [5 25]);
            testCase.verifyLessThan(chosen.rmsErrorRealDt, 0.6*before.rmsError);
            testCase.verifyLessThanOrEqual(chosen.lagMs, 5);
        end
    end
end
