classdef tVelocityFilter < matlab.unittest.TestCase
    %tVelocityFilter The velocity estimate, its cutoff and the hardware run log (FP-72).
    %   The cutoff of P.velocityCutoff was chosen with an offline copy of the
    %   controller's filter (velocityEstimate) on hardware runs: that copy
    %   must match what the board computed. The margins with the filter in
    %   the loop must stay comfortable, and saveHardwareRun must store what
    %   the analysis reads.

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

        function saveHardwareRunStoresTheLog(testCase)
            t = (0:99)'*0.005;
            named = @(name, data) setfield(timeseries(data, t), "Name", name);
            signals = {named("sensors.theta0", 0.1*t), named("sensors.theta1", pi - t), ...
                named("status.xHat(1)", t), named("status.xHat(2)", t), named("status.xHat(3)", t), ...
                named("status.xHat(4)", t), named("u", 0*t), named("status.uRequest", 2*t), ...
                named("status.mode", 0*t), named("status.gateOpen", 0*t), ...
                named("gapUs", 5000 + 0*t), named("failedReadsHold:1", 0*t), ...
                named("peakGapUsHold:1", 5100 + 0*t), named("overrunsHold:1", 3 + 0*t)};
            id = Simulink.sdi.createRun("tVelocityFilter", "vars", signals{:});
            testCase.addTeardown(@() Simulink.sdi.deleteRun(id));
            folder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            file = saveHardwareRun("unit", "test", Law="none", Folder=folder);
            testCase.verifyEqual(string(file), string(fullfile(folder, ...
                string(datetime("today"), "yyyy-MM-dd") + "_none_unit_run1.mat")));
            run = load(file).run;
            testCase.verifyEqual(run.theta1, pi - t, AbsTol=1e-12);
            testCase.verifyEqual(run.uRequest, 2*t, AbsTol=1e-12);
            testCase.verifyEqual(run.gapUs, 5000 + 0*t);
            testCase.verifyEqual([run.failedReads, run.peakGapUs, run.overruns], [0, 5100, 3]);
            testCase.verifyEqual(run.Ts, 0.005, AbsTol=1e-12);
        end
    end
end
