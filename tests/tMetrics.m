classdef tMetrics < matlab.unittest.TestCase
    %tMetrics The benchmark metrics on signals whose answers are known (FP-87).

    properties (Constant)
        Dt = 1e-4
    end

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.ProjectFixture(projectRoot));
        end
    end

    %% Each metric on a known signal
    methods (Test)
        function integralsOfAnExponential(testCase)
            % e = 5 exp(-t/tau): IAE = 5 tau, ISE = 25 tau/2, ITAE = 5 tau^2 (to infinity)
            tau = 0.2;
            t = (0:testCase.Dt:5)';
            e = 5*exp(-t/tau);
            testCase.verifyEqual(metrics.iae(t, e), 5*tau, RelTol=1e-4);
            testCase.verifyEqual(metrics.ise(t, e), 25*tau/2, RelTol=1e-4);
            testCase.verifyEqual(metrics.itae(t, e), 5*tau^2, RelTol=1e-4);
        end

        function itaeCountsFromTheFirstSample(testCase)
            t = (10:testCase.Dt:11)';
            testCase.verifyEqual(metrics.itae(t, ones(size(t))), 0.5, RelTol=1e-6);
        end

        function overshootAndPeakTimeOfADampedOscillation(testCase)
            % e = exp(-z wn t)(cos wd t + z/sqrt(1-z^2) sin wd t): the step error of a second-order
            % system; overshoot exp(-pi z/sqrt(1-z^2)) at t = pi/wd
            z = 0.3; wn = 10; wd = wn*sqrt(1 - z^2);
            t = (0:testCase.Dt:3)';
            e = exp(-z*wn*t).*(cos(wd*t) + z/sqrt(1 - z^2)*sin(wd*t));
            [percent, at] = metrics.overshoot(t, e);
            testCase.verifyEqual(percent, 100*exp(-pi*z/sqrt(1 - z^2)), RelTol=1e-3);
            testCase.verifyEqual(at, pi/wd, AbsTol=2*testCase.Dt);
            testCase.verifyEqual(metrics.peakTime(t, e), pi/wd, AbsTol=2*testCase.Dt);
        end

        function noOvershootWithoutACrossing(testCase)
            t = (0:0.01:1)';
            [percent, at] = metrics.overshoot(t, exp(-t));
            testCase.verifyEqual(percent, 0);
            testCase.verifyTrue(isnan(at));
            testCase.verifyEqual(metrics.overshoot(t, -exp(-t)), 0, "a negative start too");
        end

        function riseTimeFrom90To10Percent(testCase)
            % 5 exp(-t/0.2): 90 % at 0.2 ln(1/0.9), 10 % at 0.2 ln 10, so the rise is 0.2 ln 9
            t = (0:testCase.Dt:3)';
            testCase.verifyEqual(metrics.riseTime(t, 5*exp(-t/0.2)), 0.2*log(9), AbsTol=2*testCase.Dt);
            testCase.verifyEqual(metrics.riseTime(t, -5*exp(-t/0.2)), 0.2*log(9), "a negative start too", AbsTol=2*testCase.Dt);
            testCase.verifyEqual(metrics.riseTime(t, 2*ones(size(t))), Inf, "never gets there");
            testCase.verifyTrue(isnan(metrics.riseTime(t, zeros(size(t)))), "nothing to rise from");
        end

        function settlingTimeIntoTheBand(testCase)
            % 5 exp(-t/0.2) leaves the band of 1 at t = 0.2 ln 5
            t = (0:testCase.Dt:3)';
            testCase.verifyEqual(metrics.settlingTime(t, 5*exp(-t/0.2), 1), 0.2*log(5), AbsTol=2*testCase.Dt);
            testCase.verifyEqual(metrics.settlingTime(t, 0.5*ones(size(t)), 1), 0, "never outside");
            testCase.verifyEqual(metrics.settlingTime(t, 2*ones(size(t)), 1), Inf, "never settles");
            testCase.verifyEqual(metrics.settlingTime(t + 7, 5*exp(-t/0.2), 1), 0.2*log(5), "time from the first sample", AbsTol=2*testCase.Dt);
        end

        function steadyStateErrorOverTheLastWindow(testCase)
            t = (0:0.001:10)';
            e = 2 + 0.5*sin(2*pi*5*t);           % offset 2, ripple of rms 0.5/sqrt(2)
            e(t < 5) = 50;                        % a large start that must not count
            [m, r] = metrics.steadyStateError(t, e, 1);
            testCase.verifyEqual(m, 2, AbsTol=1e-3);
            testCase.verifyEqual(r, sqrt(4 + 0.125), RelTol=1e-3);
        end

        function maxDeviationAndPeakControl(testCase)
            testCase.verifyEqual(metrics.maxDeviation([1 -7 3]), 7);
            testCase.verifyEqual(metrics.peakControl([2; -11; 4]), 11);
        end

        function saturationIsWeightedByTime(testCase)
            % at the limit for the first half second, sampled 100 times as densely
            t = [linspace(0, 0.5, 1000), linspace(0.51, 1, 10)]';
            u = [10*ones(1000, 1); zeros(10, 1)];
            testCase.verifyEqual(metrics.saturation(t, u, 10), 0.5, AbsTol=0.02);
        end

        function steadyStateErrorIsWeightedByTime(testCase)
            % a square wave of +-1 with many more samples on the +1 half (as a solver bunches
            % its steps): the time-weighted mean is 0 and the rms 1, whatever the spacing
            t = [linspace(0, 0.5, 400), linspace(0.5 + 1e-9, 1, 10)]';
            e = [ones(400, 1); -ones(10, 1)];
            [m, r] = metrics.steadyStateError(t, e, 1);
            testCase.verifyEqual(m, 0, AbsTol=0.03);
            testCase.verifyEqual(r, 1, AbsTol=1e-9);
        end

        function rmsControlOfASine(testCase)
            t = (0:testCase.Dt:2)';
            testCase.verifyEqual(metrics.rmsControl(t, 6*sin(2*pi*t)), 6/sqrt(2), RelTol=1e-4);
            uneven = sort([0; rand(500, 1); 1]);
            testCase.verifyEqual(metrics.rmsControl(uneven, 3*ones(size(uneven))), 3, "weighted by time, whatever the spacing", RelTol=1e-12);
        end

        function saturationFractionAndLongestStretch(testCase)
            t = (0:0.01:9.99)';
            u = zeros(size(t));
            u(t >= 1 & t < 1.5) = 11;            % 0.5 s at +11
            u(t >= 3 & t < 3.2) = -10.95;        % 0.2 s at -11 within 1 %
            [fraction, longest] = metrics.saturation(t, u, 11);
            testCase.verifyEqual(fraction, 0.7/9.99, AbsTol=1e-12);   % 0.7 s of the 9.99 s between the first and last sample
            testCase.verifyEqual(longest, 0.49, AbsTol=1e-9);
        end
    end

    %% The protocol's tests on runs
    methods (Test)
        function releaseInSimulationMeetsTheRequirementsTable(testCase)
            % the design LQR on the standard disturbance: the same numbers as checkRequirements
            previous = gainSet("design");
            testCase.addTeardown(@() gainSet(previous));
            out = runScenario("disturbance", Law=ControlLaw.Lqr, StopTime=5);
            row = benchmarkMetrics(out, "release");
            req = checkRequirements(out);
            value = @(name) req.value(req.requirement == name);
            testCase.verifyEqual(row.maxDeviation, value("largest |theta1|"), AbsTol=1e-9);
            testCase.verifyEqual(row.overshootPct, value("theta1 overshoot past 0"), AbsTol=1e-9);
            testCase.verifyEqual(row.settlingTimeS, value("theta1 settling time into the band"), AbsTol=0.01);
            testCase.verifyEqual(row.source, "simulation");
            testCase.verifyTrue(row.held);
        end

        function stepOnTheRigStartsAtTheTargetChange(testCase)
            % a made-up rig run: the arm follows a target step from 0 to 20 deg at 2 s
            run = madeUpRigRun();
            row = benchmarkMetrics(run, "step");
            testCase.verifyEqual(row.startS, 2, AbsTol=1e-9);
            testCase.verifyEqual(row.maxDeviation, 20, "the error starts at -20 deg", AbsTol=1e-9);
            testCase.verifyEqual(row.settlingTimeS, 0.5*log(4), "20 exp(-t/0.5) inside 5 deg", AbsTol=0.01);
            testCase.verifyEqual(row.source, "rig");
            testCase.verifyEqual(row.saturatedFraction, 0, "11 V never reached");
        end
    end
end

function run = madeUpRigRun()
% the fields loadHardwareRun gives, for a 12 s run with a 20 deg arm target step at 2 s
Ts = 0.005;
t = (0:Ts:12)';
n = numel(t);
ref = deg2rad(20)*(t >= 2);
theta0 = ref - deg2rad(20)*exp(-(t - 2)/0.5).*(t >= 2);
run.t = t;
run.tPlant = t;
run.x = [theta0, zeros(n, 3)];
run.u = zeros(n, 1);
run.mode = repmat(ControlMode.Stabilize, n, 1);
run.settings = struct(law=ControlLaw.PolePlacement);
run.hardware = struct(uMotor=2*ones(n, 1), theta0Ref=ref, maxVoltage=11*ones(n, 1));
end
