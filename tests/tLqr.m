classdef tLqr < matlab.unittest.TestCase
    %tLqr The LQR balance law and its gains (FP-49).
    %   Guards params/lqrGains.m (written by analysis/lqrDesign.m) against a
    %   parameter or model change that breaks the design: discrete
    %   stability, margins, the voltage at the release, and the standard
    %   disturbance on the simulation harness.

    properties
        P
        R
        G
    end

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture( ...
                matlab.unittest.fixtures.ProjectFixture(projectRoot));
            testCase.P = furutaParams();
            testCase.R = controlRequirements();
            testCase.G = lqrGains();
        end
    end

    methods (Test)
        function lawIsStateFeedbackPlusCompensation(testCase)
            gains = struct(K=[1 2 3 4], uc=0.5, uSmooth=0.1);
            x = [0.1; -0.2; 0.3; 0.05];
            v = -gains.K*(x - [0.05; 0; 0; 0]);
            testCase.verifyEqual(lqrLaw(x, 0.05, gains), v + 0.5*tanh(v/0.1), AbsTol=1e-12);
            testCase.verifyEqual(lqrLaw([0.05; 0; 0; 0], 0.05, gains), 0, AbsTol=1e-12);
        end

        function closedLoopIsStableAtTs(testCase)
            sys = furutaLinearModel(testCase.P, "upright");
            sysd = c2d(ss(sys.A, sys.B, eye(4), 0), testCase.P.Ts);
            testCase.verifyLessThan(max(abs(eig(sysd.A - sysd.B*testCase.G.K))), 1);
        end

        function loopMarginsAreHealthy(testCase)
            sys = furutaLinearModel(testCase.P, "upright");
            sysd = c2d(ss(sys.A, sys.B, eye(4), 0), testCase.P.Ts);
            m = allmargin(ss(sysd.A, sysd.B, testCase.G.K, 0, testCase.P.Ts));
            testCase.verifyLessThan(min(m.GainMargin), 0.6);      % can lose 40 % of the gain
            testCase.verifyGreaterThan(max(m.GainMargin), 2);     % and double it
            testCase.verifyGreaterThan(m.PhaseMargin, 45);
        end

        function releaseKickWithinVoltageLimit(testCase)
            x0 = [0; testCase.R.disturbanceTheta1; 0; 0];
            testCase.verifyLessThanOrEqual(abs(lqrLaw(x0, 0, testCase.G)), testCase.R.maxVoltage);
        end

        function meetsRequirementsOnHarness(testCase)
            out = runScenario("disturbance", Law=ControlLaw.Lqr, Gains=testCase.G, StopTime=6);
            result = checkRequirements(out, testCase.R);
            testCase.verifyTrue(all(result.pass), formattedDisplayText(result(~result.pass, :)));
        end

        function balancesTheSimscapePlant(testCase)
            out = runScenario("disturbance", Law=ControlLaw.Lqr, Gains=testCase.G, Plant="simscape", StopTime=4);
            testCase.verifyTrue(all(out.mode(out.t > 1) == ControlMode.Stabilize));
            testCase.verifyLessThan(abs(out.x(end, 2)), testCase.R.settlingBand);
        end
    end
end
