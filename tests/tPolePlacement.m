classdef tPolePlacement < matlab.unittest.TestCase
    %tPolePlacement The pole-placement balance law and its gains (FP-48).
    %   Guards params/polePlacementGains.m (written by
    %   analysis/polePlacementDesign.m) against a parameter or model change
    %   that breaks the design: the poles land where they were placed, the
    %   margins, the voltage at the release, and the standard disturbance on
    %   the simulation harness.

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
            testCase.G = polePlacementGains();
        end
    end

    methods (Test)
        function lawIsStateFeedbackPlusCompensation(testCase)
            gains = struct(K=[1 2 3 4], uc=0.5, uSmooth=0.1);
            x = [0.1; -0.2; 0.3; 0.05];
            v = -gains.K*(x - [0.05; 0; 0; 0]);
            testCase.verifyEqual(polePlacementLaw(x, 0.05, gains), v + 0.5*tanh(v/0.1), AbsTol=1e-12);
        end

        function polesAreWhereTheyWerePlaced(testCase)
            % pendulum pair at 25 rad/s, zeta 0.95; arm poles at -2 and -2.6 rad/s
            [Ad, Bd] = testCase.discretePlant();
            s = log(eig(Ad - Bd*testCase.G.K))/testCase.P.Ts;
            wanted = [25*(-0.95 + [1i -1i]*sqrt(1 - 0.95^2)), -2, -2.6];
            testCase.verifyEqual(sort(abs(s)), sort(abs(wanted(:))), RelTol=1e-3);
            testCase.verifyEqual(sort(real(s)), sort(real(wanted(:))), AbsTol=1e-2);
        end

        function loopMarginsAreHealthy(testCase)
            [Ad, Bd] = testCase.discretePlant();
            m = allmargin(ss(Ad, Bd, testCase.G.K, 0, testCase.P.Ts));
            testCase.verifyLessThan(min(m.GainMargin), 0.6);
            testCase.verifyGreaterThan(min(m.PhaseMargin), 45);
            testCase.verifyGreaterThan(min(m.DelayMargin)*testCase.P.Ts, 0.03);
        end

        function releaseKickWithinVoltageLimit(testCase)
            x0 = [0; testCase.R.disturbanceTheta1; 0; 0];
            testCase.verifyLessThanOrEqual(abs(polePlacementLaw(x0, 0, testCase.G)), testCase.R.maxVoltage);
        end

        function meetsRequirementsOnHarness(testCase)
            out = runScenario("disturbance", Law=ControlLaw.PolePlacement, Gains=testCase.G, StopTime=6);
            result = checkRequirements(out, testCase.R);
            testCase.verifyTrue(all(result.pass), formattedDisplayText(result(~result.pass, :)));
        end

        function balancesTheSimscapePlant(testCase)
            out = runScenario("disturbance", Law=ControlLaw.PolePlacement, Gains=testCase.G, Plant="simscape", StopTime=4);
            testCase.verifyTrue(all(out.mode(out.t > 1) == ControlMode.Stabilize));
            testCase.verifyLessThan(abs(out.x(end, 2)), testCase.R.settlingBand);
        end
    end

    methods
        function [Ad, Bd] = discretePlant(testCase)
            sys = furutaLinearModel(testCase.P, "upright");
            sd = c2d(ss(sys.A, sys.B, eye(4), 0), testCase.P.Ts);
            Ad = sd.A;
            Bd = sd.B;
        end
    end
end
