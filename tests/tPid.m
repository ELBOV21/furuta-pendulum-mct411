classdef tPid < matlab.unittest.TestCase
    %tPid The two-loop PID balance law and its gains (FP-47).
    %   Checks models/controllers/PidController.slx on its own (the formula,
    %   the integral clamp and its reset) and guards params/pidGains.m (written
    %   by analysis/pidDesign.m) against a parameter or model change that breaks
    %   the design: discrete stability, margins, the voltage at the release,
    %   and the standard disturbance on the simulation harness.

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
            testCase.G = pidGains();
        end
    end

    methods (Test)
        function lawIsTwoLoopsPlusCompensation(testCase)
            g = struct(Kp1=40, Kd1=4, Kp0=1, Ki0=0, Kd0=2, iLimit=3, resetTheta1=deg2rad(30), uc=0.5, uSmooth=0.1);
            x = [0.1; -0.02; 0.3; 0.05];
            u = testCase.runLaw(g, x, 0.04, 0.05);
            v = g.Kp1*x(2) + g.Kd1*x(4) + g.Kp0*(x(1) - 0.04) + g.Kd0*x(3);
            testCase.verifyEqual(u(1), v + g.uc*tanh(v/g.uSmooth), AbsTol=1e-9);
        end

        function integralGrowsThenClamps(testCase)
            g = struct(Kp1=0, Kd1=0, Kp0=0, Ki0=10, Kd0=0, iLimit=0.5, resetTheta1=deg2rad(30), uc=0, uSmooth=0.1);
            [u, t] = testCase.runLaw(g, [0.2; 0; 0; 0], 0, 1);
            early = t > 0 & t <= 0.1;
            testCase.verifyEqual(u(early), g.Ki0*0.2*t(early), AbsTol=1e-9);   % forward Euler: y(k) = y(k-1) + Ts*u(k-1)
            testCase.verifyEqual(u(end), g.iLimit, AbsTol=1e-12);
        end

        function integralHeldAtZeroWhenNotBalancing(testCase)
            g = struct(Kp1=0, Kd1=0, Kp0=0, Ki0=10, Kd0=0, iLimit=3, resetTheta1=deg2rad(30), uc=0, uSmooth=0.1);
            u = testCase.runLaw(g, [0.2; deg2rad(90); 0; 0], 0, 0.5);
            testCase.verifyEqual(max(abs(u)), 0);
        end

        function closedLoopIsStableAtTs(testCase)
            [Ad, Bd] = testCase.augmentedPlant();
            testCase.verifyLessThan(max(abs(eig(Ad + Bd*testCase.gainRow()))), 1);
        end

        function loopMarginsAreHealthy(testCase)
            [Ad, Bd] = testCase.augmentedPlant();
            m = allmargin(ss(Ad, Bd, -testCase.gainRow(), 0, testCase.P.Ts));
            testCase.verifyLessThan(min(m.GainMargin), 0.6);                    % can lose 40 % of the gain
            testCase.verifyGreaterThan(min(m.PhaseMargin), 45);
            testCase.verifyGreaterThan(min(m.DelayMargin)*testCase.P.Ts, 0.025);  % 25 ms of extra delay
        end

        function releaseKickWithinVoltageLimit(testCase)
            kick = testCase.G.Kp1*testCase.R.disturbanceTheta1 + testCase.G.uc;
            testCase.verifyLessThanOrEqual(kick, testCase.R.maxVoltage);
        end

        function meetsRequirementsOnHarness(testCase)
            out = runScenario("disturbance", Law=ControlLaw.Pid, Gains=testCase.G, StopTime=6);
            result = checkRequirements(out, testCase.R);
            testCase.verifyTrue(all(result.pass), formattedDisplayText(result(~result.pass, :)));
        end

        function balancesTheSimscapePlant(testCase)
            out = runScenario("disturbance", Law=ControlLaw.Pid, Gains=testCase.G, Plant="simscape", StopTime=4);
            testCase.verifyTrue(all(out.mode(out.t > 1) == ControlMode.Stabilize));
            testCase.verifyLessThan(abs(out.x(end, 2)), testCase.R.settlingBand);
        end
    end

    methods
        function k = gainRow(testCase)
            % [Kp0 Kp1 Kd0 Kd1 Ki0]: u = k*[x; int(theta0)]
            g = testCase.G;
            k = [g.Kp0 g.Kp1 g.Kd0 g.Kd1 g.Ki0];
        end

        function [Ad, Bd] = augmentedPlant(testCase)
            sys = furutaLinearModel(testCase.P, "upright");
            sd = c2d(ss([sys.A zeros(4, 1); 1 0 0 0 0], [sys.B; 0], eye(5), 0), testCase.P.Ts);
            Ad = sd.A;
            Bd = sd.B;
        end

        function [u, t] = runLaw(testCase, g, x, ref, T)
            % PidController.slx alone, with constant inputs xHat = x and theta0Ref = ref
            mdl = "PidController";
            load_system(mdl);
            t = (0:testCase.P.Ts:T)';
            inputs = Simulink.SimulationData.Dataset();
            inputs = inputs.addElement(timeseries(repmat(x.', numel(t), 1), t), "xHat");
            inputs = inputs.addElement(timeseries(repmat(ref, numel(t), 1), t), "theta0Ref");
            in = Simulink.SimulationInput(mdl);
            in = setExternalInput(in, inputs);
            in = setVariable(in, "G", g, Workspace=mdl);
            in = setModelParameter(in, StopTime=string(T), SaveOutput="on", OutputSaveName="yout", SaveFormat="Dataset");
            out = sim(in);
            y = out.yout{1}.Values;
            u = y.Data(:);
            t = y.Time;
        end
    end
end
