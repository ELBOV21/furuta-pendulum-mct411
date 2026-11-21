classdef tFurutaController < matlab.unittest.TestCase
    %tFurutaController The controller skeleton in the simulation harness (FP-45).
    %   Runs models/FurutaSimHarness.slx (FurutaController driving
    %   FurutaPlantAnalytic) and checks the supervisor and the safety gate:
    %   which mode each situation gives, and that the voltage is cut when it
    %   must be. The control laws are still placeholders (0 V), so these
    %   tests do not depend on any gain.

    properties
        P
        R
    end

    properties (Constant)
        Harness = "FurutaSimHarness"
    end

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture( ...
                matlab.unittest.fixtures.ProjectFixture(projectRoot));
            testCase.P = furutaParams();
            testCase.R = controlRequirements();
        end
    end

    methods (Test)
        function hangingAndEnabledIsIdle(testCase)
            r = testCase.runHarness([0; pi; 0; 0], testCase.commands(), 1);
            testCase.verifyEqual(unique(r.mode), ControlMode.Idle);
            testCase.verifyEqual(max(abs(r.u)), 0);
        end

        function nearUprightIsStabilizeUntilItFalls(testCase)
            % Placeholder law gives 0 V: caught at 5 deg, then falls out of the capture region
            r = testCase.runHarness([0; deg2rad(5); 0; 0], testCase.commands(), 1.5);
            testCase.verifyEqual(r.mode(1), ControlMode.Stabilize);
            testCase.verifyEqual(r.mode(end), ControlMode.Idle);
            leaves = find(r.mode ~= ControlMode.Stabilize, 1);
            testCase.verifyGreaterThan(abs(r.xHat(leaves, 2)), testCase.R.captureTheta1 - 0.05);
        end

        function stabilizeHoldsThroughFastMotionUntilFallAngle(testCase)
            % Hysteresis (FP-74): it enters inside the capture region, then
            % stays while |theta1| < R.fallTheta1 even when |dtheta1| passes
            % the capture speed, as the rig's shake does; past it, it gives up.
            % A 4 V clamp makes this start unrecoverable.
            R = testCase.R;
            clamped = furutaParams();
            clamped.uLimit = 4;
            out = runScenario("disturbance", x0=[0; deg2rad(10); 0; 2.5], ControllerP=clamped, StopTime=1.5);
            fast = abs(out.xHat(:, 4)) > R.captureDtheta1 & abs(out.xHat(:, 2)) < R.fallTheta1;
            testCase.assertNotEmpty(find(fast, 1), "the run never moved faster than the capture speed");
            testCase.verifyTrue(all(out.mode(fast) == ControlMode.Stabilize));
            fallen = abs(out.xHat(:, 2)) > R.fallTheta1 + 0.05;
            testCase.verifyTrue(all(out.mode(fallen) ~= ControlMode.Stabilize));
        end

        function disabledIsIdleAndGateClosed(testCase)
            r = testCase.runHarness([0; deg2rad(5); 0; 0], testCase.commands(enable=false), 0.5);
            testCase.verifyEqual(unique(r.mode), ControlMode.Idle);
            testCase.verifyFalse(any(r.gateOpen));
        end

        function swingUpAllowedOpensGate(testCase)
            r = testCase.runHarness([0; pi; 0; 0], testCase.commands(swingUp=true), 0.5);
            testCase.verifyEqual(unique(r.mode), ControlMode.SwingUp);
            testCase.verifyTrue(all(r.gateOpen));
        end

        function armPastSoftLimitIsSafeStop(testCase)
            x0 = [testCase.P.theta0Limit + deg2rad(10); pi; 0; 0];
            r = testCase.runHarness(x0, testCase.commands(swingUp=true), 0.5);
            testCase.verifyEqual(unique(r.mode), ControlMode.SafeStop);
            testCase.verifyFalse(any(r.gateOpen));
            testCase.verifyEqual(max(abs(r.u)), 0);
        end

        function runsAtSampleTimeAndEstimatesAngles(testCase)
            r = testCase.runHarness([0; deg2rad(5); 0; 0], testCase.commands(), 0.3);
            testCase.verifyEqual(median(diff(r.t)), testCase.P.Ts, AbsTol=1e-12);
            trueAngles = interp1(r.tPlant, r.xPlant(:, 1:2), r.t);
            testCase.verifyEqual(r.xHat(:, 1:2), trueAngles, AbsTol=1e-6);
        end
    end

    methods
        function c = commands(~, opts)
            arguments
                ~
                opts.enable (1,1) logical = true
                opts.swingUp (1,1) logical = false
            end
            c = struct(enable=opts.enable, swingUp=opts.swingUp, law=ControlLaw.Lqr, theta0Ref=0);
        end

        function r = runHarness(testCase, x0, commands, T)
            % One harness run: x0 is set in the plant, commands in the harness.
            h = testCase.Harness;
            in = Simulink.SimulationInput(h);
            in = setVariable(in, "x0", x0, Workspace="FurutaPlantAnalytic");
            in = setVariable(in, "commands", commands, Workspace=h);
            % a balance law that does nothing, so the pendulum falls and every
            % mode is reached whatever the designed gains (tLqr tests the LQR)
            in = setVariable(in, "G", struct(K=[0 0 0 0], uc=0, uSmooth=0.2), Workspace="LqrController");
            % ideal sensors and driver: these tests are about the controller (FP-46 tests the effects)
            in = setVariable(in, "effects", struct(quantisation=false, driver=false, theta1Offset=0), Workspace=h);
            in = setModelParameter(in, StopTime=string(T));
            out = sim(in);
            port = @(name) str2double(get_param(h + "/" + name, "Port"));
            status = out.yout{port("status")}.Values;
            r.t = status.mode.Time;
            r.mode = squeeze(status.mode.Data);
            r.gateOpen = squeeze(status.gateOpen.Data);
            xHat = squeeze(status.xHat.Data);
            if size(xHat, 1) == 4 && size(xHat, 2) ~= 4
                xHat = xHat.';
            end
            r.xHat = xHat;
            u = out.yout{port("u")}.Values;
            r.u = u.Data(:);
            x = out.yout{port("x")}.Values;
            r.tPlant = x.Time;
            r.xPlant = squeeze(x.Data);
        end
    end
end
