classdef tRealisticHarness < matlab.unittest.TestCase
    %tRealisticHarness Sensor and driver effects of the simulation harness (FP-46).
    %   Unit tests of encoderAngles and driverVoltage, and runs of
    %   runScenario on models/FurutaSimHarness.slx with both plants.

    properties
        P
    end

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture( ...
                matlab.unittest.fixtures.ProjectFixture(projectRoot));
            testCase.P = furutaParams();
        end
    end

    methods (Test)
        function encodersGiveWholeCounts(testCase)
            P = testCase.P;
            angles = linspace(-3, 3, 101);
            [theta0, theta1] = encoderAngles(angles, angles, P, true);
            testCase.verifyEqual(theta0/(2*pi/P.countsArm), round(theta0/(2*pi/P.countsArm)), AbsTol=1e-9);
            testCase.verifyEqual(theta1/(2*pi/P.countsPendulum), round(theta1/(2*pi/P.countsPendulum)), AbsTol=1e-9);
            % within half a count of the true angle, and no bias from round-off at zero
            testCase.verifyLessThanOrEqual(abs(theta0 - angles), pi/P.countsArm + 1e-12);
            testCase.verifyEqual(encoderAngles(-1e-23, -1e-23, P, true), 0);
        end

        function idealEncodersPassThrough(testCase)
            [theta0, theta1] = encoderAngles(0.1234, -2.5, testCase.P, false);
            testCase.verifyEqual([theta0, theta1], [0.1234, -2.5]);
        end

        function driverClipsToSupplyAndLosesOffset(testCase)
            P = testCase.P;
            testCase.verifyEqual(driverVoltage(100, P, true), P.Vmax + P.driverOffset, AbsTol=1e-12);
            testCase.verifyEqual(driverVoltage(-100, P, true), -(P.Vmax + P.driverOffset), AbsTol=1e-12);
            testCase.verifyEqual(driverVoltage(3, P, true), 3 + P.driverOffset, AbsTol=1e-12);
            testCase.verifyEqual(driverVoltage(0.5*abs(P.driverOffset), P, true), 0);
            testCase.verifyEqual(driverVoltage(20, P, false), 20);
        end

        function hangingStaysIdleOnBothPlants(testCase)
            for plant = ["analytic", "simscape"]
                out = runScenario("hanging", Plant=plant, StopTime=0.5);
                testCase.verifyEqual(unique(out.mode), ControlMode.Idle, plant);
                testCase.verifyEqual(max(abs(out.u)), 0, plant);
            end
        end

        function controllerSeesQuantisedAngles(testCase)
            P = testCase.P;
            out = runScenario("disturbance", StopTime=0.3);
            step1 = 2*pi/P.countsPendulum;
            counts = mod(out.xHat(:, 2), 2*pi)/step1;
            testCase.verifyEqual(counts, round(counts), AbsTol=1e-6);
            ideal = runScenario("disturbance", StopTime=0.3, Quantisation=false);
            trueTheta1 = interp1(ideal.tPlant, ideal.x(:, 2), ideal.t);
            testCase.verifyEqual(ideal.xHat(:, 2), trueTheta1, AbsTol=1e-9);
        end

        function settingsAreReported(testCase)
            out = runScenario("swingUp", StopTime=0.2, Law=ControlLaw.Pid, Driver=false);
            testCase.verifyEqual(out.settings.law, ControlLaw.Pid);
            testCase.verifyFalse(out.settings.driver);
            testCase.verifyEqual(unique(out.mode), ControlMode.SwingUp);
        end
    end
end
