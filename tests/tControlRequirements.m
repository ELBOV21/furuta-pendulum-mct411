classdef tControlRequirements < matlab.unittest.TestCase
    %tControlRequirements The requirements are consistent with the rig and the plant.
    %   Catches a requirement that the hardware cannot meet by construction,
    %   for example a sample time too slow for the falling pendulum or an arm
    %   excursion beyond the software limit.

    properties
        P
        R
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
        function sampleTimeResolvesFallingMode(testCase)
            % At least 10 samples per e-folding time of the unstable pole
            unstablePole = max(real(eig(furutaLinearModel(testCase.P, "upright"))));
            testCase.verifyGreaterThanOrEqual(1/(unstablePole*testCase.P.Ts), 10);
        end

        function voltageWithinSupply(testCase)
            testCase.verifyLessThan(testCase.R.maxVoltage, testCase.P.Vmax);
        end

        function armExcursionInsideSoftLimit(testCase)
            testCase.verifyLessThan(testCase.R.maxTheta0, testCase.P.theta0Limit);
        end

        function balancingVoltageInsideGate(testCase)
            % The safety gate must never clip a voltage the requirements allow
            testCase.verifyLessThan(testCase.R.maxVoltage, testCase.P.uLimit);
            testCase.verifyLessThan(testCase.P.uLimit, testCase.P.Vmax);
        end

        function disturbanceInsideCaptureRegion(testCase)
            R = testCase.R;
            testCase.verifyLessThan(R.disturbanceTheta1, R.maxTheta1);
            testCase.verifyLessThan(R.maxTheta1, R.captureTheta1);
        end

        function steadyStateAboveSensorResolution(testCase)
            pendulumCount = 2*pi/testCase.P.countsPendulum;
            testCase.verifyGreaterThan(testCase.R.theta1Rms, 5*pendulumCount);
        end
    end
end
