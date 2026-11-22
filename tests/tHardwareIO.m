classdef tHardwareIO < matlab.unittest.TestCase
    %tHardwareIO Counts to radians and volts to PWM of the hardware harness (FP-71).
    %   The conversions between the rig's IO and the controller: if one of
    %   them is wrong (a sign, the pendulum zero, the wrap, the direction pin,
    %   the driver map), the real rig is driven the wrong way. Checked here,
    %   before any hardware run.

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
        function pendulumSignFollowsTheMechanics(testCase)
            % The FP-71 run, recorded with encoderSignPendulum = +1, has the
            % hanging pendulum accelerating against the model's sign when
            % the arm is turned (FP-74): the sign in params must be the
            % opposite of the one it was recorded with
            run = load(fullfile(currentProject().RootFolder, "data", ...
                "2026-11-20_lqr_motoroff_run1.mat")).run;
            recordedSign = 1;
            coupling = armPendulumCoupling(run, testCase.P);
            testCase.verifyLessThan(coupling.correlation, -0.5);
            expectedSign = recordedSign*(2*coupling.signsAgree - 1);
            testCase.verifyEqual(testCase.P.encoderSignPendulum, expectedSign);
        end

        function hangingReadsPi(testCase)
            [theta0, theta1] = countsToAngles(0, 2882, 2882, testCase.P);
            testCase.verifyEqual(theta0, 0);
            testCase.verifyEqual(theta1, pi, AbsTol=1e-12);
        end

        function uprightReadsZeroAndWraps(testCase)
            P = testCase.P;
            half = P.countsPendulum/2;
            hanging = 15000;    % near the end of the range: the turn crosses 0 counts
            upright = mod(hanging + half, P.countsPendulum);
            [~, theta1] = countsToAngles(0, upright, hanging, P);
            testCase.verifyEqual(theta1, 0, AbsTol=1e-12);
            % one count either side of upright: small, opposite signs, no jump to 2*pi
            [~, a] = countsToAngles(0, mod(upright + 1, P.countsPendulum), hanging, P);
            [~, b] = countsToAngles(0, mod(upright - 1, P.countsPendulum), hanging, P);
            step = 2*pi/P.countsPendulum;
            testCase.verifyEqual(abs([a b]), [step step], AbsTol=1e-12);
            testCase.verifyEqual(sign(a), -sign(b));
            % every reading lands in (-pi, pi]
            [~, every] = countsToAngles(0, 0:P.countsPendulum - 1, hanging, P);
            testCase.verifyTrue(all(every > -pi & every <= pi + 1e-12));
        end

        function armSignFollowsTheEncoder(testCase)
            P = testCase.P;
            theta0 = countsToAngles(P.countsArm/4, 0, 0, P);
            testCase.verifyEqual(theta0, P.encoderSignArm*pi/2, AbsTol=1e-12);
        end

        function pwmInvertsTheDriverMap(testCase)
            % the duty voltsToPwm sends gives the asked voltage through the measured map
            % (within one duty step, Vmax/255 = 0.05 V)
            P = testCase.P;
            for u = [0.5 2 6 -3]
                pwm = voltsToPwm(u, 1, P);
                delivered = P.driverGain*double(pwm)/255*P.Vmax + P.driverOffset;
                testCase.verifyEqual(delivered, abs(u), sprintf("u = %g", u), AbsTol=P.Vmax/255);
            end
        end

        function directionPinFollowsTheSign(testCase)
            P = testCase.P;
            [~, ccw] = voltsToPwm(2, 1, P);
            [~, cw] = voltsToPwm(-2, 1, P);
            testCase.verifyEqual(double(ccw), P.dirPositive);
            testCase.verifyEqual(double(cw), 1 - P.dirPositive);
        end

        function motorEnableZeroForcesZero(testCase)
            P = testCase.P;
            for u = [-10 -1 0 1 10]
                testCase.verifyEqual(voltsToPwm(u, 0, P), uint8(0));
            end
            testCase.verifyEqual(voltsToPwm(0, 1, P), uint8(0));
            testCase.verifyEqual(voltsToPwm(100, 1, P), uint8(255));
        end
    end
end
