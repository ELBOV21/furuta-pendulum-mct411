classdef tBacklash < matlab.unittest.TestCase
    %tBacklash The gearbox play between motor and arm in the analytic plant (FP-62).
    %   On the rig the arm encoder reads the motor side of a gearbox with
    %   about 2 deg of play, and the LQR that balances the rigid model shook
    %   at 5 to 6 Hz and let the arm ratchet away (FP-74). The backlash model
    %   must reduce to the rigid one without play, let the motor move inside
    %   the play without the arm, and reproduce the shake.

    properties
        P
        opts
    end

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture( ...
                matlab.unittest.fixtures.ProjectFixture(projectRoot));
            testCase.P = furutaParams();
            testCase.opts = odeset(RelTol=1e-6, AbsTol=1e-8, MaxStep=1e-3);
        end
    end

    methods (Test)
        function withoutPlayItIsTheRigidPlant(testCase)
            P = testCase.P;
            P.backlash = 0;
            x0 = [0; pi - 0.3; 0; 0];
            u = @(t) 3*(t < 0.5) - 3*(t >= 0.5 & t < 1);
            [~, rigid] = ode23t(@(t, x) furutaDynamics(x, u(t), P), [0 1.5], x0, testCase.opts);
            [~, split] = ode23t(@(t, x) furutaBacklashDynamics(x, u(t), P), [0 1.5], [x0; x0(1); x0(3)], testCase.opts);
            testCase.verifyEqual(split(end, 1:2), rigid(end, 1:2), AbsTol=deg2rad(0.1));
            testCase.verifyEqual(split(end, 5), split(end, 1), AbsTol=deg2rad(0.01));
        end

        function motorInsideThePlayLeavesTheArm(testCase)
            P = testCase.P;
            x = [0; pi; 0; 0; 0.25*P.backlash; 0.5];        % motor turning, inside the play
            dx = furutaBacklashDynamics(x, 0, P);
            testCase.verifyEqual(dx(3), 0, AbsTol=1e-12);   % nothing pushes the arm
        end

        function teethPushButNeverPull(testCase)
            P = testCase.P;
            % motor just past the play and moving back away from the arm fast
            x = [0; pi; 0; 0; 0.5*P.backlash + 1e-5; -5];
            dx = furutaBacklashDynamics(x, 0, P);
            testCase.verifyGreaterThanOrEqual(dx(3), -1e-9);
        end

        function playMakesTheRigFailureAppear(testCase)
            % The FP-74 rig run: 4 V clamp, a release with the arm moving. The
            % rigid plant settles; with the play the LQR shakes and drives
            % the voltage against the clamp, as on the rig
            P = testCase.P;
            P.uLimit = 4;
            x0 = [deg2rad(-5); deg2rad(-2.5); -1.7; 1.7];
            rigid = runScenario("disturbance", x0=x0, ControllerP=P, StopTime=3);
            play = runScenario("disturbance", x0=x0, ControllerP=P, Backlash=true, StopTime=3);
            late = @(out) rad2deg(rms(out.x(out.tPlant > 1, 2)));
            pinned = @(out) mean(abs(out.u(out.t > 1)) >= 0.98*P.uLimit);
            testCase.verifyLessThan(late(rigid), 0.3);
            testCase.verifyGreaterThan(late(play), 0.6);
            testCase.verifyLessThan(pinned(rigid), 0.05);
            testCase.verifyGreaterThan(pinned(play), 0.3);
        end
    end
end
