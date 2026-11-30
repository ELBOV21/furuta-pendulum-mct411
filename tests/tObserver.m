classdef tObserver < matlab.unittest.TestCase
    %tObserver The state observer of the balance laws (FP-108).

    properties
        P
        E
    end

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.ProjectFixture(projectRoot));
            testCase.P = furutaParams();
            testCase.E = observerGains();
        end
    end

    methods (Test)
        function offByDefaultAndTheMeasuredEstimatePasses(testCase)
            testCase.verifyEqual(testCase.E.enabled, 0);
            xHat = [0.3; 0.1; -1; 2];
            testCase.verifyEqual(observerStep(xHat, 5, observerState(), testCase.E), xHat);
        end

        function theGainsAreTheDesign(testCase)
            % the file matches the parameters: run analysis/observerDesign.m after changing them
            D = observerDesignGains(struct(uNoise=0.5, accNoise=0.02, armPlay=deg2rad(0.5), n=1));
            for name = ["Ad", "Bd", "C", "L", "n", "enter", "exit"]
                testCase.verifyEqual(testCase.E.(name), D.(name), char(name), AbsTol=1e-6, RelTol=1e-6);
            end
            testCase.verifyLessThan(max(abs(eig(D.Ad - D.L*D.C*D.Ad))), 1);
        end

        function enabledOnlyForTheRigBuild(testCase)
            previous = observerChoice(true);
            set_ = gainSet("design");
            testCase.addTeardown(@() observerChoice(previous));
            testCase.addTeardown(@() gainSet(set_));
            testCase.verifyEqual(observerGains().enabled, 0);
            gainSet("rig");
            testCase.verifyEqual(observerGains().enabled, 1);
            observerChoice(false);
            testCase.verifyEqual(observerGains().enabled, 0);
        end

        function findsTheStateAheadFromTheAngles(testCase)
            % the linear model itself, wrong starting velocities: the estimate is the state
            % E.n steps after the one the angles show, for each number of steps
            for n = 0:3
                E = testCase.E;
                E.enabled = 1;
                E.n = n;
                K = lqrGains().K;
                N = 600;
                x = zeros(4, N + 1);
                x(:, 1) = [0.1; 0.08; 0; 0];
                u = zeros(1, N);
                for k = 1:N
                    u(k) = -K*x(:, k);
                    x(:, k + 1) = E.Ad*x(:, k) + E.Bd*u(k);
                end
                state = observerState();
                for k = n + 1:N
                    late = x(1:2, k - n);              % the angles as read: n steps old
                    uPrevious = 0;
                    if k > 1, uPrevious = u(k - 1); end
                    [xb, state] = observerStep([late; 1; -1], uPrevious, state, E);
                end
                testCase.verifyEqual(xb, x(:, N), sprintf("n = %d", n), AbsTol=2e-3);
            end
        end

        function startsInsideTheBandAndStopsOutside(testCase)
            E = testCase.E;
            E.enabled = 1;
            state = observerState();
            far = [0; deg2rad(35); 0; 1];
            [xb, state] = observerStep(far, 0, state, E);
            testCase.verifyEqual(xb, far);             % between enter and exit: not started yet
            testCase.verifyFalse(state.on);
            [~, state] = observerStep([0; deg2rad(20); 0; 0], 0, state, E);
            testCase.verifyTrue(state.on);
            [~, state] = observerStep(far, 0, state, E);
            testCase.verifyTrue(state.on);             % hysteresis
            out = [0; pi; 0; 3];
            [xb, state] = observerStep(out, 0, state, E);
            testCase.verifyEqual(xb, out);
            testCase.verifyFalse(state.on);
            [~, state] = observerStep([0; NaN; 0; 0], 0, state, E);
            testCase.verifyFalse(state.on);
        end

        function quietsTheChatterOfTheGearPlay(testCase)
            % the rig's gains on 4 deg of play: holds, with under half the voltage
            previous = gainSet("rig");
            testCase.addTeardown(@() gainSet(previous));
            G = lqrGains();
            Pp = testCase.P;
            Pp.backlash = deg2rad(4);
            on = testCase.E;
            on.enabled = 1;
            designs = {testCase.E, on};
            uRms = zeros(1, 2);
            for k = 1:2
                out = runScenario("disturbance", Gains=G, Backlash=true, PlantP=Pp, Observer=designs{k}, ...
                    StopTime=6, x0=[0; deg2rad(2); 0; 0]);
                testCase.verifyTrue(all(out.mode(out.t > 0.5) == ControlMode.Stabilize));
                uRms(k) = rms(out.u(out.t > 3));
            end
            testCase.verifyLessThan(uRms(2), 0.5*uRms(1));
        end

        function statusKeepsTheMeasuredEstimate(testCase)
            % what the trips and logs see (status.xHat) is not the observer's
            on = testCase.E;
            on.enabled = 1;
            out = runScenario("disturbance", Observer=on, StopTime=1);
            step1 = 2*pi/testCase.P.countsPendulum;
            testCase.verifyEqual(out.xHat(:, 2)/step1, round(out.xHat(:, 2)/step1), AbsTol=1e-6);
        end
    end
end
