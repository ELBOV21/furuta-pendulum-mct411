classdef tSupervisor < matlab.unittest.TestCase
    %tSupervisor Every transition of the supervisor chart, one test each (FP-67).
    %   The chart FurutaController/Supervisor/ModeLogic (built by
    %   models/supervisor/buildSupervisorChart.m) is copied into a small
    %   model that feeds it scripted inputs, one row per controller step:
    %   the estimated state xHat and the commands enable and swingUp. Each
    %   test is a list of segments {steps, xHat, enable, swingUp, mode}: the
    %   chart must switch to the segment's mode on its first step and hold it
    %   for the whole segment. The thresholds come from controlRequirements
    %   and furutaParams, so the tests follow the numbers there.
    %
    %   The table of transitions and the test that covers each one is in
    %   docs/supervisor.md. The closed-loop sequence through every mode, on
    %   the plant with pushes, is fullSequenceWithPushes.

    properties
        P
        R
        Waiting     % whether Waiting was active, per step of the last run
    end

    properties (Constant)
        Chart = "SupervisorUnderTest"
    end

    properties (TestParameter)
        % how each Enabled mode is reached: segments ending in that mode
        enabledMode = struct( ...
            Waiting="Waiting", SwingUp="SwingUp", Stabilize="Stabilize", Recover="Recover")
        % one capture condition broken at a time, just past its threshold
        outsideCapture = struct( ...
            pendulumAngle="pendulumAngle", pendulumFastAway="pendulumFastAway", ...
            pendulumTooFastToward="pendulumTooFastToward", armFar="armFar", armFast="armFast")
        law = struct(Lqr=ControlLaw.Lqr, PolePlacement=ControlLaw.PolePlacement, Pid=ControlLaw.Pid)
    end

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.ProjectFixture(projectRoot));
            testCase.P = furutaParams();
            testCase.R = controlRequirements();
        end

        function buildChartModel(testCase)
            % The real chart, alone, with root inports for its three inputs.
            mdl = testCase.Chart;
            if bdIsLoaded(mdl)
                close_system(mdl, 0);
            end
            load_system("FurutaController");
            new_system(mdl);
            testCase.addTeardown(@() close_system(mdl, 0));
            add_block("FurutaController/Supervisor/ModeLogic", mdl + "/ModeLogic", Position=[200 40 340 160]);
            Ts = string(testCase.P.Ts);
            add_block("simulink/Sources/In1", mdl + "/xHat", Position=[40 53 70 67], ...
                PortDimensions="4", SampleTime=Ts, OutDataTypeStr="double");
            add_block("simulink/Sources/In1", mdl + "/enable", Position=[40 93 70 107], ...
                SampleTime=Ts, OutDataTypeStr="boolean");
            add_block("simulink/Sources/In1", mdl + "/swingUp", Position=[40 133 70 147], ...
                SampleTime=Ts, OutDataTypeStr="boolean");
            add_line(mdl, "xHat/1", "ModeLogic/1");
            add_line(mdl, "enable/1", "ModeLogic/2");
            add_line(mdl, "swingUp/1", "ModeLogic/3");
            % Waiting and Idle both output ControlMode.Idle: in this copy only, the chart
            % also outputs whether Waiting is active, to tell them apart
            chart = find(sfroot, "-isa", "Stateflow.Chart", Path=char(mdl + "/ModeLogic"));
            waiting = chart.find("-isa", "Stateflow.State", "Name", "Waiting");
            waiting.HasOutputData = true;
            add_block("simulink/Sinks/Out1", mdl + "/mode", Position=[400 73 430 87]);
            add_block("simulink/Sinks/Out1", mdl + "/waiting", Position=[400 113 430 127]);
            add_line(mdl, "ModeLogic/1", "mode/1");
            add_line(mdl, "ModeLogic/2", "waiting/1");
            ws = get_param(mdl, "ModelWorkspace");
            ws.assignin("P", testCase.P);
            ws.assignin("R", testCase.R);
            set_param(mdl, SolverType="Fixed-step", Solver="FixedStepDiscrete", FixedStep=Ts, ...
                SaveOutput="on", OutputSaveName="yout", SaveFormat="Dataset", ...
                LoadExternalInput="on", SaveTime="off", SaveState="off");
        end
    end

    %% Top level: Idle, Enabled, SafeStop, and the first step
    methods (Test)
        function firstStepEnabledPastArmLimitIsSafeStop(testCase)
            % S1: start, enabled, arm past its soft limit
            testCase.verifySegments({5, testCase.pastLimit(), true, true, ControlMode.SafeStop});
        end

        function firstStepDisabledIsIdle(testCase)
            % S3: start disabled; even past the arm limit or near upright, nothing runs
            testCase.verifySegments({5, testCase.pastLimit(), false, true, ControlMode.Idle});
            testCase.verifySegments({5, testCase.upright(), false, false, ControlMode.Idle});
        end

        function idleToSafeStopWhenEnabledPastArmLimit(testCase)
            % S4
            testCase.verifySegments({
                5, testCase.pastLimit(), false, false, ControlMode.Idle
                5, testCase.pastLimit(), true, false, ControlMode.SafeStop});
        end

        function idleToEnabledOnEnable(testCase)
            % S5 (then the entry decision E3: hanging, no swing-up, so Waiting)
            testCase.verifySegments({
                5, testCase.hanging(), false, false, ControlMode.Idle
                5, testCase.hanging(), true, false, ControlMode.Idle});
            testCase.verifyEqual(testCase.lastActive(), "Waiting");
        end

        function disablingLeavesEveryEnabledModeForIdle(testCase, enabledMode)
            % S6: the outer transition of Enabled, from each mode inside it
            segments = [testCase.reach(enabledMode); {5, testCase.hanging(), false, true, ControlMode.Idle}];
            testCase.verifySegments(segments);
            testCase.verifyEqual(testCase.lastActive(), "Idle");
        end

        function armLimitLeavesEveryEnabledModeForSafeStop(testCase, enabledMode)
            % S7: the other outer transition, from each mode inside Enabled
            segments = [testCase.reach(enabledMode); {5, testCase.pastLimit(), true, true, ControlMode.SafeStop}];
            testCase.verifySegments(segments);
        end

        function safeStopLatchesUntilDisabled(testCase)
            % S8: back inside the limit and still enabled, it stays stopped; only disabling leaves
            testCase.verifySegments({
                5, testCase.pastLimit(), true, true, ControlMode.SafeStop
                20, testCase.hanging(), true, true, ControlMode.SafeStop
                20, testCase.upright(), true, true, ControlMode.SafeStop
                5, testCase.hanging(), false, true, ControlMode.Idle
                5, testCase.hanging(), true, true, ControlMode.SwingUp});
        end
    end

    %% Entering Enabled: the decision junction
    methods (Test)
        function entryInCaptureIsStabilize(testCase)
            % E1: a run that starts enabled near upright balances from the first step
            testCase.verifySegments({5, testCase.upright(), true, false, ControlMode.Stabilize});
        end

        function entryWithSwingUpIsSwingUp(testCase)
            % E2
            testCase.verifySegments({5, testCase.hanging(), true, true, ControlMode.SwingUp});
        end

        function entryOtherwiseIsWaiting(testCase)
            % E3: enabled, hanging, swing-up not allowed: the motor stays off
            testCase.verifySegments({5, testCase.hanging(), true, false, ControlMode.Idle});
            testCase.verifyEqual(testCase.lastActive(), "Waiting");
        end

        function entryCaptureWinsOverSwingUp(testCase)
            % E1 before E2: near upright, balance even if the swing-up is allowed
            testCase.verifySegments({5, testCase.upright(), true, true, ControlMode.Stabilize});
        end
    end

    %% Inside Enabled
    methods (Test)
        function waitingToStabilizeOnCapture(testCase)
            % T1: the pendulum is brought up by hand while waiting
            testCase.verifySegments({
                5, testCase.hanging(), true, false, ControlMode.Idle
                5, testCase.upright(), true, false, ControlMode.Stabilize});
        end

        function waitingToSwingUpWhenAllowed(testCase)
            % T2
            testCase.verifySegments({
                5, testCase.hanging(), true, false, ControlMode.Idle
                5, testCase.hanging(), true, true, ControlMode.SwingUp});
        end

        function swingUpToRecoverWhenHeadingPastLimit(testCase)
            % T3
            testCase.verifySegments({
                5, testCase.hanging(), true, true, ControlMode.SwingUp
                5, testCase.runaway(pi), true, true, ControlMode.Recover});
        end

        function swingUpToStabilizeOnCapture(testCase)
            % T4: the hand-over
            testCase.verifySegments({
                5, testCase.hanging(), true, true, ControlMode.SwingUp
                5, testCase.upright(), true, true, ControlMode.Stabilize});
        end

        function swingUpToWaitingWhenSwingUpOff(testCase)
            % T5
            testCase.verifySegments({
                5, testCase.hanging(), true, true, ControlMode.SwingUp
                5, testCase.hanging(), true, false, ControlMode.Idle});
            testCase.verifyEqual(testCase.lastActive(), "Waiting");
        end

        function stabilizeToRecoverWhenHeadingPastLimit(testCase)
            % T6: balancing, but the arm runs out: recover whatever the pendulum does
            testCase.verifySegments({
                5, testCase.upright(), true, true, ControlMode.Stabilize
                5, testCase.runaway(deg2rad(5)), true, true, ControlMode.Recover});
        end

        function stabilizeFallsToSwingUp(testCase)
            % T7: fallen, swing-up allowed: try again by itself
            testCase.verifySegments({
                5, testCase.upright(), true, true, ControlMode.Stabilize
                5, testCase.fallenState(), true, true, ControlMode.SwingUp});
        end

        function stabilizeFallsToWaiting(testCase)
            % T8: fallen, swing-up not allowed: motor off
            testCase.verifySegments({
                5, testCase.upright(), true, false, ControlMode.Stabilize
                5, testCase.fallenState(), true, false, ControlMode.Idle});
            testCase.verifyEqual(testCase.lastActive(), "Waiting");
        end

        function recoverToSwingUpWhenCentred(testCase)
            % T9: back in the middle and still: the swing-up tries again
            testCase.verifySegments([testCase.reach("Recover")
                {5, testCase.hanging(), true, true, ControlMode.SwingUp}]);
        end

        function recoverToWaitingWhenCentred(testCase)
            % T10
            testCase.verifySegments([testCase.reach("Recover")
                {5, testCase.hanging(), true, false, ControlMode.Idle}]);
            testCase.verifyEqual(testCase.lastActive(), "Waiting");
        end
    end

    %% The guards at their edges, and the priorities
    methods (Test)
        function captureNeedsEveryCondition(testCase, outsideCapture)
            % One capture condition just broken: no hand-over; all met: hand-over
            R = testCase.R;
            x = [0; deg2rad(5); 0; 0];          % inside: moving neither way
            switch outsideCapture
                case "pendulumAngle",         x(2) = R.captureTheta1 + 0.01;
                case "pendulumFastAway",      x(4) = R.captureDtheta1 + 0.1;          % theta1 > 0, rising
                case "pendulumTooFastToward", x(4) = -(R.captureDtheta1Toward + 0.1);
                case "armFar",                x(1) = R.captureTheta0 + 0.01;
                case "armFast",               x(3) = R.captureDtheta0 + 0.1;
            end
            testCase.verifySegments({
                5, testCase.hanging(), true, true, ControlMode.SwingUp
                5, x, true, true, ControlMode.SwingUp});
        end

        function captureAcceptsAFasterPendulumMovingTowardUpright(testCase)
            % between captureDtheta1 and captureDtheta1Toward, only toward upright is caught
            R = testCase.R;
            speed = (R.captureDtheta1 + R.captureDtheta1Toward)/2;
            testCase.verifySegments({
                5, testCase.hanging(), true, true, ControlMode.SwingUp
                5, [0; deg2rad(5); 0; speed], true, true, ControlMode.SwingUp
                5, [0; deg2rad(5); 0; -speed], true, true, ControlMode.Stabilize});
        end

        function recoverLooksAtWhereTheArmWouldStop(testCase)
            % Same arm angle (inside recoverTheta0): slow outward or fast inward is fine,
            % fast outward, which would stop past recoverTheta0, recovers
            R = testCase.R;
            theta0 = R.recoverTheta0 - deg2rad(30);
            v = sqrt(2*R.recoverBrake*(R.recoverTheta0 - theta0));    % stops exactly at recoverTheta0
            testCase.verifySegments({
                5, testCase.hanging(), true, true, ControlMode.SwingUp
                5, [theta0; pi; 0.9*v; 0], true, true, ControlMode.SwingUp
                5, [theta0; pi; -1.5*v; 0], true, true, ControlMode.SwingUp
                5, [theta0; pi; 1.1*v; 0], true, true, ControlMode.Recover});
        end

        function recoverHoldsUntilTheArmIsCentredAndStill(testCase)
            R = testCase.R;
            testCase.verifySegments([testCase.reach("Recover")
                {10, [0; pi; 2*R.recoverDoneDtheta0; 0], true, true, ControlMode.Recover        % centred, moving
                 10, [2*R.recoverDoneTheta0; pi; 0; 0], true, true, ControlMode.Recover        % still, off centre
                 5, [0.9*R.recoverDoneTheta0; pi; 0.9*R.recoverDoneDtheta0; 0], true, true, ControlMode.SwingUp}]);
        end

        function stabilizeHoldsUntilTheFallAngle(testCase)
            % Hysteresis (FP-74): once balancing, out of the capture region is not a fall
            R = testCase.R;
            testCase.verifySegments({
                5, testCase.upright(), true, true, ControlMode.Stabilize
                10, [0; R.captureTheta1 + deg2rad(2); 0; 3*R.captureDtheta1Toward], true, true, ControlMode.Stabilize
                10, [0; R.fallTheta1 - 0.01; 0; 0], true, true, ControlMode.Stabilize
                5, [0; R.fallTheta1 + 0.01; 0; 0], true, true, ControlMode.SwingUp});
        end

        function armLimitWinsOverRecover(testCase)
            % past the soft limit and heading out: SafeStop (outer), not Recover (inner)
            x = testCase.pastLimit();
            x(3) = 5;
            testCase.verifySegments({
                5, testCase.upright(), true, true, ControlMode.Stabilize
                5, x, true, true, ControlMode.SafeStop});
        end

        function disablingWinsOverCapture(testCase)
            testCase.verifySegments({
                5, testCase.hanging(), true, true, ControlMode.SwingUp
                5, testCase.upright(), false, true, ControlMode.Idle});
        end
    end

    %% Noise at the boundaries: one switch, no chatter
    methods (Test)
        function noiseAtTheCaptureEdgeSwitchesOnce(testCase)
            % The pendulum creeps up to the capture angle and stays just around it, its
            % reading noisy by +-2 deg and +-0.5 rad/s: one hand-over, no chatter back
            R = testCase.R;
            rng(67);
            n = 400;
            theta1 = linspace(R.captureTheta1 + deg2rad(8), R.captureTheta1 - deg2rad(1), n)' + deg2rad(2)*(2*rand(n, 1) - 1);
            x = [zeros(n, 1), theta1, zeros(n, 1), 0.5*(2*rand(n, 1) - 1)];
            mode = testCase.runChart([repmat(testCase.hanging()', 5, 1); x], true(n + 5, 1), true(n + 5, 1));
            testCase.verifyEqual(testCase.switches(mode), 1);
            testCase.verifyEqual(mode(end), ControlMode.Stabilize);
        end

        function noiseAtTheFallEdgeSwitchesOnce(testCase)
            R = testCase.R;
            rng(68);
            n = 400;
            theta1 = linspace(R.fallTheta1 - deg2rad(5), R.fallTheta1 + deg2rad(5), n)' + deg2rad(2)*(2*rand(n, 1) - 1);
            x = [zeros(n, 1), theta1, zeros(n, 1), 0.5*(2*rand(n, 1) - 1)];
            mode = testCase.runChart([repmat(testCase.upright()', 5, 1); x], true(n + 5, 1), true(n + 5, 1));
            testCase.verifyEqual(testCase.switches(mode), 1);
            testCase.verifyEqual(mode(end), ControlMode.SwingUp);
        end

        function noiseAtTheRecoverEdgeSwitchesOnce(testCase)
            % The arm's speed estimate hovers around the speed that triggers Recover
            R = testCase.R;
            rng(69);
            n = 400;
            theta0 = R.recoverTheta0 - deg2rad(30);
            v = sqrt(2*R.recoverBrake*(R.recoverTheta0 - theta0));
            x = [theta0*ones(n, 1), pi*ones(n, 1), v*(1 + 0.1*(2*rand(n, 1) - 1)), zeros(n, 1)];
            mode = testCase.runChart([repmat(testCase.hanging()', 5, 1); x], true(n + 5, 1), true(n + 5, 1));
            testCase.verifyEqual(testCase.switches(mode), 1);
            testCase.verifyEqual(mode(end), ControlMode.Recover);
        end
    end

    %% Closed loop: every mode on the plant, in order
    methods (Test)
        function fullSequenceWithPushes(testCase, law)
            % Start hanging with the swing-up allowed, then three pushes on the analytic plant:
            %   5 s   pendulum 0.02 N*m for 50 ms: it falls, the swing-up starts again, catches
            %   12 s  arm 4 N*m for 60 ms (about 4 times the motor's stall torque): Recover
            %         brakes it short of the soft limit (93-139 deg over the laws, designed
            %         and rig gains) and hands back to the swing-up
            %   16 s  arm 6 N*m for 0.1 s: past the soft limit, SafeStop, motor off to the end
            % Each event is checked in its own time window. A catch after Recover is not
            % required: the swing-up can settle into a cycle near upright that the catch
            % rule rightly refuses (see docs/supervisor.md).
            P = testCase.P;
            out = runScenario("swingUp", Law=law, StopTime=18, ...
                Push=[5 0.05 0 0.02; 12 0.06 4 0; 16 0.1 6 0]);
            t = out.t;
            mode = out.mode;
            within = @(t0, t1, m) any(mode(t >= t0 & t < t1) == m);
            first = @(t0, m) t(find(t >= t0 & mode == m, 1));

            testCase.verifyEqual(mode(1), ControlMode.SwingUp, "start");
            testCase.verifyTrue(within(0, 5, ControlMode.Stabilize), "no catch after the start");
            testCase.verifyEqual(mode(find(t < 5, 1, "last")), ControlMode.Stabilize, "not balancing at the pendulum push");
            fell = first(5, ControlMode.SwingUp);
            testCase.assertNotEmpty(fell, "the pendulum push did not make it fall");
            testCase.verifyLessThan(fell, 5.5, "fall not seen within 0.5 s of the push");
            testCase.verifyTrue(within(fell, 12, ControlMode.Stabilize), "no catch after the fall");

            recovering = first(12, ControlMode.Recover);
            testCase.assertNotEmpty(recovering, "the arm push did not start Recover");
            testCase.verifyLessThan(recovering, 12.3);
            testCase.verifyTrue(within(recovering, 16, ControlMode.SwingUp), "Recover did not hand back to the swing-up");
            testCase.verifyFalse(within(0, 16, ControlMode.SafeStop), "SafeStop before the fault push");
            testCase.verifyLessThan(max(abs(out.x(out.tPlant < 16, 1))), P.theta0Limit, ...
                "Recover did not keep the arm inside the soft limit");

            stopped = first(16, ControlMode.SafeStop);
            testCase.assertNotEmpty(stopped, "the fault push did not end in SafeStop");
            testCase.verifyTrue(all(mode(t >= stopped) == ControlMode.SafeStop), "SafeStop did not latch");
            testCase.verifyEqual(max(abs(out.u(t >= stopped))), 0, "voltage after SafeStop");
        end
    end

    %% States and the chart runner
    methods
        function x = hanging(~)
            x = [0; pi; 0; 0];
        end

        function x = upright(~)
            x = [0; deg2rad(2); 0; 0];
        end

        function x = pastLimit(testCase)
            x = [testCase.P.theta0Limit + 0.05; pi; 0; 0];
        end

        function x = fallenState(testCase)
            x = [0; testCase.R.fallTheta1 + 0.05; 0; 0];
        end

        function x = runaway(testCase, theta1)
            % arm at 60 deg, moving out fast enough to stop past recoverTheta0
            R = testCase.R;
            theta0 = deg2rad(60);
            v = 1.2*sqrt(2*R.recoverBrake*(R.recoverTheta0 - theta0));
            x = [theta0; theta1; v; 0];
        end

        function segments = reach(testCase, mode)
            % segments that end in the given mode inside Enabled
            switch mode
                case "Waiting"
                    segments = {5, testCase.hanging(), true, false, ControlMode.Idle};
                case "SwingUp"
                    segments = {5, testCase.hanging(), true, true, ControlMode.SwingUp};
                case "Stabilize"
                    segments = {5, testCase.upright(), true, true, ControlMode.Stabilize};
                case "Recover"
                    segments = {5, testCase.hanging(), true, true, ControlMode.SwingUp
                        5, testCase.runaway(pi), true, true, ControlMode.Recover};
            end
        end

        function verifySegments(testCase, segments)
            % Run the segments one after another; each must be in its mode from its first step.
            n = [segments{:, 1}];
            last = cumsum(n);
            first = last - n + 1;
            x = zeros(last(end), 4);
            enable = false(last(end), 1);
            swingUp = false(last(end), 1);
            for k = 1:size(segments, 1)
                rows = first(k):last(k);
                x(rows, :) = repmat(segments{k, 2}(:)', n(k), 1);
                enable(rows) = segments{k, 3};
                swingUp(rows) = segments{k, 4};
            end
            mode = testCase.runChart(x, enable, swingUp);
            for k = 1:size(segments, 1)
                got = mode(first(k):last(k));
                testCase.verifyTrue(all(got == segments{k, 5}), sprintf( ...
                    "segment %d: expected %s throughout, got %s", k, string(segments{k, 5}), ...
                    strjoin(unique(string(got), "stable"), ", ")));
            end
        end

        function mode = runChart(testCase, x, enable, swingUp)
            % One run of the chart model: row k of the inputs is controller step k.
            mdl = testCase.Chart;
            t = (0:size(x, 1) - 1)'*testCase.P.Ts;
            inputs = Simulink.SimulationData.Dataset;
            inputs = inputs.addElement(timeseries(x, t), "xHat");
            inputs = inputs.addElement(timeseries(enable(:), t), "enable");
            inputs = inputs.addElement(timeseries(swingUp(:), t), "swingUp");
            in = Simulink.SimulationInput(mdl);
            in = in.setExternalInput(inputs);
            in = setModelParameter(in, StopTime=string(t(end)));
            out = sim(in);
            mode = out.yout{1}.Values.Data(:);                       % outport 1: mode
            testCase.Waiting = logical(out.yout{2}.Values.Data(:));   % outport 2: Waiting active
        end

        function name = lastActive(testCase)
            % Where the last run ended: "Waiting" (inside Enabled) or "Idle" (top level),
            % which both output ControlMode.Idle; otherwise the mode's name.
            name = "Idle";
            if testCase.Waiting(end)
                name = "Waiting";
            end
        end
    end

    methods (Static)
        function n = switches(mode)
            n = nnz(diff(double(mode)) ~= 0);
        end
    end
end
