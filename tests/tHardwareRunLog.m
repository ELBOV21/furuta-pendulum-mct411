classdef tHardwareRunLog < matlab.unittest.TestCase
    %tHardwareRunLog The logging pipeline of the rig: save, then load like a simulation run (FP-73).
    %   saveHardwareRun turns a Monitor & Tune run in the Data Inspector into
    %   a file in data/; loadHardwareRun gives it back with the fields of
    %   runScenario, so checkRequirements and the plots work on rig runs
    %   unchanged. The save tests use made-up Data Inspector runs and a
    %   temporary folder: they need no board and leave data/ alone.

    properties
        folder
    end

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture( ...
                matlab.unittest.fixtures.ProjectFixture(projectRoot));
        end
    end

    methods (TestMethodSetup)
        function temporaryFolder(testCase)
            testCase.folder = testCase.applyFixture( ...
                matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
        end
    end

    methods (Test)
        function loadGivesTheFieldsOfASimulationRun(testCase)
            hardware = loadHardwareRun("2026-11-20_none_swing_run1.mat");
            simulation = runScenario("hanging", StopTime=0.05);
            testCase.verifyEmpty(setdiff(fieldnames(simulation), fieldnames(hardware)));
            testCase.verifyEqual(sort(fieldnames(hardware.settings)), sort(fieldnames(simulation.settings)));
            n = numel(hardware.t);
            testCase.verifySize(hardware.x, [n 4]);
            testCase.verifySize(hardware.xHat, [n 4]);
            testCase.verifySize(hardware.u, [n 1]);
            testCase.verifyClass(hardware.settings.law, "ControlLaw");
            testCase.verifyEqual(hardware.settings.plant, "hardware");
            testCase.verifyEqual(hardware.settings.scenario, "swing");
        end

        function stateIsTheMeasuredAnglesAndEstimatedVelocities(testCase)
            raw = load(fullfile(currentProject().RootFolder, "data", "2026-11-20_none_swing_run1.mat")).run;
            out = loadHardwareRun("2026-11-20_none_swing_run1.mat");
            testCase.verifyEqual(out.x, [raw.theta0, raw.theta1, raw.xHat(:, 3:4)]);
            testCase.verifyEqual(out.hardware.gapUs, raw.gapUs);
        end

        function windowRestartsTheClock(testCase)
            whole = loadHardwareRun("2026-11-20_none_swing_run1.mat");
            part = loadHardwareRun("2026-11-20_none_swing_run1.mat", Window=[30 Inf]);
            first = find(whole.t >= 30, 1);
            testCase.verifyEqual(part.t(1), 0);
            testCase.verifyEqual(numel(part.t), numel(whole.t) - first + 1);
            testCase.verifyEqual(part.x(1, :), whole.x(first, :));
            testCase.verifyEqual(part.settings.x0, whole.x(first, :)');
        end

        function runsFromBeforeTheNewFieldsLoad(testCase)
            out = loadHardwareRun("2026-11-20_lqr_motoroff_run1.mat");
            testCase.verifyTrue(all(isnan(out.hardware.gapUs)));
            testCase.verifyTrue(all(isnan(out.hardware.uMotor)));
            testCase.verifyTrue(all(isnan(out.saturated)));
            testCase.verifyEqual(out.hardware.failedReads, 0);
        end

        function requirementsRunOnARigRun(testCase)
            % A free swing around hanging: the balance requirements on the
            % pendulum must fail, the arm (not moved) must pass
            result = checkRequirements(loadHardwareRun("2026-11-20_none_swing_run1.mat", Window=[30 Inf]));
            testCase.verifyEqual(height(result), 8);
            testCase.verifyEqual(result.value(1), 180, AbsTol=0.5);
            testCase.verifyFalse(result.pass(1));
            testCase.verifyTrue(all(result.pass(contains(result.requirement, "theta0"))));
        end

        function saveSkipsNewerSimulationRuns(testCase)
            hardwareRun(testCase, zeros(100, 1));
            id = Simulink.sdi.createRun("FurutaSimHarness", "vars", named("u:1", zeros(100, 1)));
            testCase.addTeardown(@() Simulink.sdi.deleteRun(id));
            file = saveHardwareRun("unit", Folder=testCase.folder);
            run = load(file).run;
            testCase.verifySubstring(run.source, "tHardwareRunLog");
        end

        function idleRunIsNamedNone(testCase)
            hardwareRun(testCase, zeros(100, 1));
            file = saveHardwareRun("unit", "a note", Folder=testCase.folder);
            [~, name] = fileparts(file);
            testCase.verifyEqual(string(name), string(datetime("today"), "yyyy-MM-dd") + "_none_unit_run1");
            run = load(file).run;
            testCase.verifyEqual(run.note, "a note");
            testCase.verifyClass(run.gitDirty, "logical");
            testCase.verifyEqual(run.params.Ts, furutaParams().Ts);
        end

        function balancingRunIsNamedByItsLaw(testCase)
            mode = [zeros(50, 1); 2*ones(50, 1)];             % Idle, then Stabilize
            hardwareRun(testCase, mode);
            file = saveHardwareRun("unit", Folder=testCase.folder);
            run = load(file).run;
            testCase.verifySubstring(string(file), "_" + lower(string(run.controlLaw)) + "_unit_run1.mat");
            if run.controlLaw == ControlLaw.Lqr
                previous = gainSet("rig");                 % a rig run stores the rig's gains (FP-62)
                rig = lqrGains();
                gainSet(previous);
                testCase.verifyEqual(run.gains, rig);
                testCase.verifyEqual(gainSet(), "design", "saving must leave the design selected");
            end
            testCase.verifyEqual(run.mode, mode);
        end

        function saveThenLoadRoundTrip(testCase)
            hardwareRun(testCase, zeros(100, 1));
            out = loadHardwareRun(saveHardwareRun("unit", Folder=testCase.folder));
            t = (0:99)'*0.005;
            testCase.verifyEqual(out.t, t, AbsTol=1e-12);
            testCase.verifyEqual(out.x(:, 2), pi - t, AbsTol=1e-12);
            testCase.verifyEqual(out.uRequest, 2*t, AbsTol=1e-12);
            testCase.verifyEqual(out.saturated, ones(100, 1));
            testCase.verifyEqual(out.hardware.gapUs, 5000*ones(100, 1));
            testCase.verifyEqual(out.hardware.uMotor, 0.5*t, AbsTol=1e-12);
            testCase.verifyEqual(out.hardware.trip, zeros(100, 1));
            testCase.verifyEqual([out.hardware.failedReads, out.hardware.peakGapUs, out.hardware.overruns], [0, 5100, 3]);
            testCase.verifyEqual(out.settings.scenario, "unit");
        end

        function secondSaveCountsUp(testCase)
            hardwareRun(testCase, zeros(100, 1));
            saveHardwareRun("unit", Folder=testCase.folder);
            file = saveHardwareRun("unit", Folder=testCase.folder);
            testCase.verifySubstring(string(file), "_unit_run2.mat");
        end
    end
end

function hardwareRun(testCase, mode)
% A made-up Data Inspector run with the signal names FurutaHardware logs.
t = (0:99)'*0.005;
signals = {named("sensors.theta0", 0.1*t), named("sensors.theta1", pi - t), ...
    named("status.xHat(1)", t), named("status.xHat(2)", t), named("status.xHat(3)", t), ...
    named("status.xHat(4)", t), named("u", 0*t), named("status.uRequest", 2*t), ...
    named("status.mode", mode), named("status.saturated", 1 + 0*t), named("status.gateOpen", 0*t), ...
    named("gapUs", 5000 + 0*t), named("uMotor", 0.5*t), named("trip", 0*t), named("failedReadsHold:1", 0*t), ...
    named("peakGapUsHold:1", 5100 + 0*t), named("overrunsHold:1", 3 + 0*t)};
id = Simulink.sdi.createRun("tHardwareRunLog", "vars", signals{:});
testCase.addTeardown(@() Simulink.sdi.deleteRun(id));
end

function series = named(name, data)
series = timeseries(data, (0:numel(data) - 1)'*0.005);
series.Name = name;
end
