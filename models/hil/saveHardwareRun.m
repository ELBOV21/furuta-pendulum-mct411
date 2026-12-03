function file = saveHardwareRun(test, note, opts)
%saveHardwareRun Save the latest FurutaHardware run from the Data Inspector into data/.
%   file = saveHardwareRun(test, note) takes the most recent Monitor & Tune
%   run of models/hil/FurutaHardware.slx in the Simulation Data Inspector
%   (simulation runs made since are skipped) and saves it as
%   data/YYYY-MM-DD_<law>_<test>_runN.mat, N counting up. test is a short
%   name such as "rest" or "balance"; note says what was done. Load it back
%   with loadHardwareRun.
%
%   <law> is the balance law set in Commands/Law (lower case, for example
%   "lqr"), or "none" if the controller stayed Idle for the whole run.
%
%   The file holds the struct `run`, on the controller's grid:
%     t, Ts                  time (s) and sample time
%     theta0, theta1         measured angles (rad)
%     xHat                   the controller's estimate [theta0 theta1 dtheta0 dtheta1]
%     u, uRequest            voltage from the controller and the one the law asked for (V)
%     uMotor, trip           voltage that reached the driver (clamped to MaxVoltage, 0 when
%                            tripped) and the trip code (safetyTrip; NaN before FP-74)
%     mode, saturated, gateOpen   supervisor mode (ControlMode values), voltage limit hit, gate
%     gapUs                  measured time since the previous step (us)
%     failedReads, peakGapUs, overruns   health counters at the end of the run
%     missedReads, readRetries, linkOk, linkLatched, motorOn, enableOn   at each step: the missed-read
%                            and repeated-read counts, the link state and the switches the board applied (console runs since FP-74)
%     law, controlLaw        the file-name law ("none" if Idle) and Commands/Law
%     gains, params          the law's gains and furutaParams() when saved
%     note, source, gitCommit, gitDirty, recorded
%   gitDirty is true if the working tree had uncommitted changes: the
%   commit alone then does not say exactly what ran.
%
%   Name-value options:
%     Law     override the law in the file name (for example "none")
%     Gains   override the gains to store
%     Folder  where to save (default the project's data folder)
%     Run     a run recorded by the rig console (RigLink.toRun, FP-80)
%             instead of the Data Inspector: the struct with the signal
%             fields above plus controlLaw and source

arguments
    test (1,1) string {mustBeNonzeroLengthText}
    note (1,1) string = ""
    opts.Law (1,1) string = ""
    opts.Gains struct = struct([])
    opts.Folder (1,1) string = fullfile(currentProject().RootFolder, "data")
    opts.Run struct = struct([])
end

if ~isempty(opts.Run)
    run = opts.Run;
    t = run.t;
else
    run = fromDataInspector();
    t = run.t;
end
run.law = opts.Law;
if run.law == ""
    run.law = string(run.controlLaw);
    if all(run.mode == double(ControlMode.Idle))
        run.law = "none";
    end
end
run.gains = opts.Gains;
if isempty(run.gains)
    previous = gainSet("rig");                 % a rig run ran the rig's values (params/rigGains.m)
    run.gains = lawGains(run.controlLaw);
    gainSet(previous);
end
run.params = furutaParams();
run.note = note;
if ~isfield(run, "gitCommit")              % a console run brings its own (RigLink): no blocking git
    root = currentProject().RootFolder;
    [~, commit] = system("git -C """ + root + """ rev-parse --short HEAD");
    [~, changes] = system("git -C """ + root + """ status --porcelain --untracked-files=no");
    run.gitCommit = strtrim(commit);
    run.gitDirty = strtrim(changes) ~= "";
end
run.recorded = datetime("now");

stem = string(datetime("today"), "yyyy-MM-dd") + "_" + lower(run.law) + "_" + test + "_run";
n = 1;
while isfile(fullfile(opts.Folder, stem + n + ".mat"))
    n = n + 1;
end
file = fullfile(opts.Folder, stem + n + ".mat");
save(file, "run");
fprintf("Saved %s: %.0f s, %g failed reads, %g overruns, longest step %g us%s\n", ...
    file, t(end), run.failedReads, run.overruns, run.peakGapUs, ...
    string(repmat(" (uncommitted changes)", 1, run.gitDirty)));
end

function run = fromDataInspector()
% The latest Monitor & Tune run in the Data Inspector, in the run format.
[signals, source] = latestHardwareRun();
base = signals("sensors.theta0");
t = base.Time;
at = @(name) valueOrNaN(signals, name, t);
last = @(name) lastValue(signals, name);
run.t = t;
run.Ts = median(diff(t));
run.theta0 = double(base.Data(:));
run.theta1 = at("sensors.theta1");
run.xHat = [at("status.xHat(1)"), at("status.xHat(2)"), at("status.xHat(3)"), at("status.xHat(4)")];
run.u = at("u");
run.uRequest = at("status.uRequest");
run.mode = at("status.mode");
run.saturated = at("status.saturated");
run.gateOpen = at("status.gateOpen");
run.gapUs = at("gapUs");
run.uMotor = at("uMotor");
run.trip = at("trip");
% logged by name since FP-66 (Monitoring subsystem); before, the Display blocks gave "<name>Hold:1"
run.failedReads = max(last("failedReads"), last("failedReadsHold:1"), "omitnan");
run.peakGapUs = max(last("peakGapUs"), last("peakGapUsHold:1"), "omitnan");
run.overruns = max(last("overruns"), last("overrunsHold:1"), "omitnan");
run.controlLaw = commandedLaw();
run.source = source;
end

function [signals, source] = latestHardwareRun()
% The newest Data Inspector run that has the hardware sensors.
ids = Simulink.sdi.getAllRunIDs;
for id = flip(ids(:))'
    candidate = Simulink.sdi.getRun(id);
    signals = containers.Map();
    for signalId = candidate.getAllSignalIDs'
        s = Simulink.sdi.getSignal(signalId);
        if isa(s.Values, "timeseries")
            signals(s.Name) = s.Values;
        end
    end
    if isKey(signals, "sensors.theta0")
        source = string(candidate.Name);
        return
    end
end
error("saveHardwareRun:noRun", "The Data Inspector has no FurutaHardware run (no signal sensors.theta0).");
end

function law = commandedLaw()
% Commands/Law of the hardware harness, as tuned in Monitor & Tune.
law = ControlLaw.Lqr;
block = "FurutaHardware/Commands/Law";
if bdIsLoaded("FurutaHardware") && getSimulinkBlockHandle(block) > 0
    law = eval(get_param(block, "Value"));   % "ControlLaw.Lqr", or a number typed in Monitor & Tune
    if ~isa(law, "ControlLaw")
        law = ControlLaw(law);
    end
end
end

function G = lawGains(law)
% The gains function of a law in params/, if it has one (lqrGains for Lqr).
name = lower(extractBefore(string(law), 2)) + extractAfter(string(law), 1) + "Gains";
G = struct([]);
if exist(name, "file")
    G = feval(name);
end
end

function v = valueOrNaN(signals, name, t)
v = NaN(size(t));
if isKey(signals, name)
    v = interp1(signals(name).Time, double(signals(name).Data(:)), t, "previous");
end
end

function v = lastValue(signals, name)
v = NaN;
if isKey(signals, name)
    data = signals(name).Data;
    v = double(data(end));
end
end
