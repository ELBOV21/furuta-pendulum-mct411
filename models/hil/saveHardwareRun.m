function file = saveHardwareRun(test, note, opts)
%saveHardwareRun Save the latest FurutaHardware run from the Data Inspector into data/.
%   file = saveHardwareRun(test, note) takes the most recent Monitor & Tune
%   run of models/hil/FurutaHardware.slx from the Simulation Data Inspector
%   and saves it as data/YYYY-MM-DD_<law>_<test>_runN.mat, N counting up.
%   The struct `run` holds, on the controller's 5 ms grid: t, theta0, theta1,
%   xHat (4 columns), u, uRequest, mode, gateOpen; the health counters
%   (failedReads, peakGapUs, overruns); gapUs, the measured time since the
%   previous step (NaN in runs from before it was logged); the law and its
%   gains; the note; the git commit. test is a short name such as "rest" or "swing".
%
%   Name-value options:
%     Law    the balance law that ran (default "lqr"); "none" if the
%            controller stayed Idle
%     Gains  the gains to store (default lqrGains())
%     Folder where to save (default the project's data folder)

arguments
    test (1,1) string
    note (1,1) string = ""
    opts.Law (1,1) string = "lqr"
    opts.Gains struct = lqrGains()
    opts.Folder (1,1) string = fullfile(currentProject().RootFolder, "data")
end

ids = Simulink.sdi.getAllRunIDs;
assert(~isempty(ids), "saveHardwareRun:noRun", "The Data Inspector has no run.");
latest = Simulink.sdi.getRun(ids(end));
signals = containers.Map();
for id = latest.getAllSignalIDs'
    s = Simulink.sdi.getSignal(id);
    if isa(s.Values, "timeseries")
        signals(s.Name) = s.Values;
    end
end
assert(isKey(signals, "sensors.theta0"), "saveHardwareRun:notHardware", ...
    "The latest run (%s) has no sensors.theta0: is it a FurutaHardware run?", latest.Name);

base = signals("sensors.theta0");
t = base.Time;
at = @(name) interp1(signals(name).Time, double(signals(name).Data), t, "previous");
last = @(name) lastValue(signals, name);
run.t = t;
run.Ts = median(diff(t));
run.theta0 = double(base.Data);
run.theta1 = at("sensors.theta1");
run.xHat = [at("status.xHat(1)"), at("status.xHat(2)"), at("status.xHat(3)"), at("status.xHat(4)")];
run.u = at("u");
run.uRequest = at("status.uRequest");
run.mode = at("status.mode");
run.gateOpen = at("status.gateOpen");
run.gapUs = NaN(size(t));
if isKey(signals, "gapUs")
    run.gapUs = at("gapUs");
end
run.failedReads = last("failedReadsHold:1");
run.peakGapUs = last("peakGapUsHold:1");
run.overruns = last("overrunsHold:1");
run.law = opts.Law;
run.gains = opts.Gains;
run.note = note;
run.source = latest.Name;
[~, commit] = system("git -C """ + currentProject().RootFolder + """ rev-parse --short HEAD");
run.gitCommit = strtrim(commit);
run.recorded = datetime("now");

folder = opts.Folder;
stem = string(datetime("today"), "yyyy-MM-dd") + "_" + lower(opts.Law) + "_" + test + "_run";
n = 1;
while isfile(fullfile(folder, stem + n + ".mat"))
    n = n + 1;
end
file = fullfile(folder, stem + n + ".mat");
save(file, "run");
fprintf("Saved %s: %.0f s, %d failed reads, %g overruns, longest step %g us\n", ...
    file, t(end), run.failedReads, run.overruns, run.peakGapUs);
end

function v = lastValue(signals, name)
v = NaN;
if isKey(signals, name)
    data = signals(name).Data;
    v = double(data(end));
end
end
