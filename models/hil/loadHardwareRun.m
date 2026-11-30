function out = loadHardwareRun(file, opts)
%loadHardwareRun Load a hardware run in the same structure as a simulation run.
%   out = loadHardwareRun(file) reads a run saved by saveHardwareRun and
%   returns the fields of runScenario, so the same analysis works on the
%   rig and in simulation (for example checkRequirements(out)):
%     t, mode, xHat, u, uRequest, saturated, gateOpen   controller signals at P.Ts
%     tPlant, x       the state of the rig: the measured angles with the
%                     estimated velocities (the rig has no other source of
%                     velocity), on the same grid as t
%     settings        scenario (the test name), law, plant = "hardware",
%                     x0, stopTime, quantisation/driver/stickSlip/backlash =
%                     true (the rig has them all), gains, push = zeros(1, 4)
%                     (no scripted pushes on the rig)
%   and one more field, hardware: the step gaps, the voltage that reached
%   the driver (uMotor) and the trip code, the arm target and MAX VOLTAGE
%   applied (theta0Ref in rad, maxVoltage in V; recorded since FP-87), health counters, note, git
%   commit, file and the parameters that were saved with the run.
%   file is a path, or a name in the project's data folder.
%
%   Name-value options:
%     Window  [from to] in s: keep only that part of the run, with the time
%             starting again at 0 (for example to skip a disturbed start)
%
%   Runs saved before a field was logged (gapUs, saturated, overruns,
%   uMotor, trip) give NaN for it.
%
%   Example: the requirements on a balance run, from its fifth second
%     out = loadHardwareRun("2026-11-25_lqr_balance_run1.mat", Window=[5 Inf]);
%     checkRequirements(out)

arguments
    file (1,1) string
    opts.Window (1,2) double = [0 Inf]
end

if ~isfile(file)
    file = fullfile(currentProject().RootFolder, "data", file);
end
contents = load(file);
assert(isfield(contents, "run"), "loadHardwareRun:notHardware", ...
    "%s has no struct run: it was not saved by saveHardwareRun.", file);
run = fillMissing(contents.run);

keep = run.t >= opts.Window(1) & run.t <= opts.Window(2);
assert(nnz(keep) > 1, "loadHardwareRun:emptyWindow", "The window [%g %g] s holds no samples.", opts.Window);
t = run.t(keep) - run.t(find(keep, 1));

out.t = t;
out.mode = run.mode(keep);
out.xHat = run.xHat(keep, :);
out.uRequest = run.uRequest(keep);
out.saturated = run.saturated(keep);
out.gateOpen = run.gateOpen(keep);
out.u = run.u(keep);
out.tPlant = t;
out.x = [run.theta0(keep), run.theta1(keep), run.xHat(keep, 3), run.xHat(keep, 4)];
[~, name] = fileparts(file);
parts = split(name, "_");
test = join(parts(3:end - 1), "_");      % YYYY-MM-DD_<law>_<test>_runN
if numel(parts) < 4
    test = string(name);
end
out.settings = struct(scenario=string(test), law=run.controlLaw, plant="hardware", ...
    x0=out.x(1, :)', stopTime=t(end), quantisation=true, driver=true, stickSlip=true, backlash=true, gains=run.gains, ...
    push=zeros(1, 4));
out.hardware = struct(gapUs=run.gapUs(keep), uMotor=run.uMotor(keep), trip=run.trip(keep), ...
    theta0Ref=run.theta0Ref(keep), maxVoltage=run.maxVoltage(keep), failedReads=run.failedReads, peakGapUs=run.peakGapUs, ...
    overruns=run.overruns, law=string(run.law), note=string(run.note), gitCommit=string(run.gitCommit), ...
    gitDirty=run.gitDirty, recorded=run.recorded, params=run.params, file=string(file), window=opts.Window);
for name = ["missedReads", "readRetries", "linkOk", "linkLatched", "motorOn", "enableOn"]   % console runs since FP-74
    if isfield(run, name)
        out.hardware.(name) = run.(name)(keep);
    end
end
end

function run = fillMissing(run)
% Runs from before a field existed (the FP-71 run, the FP-72 runs).
n = numel(run.t);
for name = ["saturated", "gapUs", "uMotor", "trip"]
    if ~isfield(run, name)
        run.(name) = NaN(n, 1);
    end
end
if ~isfield(run, "theta0Ref")
    run.theta0Ref = zeros(n, 1);          % before FP-87 the arm target was not recorded; mostly 0
end
if ~isfield(run, "maxVoltage")
    run.maxVoltage = NaN(n, 1);
end
defaults = struct(overruns=NaN, controlLaw=ControlLaw.Lqr, params=struct([]), gitDirty=false, ...
    source="", note="", recorded=NaT);
for name = string(fieldnames(defaults))'
    if ~isfield(run, name)
        run.(name) = defaults.(name);
    end
end
end
