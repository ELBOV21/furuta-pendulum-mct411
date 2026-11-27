function [T, verdict] = swingUpAttempts(run, opts)
%swingUpAttempts Count the swing-up attempts of a run and judge them (FP-68).
%   [T, verdict] = swingUpAttempts(run) takes a run from loadHardwareRun (or
%   runScenario) and returns one row per attempt: an attempt starts each
%   time the supervisor enters SwingUp and ends at the next mode. FP-68
%   asks that at least 8 attempts in 10 are caught without hitting the arm
%   limit. Each attempt gets an outcome:
%     "caught"     handed over to Stabilize within opts.Within s, the arm
%                  inside opts.ArmLimit from the start of the attempt to
%                  opts.After s after the catch, no safety trip
%     "limit"      the arm passed opts.ArmLimit, or the safety trip cut the
%                  motor, in that time
%     "recover"    the arm ran out during the swing-up (Recover took over)
%     "slow"       caught, but after more than opts.Within s
%     "notCaught"  ended another way after opts.Within s, or the run ended
%     "aborted"    stopped by the operator (disable or swing-up off) before
%                  opts.Within s: not counted
%   verdict has the counts, the catch rate over the counted attempts, the
%   median catch time and pass = rate >= opts.Required.
%
%   Example: the rig runs of a session
%     [T, v] = swingUpAttempts(loadHardwareRun("2026-11-28_poleplacement_swingUp_run1.mat"))

arguments
    run (1,1) struct
    opts.Within (1,1) double {mustBePositive} = 10
    opts.After (1,1) double {mustBeNonnegative} = 2
    opts.ArmLimit (1,1) double {mustBePositive} = rigHardware().io.tripArmLimit
    opts.Required (1,1) double = 0.8
end

t = run.t(:);
mode = double(run.mode(:));
theta0 = run.xHat(:, 1);
trip = zeros(size(t));
if isfield(run, "hardware") && isfield(run.hardware, "trip")
    trip = run.hardware.trip(:);
    trip(isnan(trip)) = 0;
end
swing = double(ControlMode.SwingUp);
starts = find(mode == swing & [true; mode(1:end-1) ~= swing]);

rows = cell(numel(starts), 6);
for k = 1:numel(starts)
    s = starts(k);
    e = s - 1 + find(mode(s:end) ~= swing, 1);
    ended = ~isempty(e);
    if ~ended
        e = numel(t);
    end
    duration = t(e) - t(s);
    caughtNow = ended && mode(e) == double(ControlMode.Stabilize);
    watch = s:e;
    if caughtNow
        watch = s:find(t <= t(e) + opts.After, 1, "last");
    end
    armMax = max(abs(theta0(watch)));
    if any(trip(watch) ~= 0) || armMax > opts.ArmLimit
        outcome = "limit";
    elseif caughtNow && duration <= opts.Within
        outcome = "caught";
    elseif caughtNow
        outcome = "slow";
    elseif ended && mode(e) == double(ControlMode.Recover)
        outcome = "recover";
    elseif ended && duration < opts.Within
        outcome = "aborted";
    else
        outcome = "notCaught";
    end
    rows(k, :) = {k, t(s), duration, outcome, rad2deg(armMax), caughtNow};
end
T = cell2table(rows, VariableNames=["attempt", "startS", "durationS", "outcome", "armMaxDeg", "handedOver"]);
T.outcome = categorical(T.outcome, ["caught", "limit", "recover", "slow", "notCaught", "aborted"]);

counted = T.outcome ~= "aborted";
verdict.attempts = nnz(counted);
verdict.caught = nnz(T.outcome == "caught");
verdict.aborted = nnz(~counted);
verdict.rate = verdict.caught/max(verdict.attempts, 1);
verdict.medianCatchS = median(T.durationS(T.outcome == "caught"));
verdict.worstArmDeg = max([T.armMaxDeg(counted); NaN]);
verdict.pass = verdict.attempts >= 10 && verdict.rate >= opts.Required;
aborted = "";
if verdict.aborted > 0
    aborted = sprintf(", %d aborted", verdict.aborted);
end
result = "FAIL";
if verdict.pass
    result = "PASS";
end
verdict.summary = sprintf("%d of %d caught (%.0f %%), median %.1f s, arm at most %.0f deg%s: %s", ...
    verdict.caught, verdict.attempts, 100*verdict.rate, verdict.medianCatchS, verdict.worstArmDeg, aborted, result);
end
