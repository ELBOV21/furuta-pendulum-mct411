function row = benchmarkMetrics(run, test, opts)
%benchmarkMetrics The benchmark metrics of one run, as docs/test-protocol.md defines them (FP-87).
%   row = benchmarkMetrics(run, test) takes a run from runScenario
%   (simulation) or loadHardwareRun (rig) and returns a one-row table.
%   test is the protocol's test:
%     "release"  the pendulum released from a tilt (5 deg in the standard
%                test): the error is theta1 from upright. Window: 5 s from
%                the release, settling band 1 deg.
%     "step"     the arm target changed (20 deg in the standard test): the
%                error is theta0 minus the new target. Window: 10 s from the
%                step, settling band 5 deg. Also the largest pendulum lean
%                during it.
%     "hold"     quiet balancing: the error is theta1 from upright. Window:
%                30 s, from 2 s after the pendulum is caught on the rig (the
%                first Stabilize), from t = 0 in simulation.
%   The metrics (metrics.*): maximum deviation, rise time (90 % to 10 % of
%   the starting error), peak time, overshoot, settling time, steady-state error (mean and rms over the last second of
%   the window), IAE, ISE, ITAE, peak and rms control, and the fraction of
%   time at the voltage limit. Angles in deg, times in s, voltage in V.
%
%   The release: at t = 0 in simulation ("disturbance" scenario); on the
%   rig, the first step of the first Stabilize stretch (ENABLE on as the
%   pendulum is let go). The step: the first change of the recorded arm
%   target on the rig (RigLink, FP-87); in simulation, t = 0 of a run that
%   starts with the arm away from its target (x0(1) = -20 deg is a 20 deg
%   step), since runScenario cannot change the target during a run.
%
%   Name-value options:
%     Start         s, the start event instead of the rule above
%     Window        s, its length instead of the test's
%     Band          deg, the settling band instead of the test's
%     VoltageLimit  V, the limit for the saturation fraction (default: on the
%                   rig the lower of the recorded MAX VOLTAGE and P.uLimit,
%                   the controller's gate; P.uLimit in simulation)

arguments
    run (1,1) struct
    test (1,1) string {mustBeMember(test, ["release", "step", "hold"])}
    opts.Start (1,1) double = NaN
    opts.Window (1,1) double = NaN
    opts.Band (1,1) double = NaN
    opts.VoltageLimit (1,1) double = NaN
end

rig = isfield(run, "hardware");
defaults = struct(release=[5 1], step=[10 5], hold=[30 1]);
if isnan(opts.Window), opts.Window = defaults.(test)(1); end
if isnan(opts.Band), opts.Band = defaults.(test)(2); end

% signals on one grid: the plant (or measured) state, the voltage at the motor
t = run.tPlant(:);
theta0 = rad2deg(run.x(:, 1));
theta1 = rad2deg(wrapToPi(run.x(:, 2)));
if rig
    u = run.hardware.uMotor(:);
    ref = rad2deg(run.hardware.theta0Ref(:));
    % the voltage stops at the lower of MAX VOLTAGE and the controller's own gate (P.uLimit, 10 V):
    % with MAX VOLTAGE 11 V the motor saw at most 10 V, so 11 V gave "never saturated"
    limit = min(max(run.hardware.maxVoltage(:), [], "omitnan"), furutaParams().uLimit);
else
    u = interp1(run.t, run.u(:), t, "previous", "extrap");
    ref = zeros(size(t));
    limit = furutaParams().uLimit;
end
if ~isnan(opts.VoltageLimit), limit = opts.VoltageLimit; end
if isempty(limit) || isnan(limit), limit = furutaParams().uLimit; end

start = opts.Start;
if isnan(start)
    start = startEvent(run, test, t, ref, rig);
end
in = t >= start & t <= start + opts.Window;
assert(nnz(in) > 2, "benchmarkMetrics:noWindow", "No samples between %g and %g s.", start, start + opts.Window);
tw = t(in);
uw = u(in);
switch test
    case {"release", "hold"}
        e = theta1(in);
    case "step"
        e = theta0(in) - ref(find(in, 1, "last"));    % against the new target
end

source = "simulation";
if rig
    source = "rig";
end
row = table(test, source, string(run.settings.law), start, tw(end) - tw(1), ...
    VariableNames=["test", "source", "law", "startS", "windowS"]);
row.maxDeviation = metrics.maxDeviation(e);
row.riseTimeS = metrics.riseTime(tw, e);
[row.overshootPct, row.peakTimeS] = metrics.overshoot(tw, e);
row.settlingTimeS = metrics.settlingTime(tw, e, opts.Band);
[row.steadyMean, row.steadyRms] = metrics.steadyStateError(tw, e, 1);
row.IAE = metrics.iae(tw, e);
row.ISE = metrics.ise(tw, e);
row.ITAE = metrics.itae(tw, e);
row.uPeakV = metrics.peakControl(uw);
row.uRmsV = metrics.rmsControl(tw, uw);
row.saturatedFraction = metrics.saturation(tw, uw, limit);
row.armMaxDeg = max(abs(theta0(in)));
row.pendulumMaxDeg = max(abs(theta1(in)));
row.held = all(run.mode(run.t >= start & run.t <= start + opts.Window) == ControlMode.Stabilize);
end

function start = startEvent(run, test, t, ref, rig)
start = t(1);
if ~rig
    return
end
switch test
    case "hold"
        k = find(run.mode == ControlMode.Stabilize, 1);
        assert(~isempty(k), "benchmarkMetrics:noBalance", "The run never balances (no Stabilize).");
        start = run.t(k) + 2;                        % past the catch
    case "release"
        k = find(run.mode == ControlMode.Stabilize, 1);
        assert(~isempty(k), "benchmarkMetrics:noRelease", "The run never balances (no Stabilize).");
        start = run.t(k);
    case "step"
        k = find(abs(diff(ref)) > 0, 1);
        assert(~isempty(k), "benchmarkMetrics:noStep", "The arm target never changes in this run.");
        start = t(k + 1);
end
end
