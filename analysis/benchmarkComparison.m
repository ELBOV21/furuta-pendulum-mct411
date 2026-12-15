function [summary, runs] = benchmarkComparison(opts)
%benchmarkComparison The comparison table and overlay plots of PID, pole placement and LQR (FP-91).
%   [summary, runs] = benchmarkComparison() builds, from the logged rig runs
%   and matching simulations, the benchmark of docs/test-protocol.md:
%     summary  one row per law, test, source and metric: the number of runs,
%              the mean and the range (smallest, largest)
%     runs     one row per run or event, with its metrics (benchmarkMetrics)
%   and writes docs/report/tables/fp91-comparison.csv (summary),
%   docs/report/tables/fp91-comparison.md (the key metrics, for the report)
%   and docs/report/figures/fp91-*.png (overlays per test).
%
%   Sources:
%     "rig"        the runs in data/ from opts.Since on, named
%                  <date>_<law>_<test>_runN, without an "invalid:" note
%     "sim rig"    the rig's gains (params/rigGains.m) on the analytic plant
%                  with 4 deg of gear play: the like-for-like model. It gives
%                  the rig's 11 Hz chatter, 2.1 deg rms against the rig's 2.9
%                  and 6.6 V rms against 7.3 (5 deg fits better: FP-92,
%                  docs/sim-vs-experiment.md)
%     "sim design" the design gains (the report's) on the analytic plant
%                  with the harness effects, without the play
%   Tests: hold, step (20 deg arm target), release (5 deg), and handover: the
%   2.5 s after each hand-over of a swing-up (rig: every caught attempt of
%   the swingUp runs; simulation: the first catch from hanging). The catch
%   handover is the hands-free stand-in for the release (it starts from where the
%   swing-up delivers the pendulum, not from a fixed 5 deg). Swing-up
%   statistics come from swingUpAttempts.
%
%   Name-value options:
%     Since     first date of the rig runs (default 2026-11-28, the protocol)
%     Simulate  run the simulations missing from the cache (default true);
%               the cache is work/fp91SimCache.mat
%     Laws      laws to simulate in this call (default all three)
%     Write     write the table and figures (default true)

arguments
    opts.Since (1,1) datetime = datetime(2026, 11, 28)
    opts.Simulate (1,1) logical = true
    opts.Laws (1,:) ControlLaw = [ControlLaw.PolePlacement, ControlLaw.Lqr, ControlLaw.Pid]
    opts.Write (1,1) logical = true
end

root = currentProject().RootFolder;
runs = rigRuns(root, opts.Since);
runs = [runs; simulationRuns(root, opts.Simulate, opts.Laws)];
summary = summarise(runs);
if opts.Write
    writetable(summary, fullfile(root, "docs", "report", "tables", "fp91-comparison.csv"));
    writeMarkdown(summary, runs, fullfile(root, "docs", "report", "tables", "fp91-comparison.md"));
    plotOverlays(runs, fullfile(root, "docs", "report", "figures"));
end
end

%% Rig runs
function T = rigRuns(root, since)
T = table();
files = dir(fullfile(root, "data", "*.mat"));
for k = 1:numel(files)
    parts = split(erase(string(files(k).name), ".mat"), "_");
    if numel(parts) < 4 || ~any(parts(2) == ["pid", "lqr", "poleplacement"]) || ...
            ~any(parts(3) == ["hold", "step", "release", "swingUp"])
        continue
    end
    if datetime(parts(1), InputFormat="yyyy-MM-dd") < since
        continue
    end
    run = loadHardwareRun(files(k).name);
    if startsWith(run.hardware.note, "invalid:")
        continue
    end
    law = lawOf(parts(2));
    if parts(3) == "swingUp"
        [attempts, verdict] = swingUpAttempts(run);
        T = [T; eventRow(law, "swingUp", "rig", files(k).name, verdict)]; %#ok<AGROW>
        caught = attempts.startS(attempts.outcome == "caught") + attempts.durationS(attempts.outcome == "caught");
        for c = caught'
            row = benchmarkMetrics(run, "release", Start=c, Window=2.5);
            T = [T; metricRow(law, "handover", "rig", files(k).name, row, run, c, 2.5)]; %#ok<AGROW>
        end
    else
        row = benchmarkMetrics(run, parts(3));
        T = [T; metricRow(law, parts(3), "rig", files(k).name, row, run, row.startS, row.windowS)]; %#ok<AGROW>
    end
end
end

%% Simulations (cached)
function T = simulationRuns(root, simulate, laws)
cacheFile = fullfile(root, "work", "fp91SimCache.mat");
cache = struct();
if isfile(cacheFile)
    cache = load(cacheFile).cache;
end
sources = ["sim design", "sim rig"];
for law = laws
    for source = sources
        key = matlab.lang.makeValidName(string(law) + "_" + source);
        if ~isfield(cache, key) && simulate
            cache.(key) = simulateLaw(law, source);
            save(cacheFile, "cache");
        end
    end
end
T = table();
for key = string(fieldnames(cache))'
    T = [T; cache.(key)]; %#ok<AGROW>
end
end

function T = simulateLaw(law, source)
% The protocol's tests in simulation, with the gains and plant of the source.
previous = gainSet(extractAfter(source, "sim "));
restore = onCleanup(@() gainSet(previous));
gains = feval(lower(extractBefore(string(law), 2)) + extractAfter(string(law), 1) + "Gains");
R = controlRequirements();
P = furutaParams();
args = {"Law", law, "Gains", gains, "Requirements", struct(captureTheta1=R.captureTheta1, captureDtheta1=R.captureDtheta1)};
if source == "sim rig"
    Pp = P;
    Pp.backlash = deg2rad(4);
    args = [args, {"Backlash", true, "PlantP", Pp}];
end
T = table();
out = runScenario("disturbance", args{:}, StopTime=5);
T = [T; metricRow(law, "release", source, "", benchmarkMetrics(out, "release"), out, 0, 5)];
% the pendulum 2 deg off upright, as it never is still on the rig: from rest exactly upright the
% rig gains' pull on the arm (about 0.6 V at 20 deg) stays below the 1.9 V breakaway friction
% and the simulated arm never moves, while the rig's gear-play shake keeps its arm free
out = runScenario("disturbance", args{:}, StopTime=10, x0=[deg2rad(-20); deg2rad(2); 0; 0]);
T = [T; metricRow(law, "step", source, "", benchmarkMetrics(out, "step"), out, 0, 10)];
out = runScenario("disturbance", args{:}, StopTime=35, x0=[0; deg2rad(2); 0; 0]);
T = [T; metricRow(law, "hold", source, "", benchmarkMetrics(out, "hold", Start=5, Window=30), out, 5, 30)];
out = runScenario("swingUp", args{:}, StopTime=10);
k = find(out.mode == ControlMode.Stabilize, 1);
if ~isempty(k)
    row = benchmarkMetrics(out, "release", Start=out.t(k), Window=2.5);
    T = [T; metricRow(law, "handover", source, "", row, out, out.t(k), 2.5)];
end
end

%% Rows
function row = metricRow(law, test, source, file, m, run, start, window)
% one run's metrics, with its time series in the window (for the overlays)
in = run.tPlant >= start & run.tPlant <= start + window;
series = {[run.tPlant(in) - start, rad2deg(run.x(in, 1)), rad2deg(wrapToPi(run.x(in, 2)))]};
row = table(law, string(test), string(source), string(file), series, ...
    VariableNames=["law", "test", "source", "file", "series"]);
names = ["maxDeviation", "riseTimeS", "peakTimeS", "overshootPct", "settlingTimeS", "steadyRms", "IAE", "ISE", "ITAE", ...
    "uPeakV", "uRmsV", "saturatedFraction", "armMaxDeg", "pendulumMaxDeg", "held"];
for name = names
    row.(name) = double(m.(name));
end
row.caughtFraction = NaN;
row.medianCatchS = NaN;
end

function row = eventRow(law, test, source, file, verdict)
row = metricRow(law, test, source, file, emptyMetrics(), struct(tPlant=0, x=zeros(1, 4)), 0, 0);
row.caughtFraction = verdict.rate;
row.medianCatchS = verdict.medianCatchS;
end

function m = emptyMetrics()
m = struct(maxDeviation=NaN, riseTimeS=NaN, peakTimeS=NaN, overshootPct=NaN, settlingTimeS=NaN, steadyRms=NaN, IAE=NaN, ISE=NaN, ...
    ITAE=NaN, uPeakV=NaN, uRmsV=NaN, saturatedFraction=NaN, armMaxDeg=NaN, pendulumMaxDeg=NaN, held=NaN);
end

function law = lawOf(name)
law = ControlLaw.Pid;
if name == "lqr", law = ControlLaw.Lqr; end
if name == "poleplacement", law = ControlLaw.PolePlacement; end
end

%% Summary: mean and range
function S = summarise(T)
metrics = ["maxDeviation", "riseTimeS", "peakTimeS", "overshootPct", "settlingTimeS", "steadyRms", "IAE", "ISE", "ITAE", ...
    "uPeakV", "uRmsV", "saturatedFraction", "armMaxDeg", "pendulumMaxDeg", "held", "caughtFraction", "medianCatchS"];
groups = unique(T(:, ["law", "test", "source"]), "rows");
rows = cell(0, 8);
for g = 1:height(groups)
    in = T.law == groups.law(g) & T.test == groups.test(g) & T.source == groups.source(g);
    for name = metrics
        v = T.(name)(in);
        if all(isnan(v)), continue, end
        v = v(~isnan(v));
        finite = v(isfinite(v));
        meanValue = mean(finite);
        if isempty(finite), meanValue = Inf; end
        rows(end + 1, :) = {groups.law(g), groups.test(g), groups.source(g), name, numel(v), ...
            meanValue, min(v), max(v)}; %#ok<AGROW>
    end
end
S = cell2table(rows, VariableNames=["law", "test", "source", "metric", "n", "mean", "min", "max"]);
end

%% Report table
function writeMarkdown(S, ~, file)
show = struct( ...
    hold=["steadyRms", "pendulumMaxDeg", "armMaxDeg", "uRmsV", "saturatedFraction"], ...
    step=["maxDeviation", "riseTimeS", "overshootPct", "settlingTimeS", "IAE", "pendulumMaxDeg", "held"], ...
    release=["maxDeviation", "riseTimeS", "peakTimeS", "overshootPct", "settlingTimeS", "steadyRms", "IAE", "ISE", "ITAE", "uPeakV", "uRmsV"], ...
    handover=["maxDeviation", "steadyRms", "IAE", "armMaxDeg", "held"], ...
    swingUp=["caughtFraction", "medianCatchS"]);
label = struct(steadyRms="pendulum rms, last second (deg)", pendulumMaxDeg="pendulum max (deg)", armMaxDeg="arm max (deg)", ...
    uRmsV="u rms (V)", saturatedFraction="time at the limit", maxDeviation="max deviation (deg)", ...
    overshootPct="overshoot (%)", IAE="IAE (deg s)", held="held", settlingTimeS="settling (s)", uPeakV="u peak (V)", ...
    caughtFraction="caught", medianCatchS="median catch (s)", riseTimeS="rise (s)", peakTimeS="peak time (s)", ...
    ISE="ISE (deg² s)", ITAE="ITAE (deg s²)");
lines = ["# FP-91 benchmark comparison", "", ...
    "Mean, with the range (smallest to largest) over the runs; n runs or events. Written by `analysis/benchmarkComparison.m` from `data/` and simulations; the protocol is `docs/test-protocol.md`. ""sim rig"" is the rig's gains on the plant with 4° of gear play, ""sim design"" the report's gains without it.", ""];
for test = string(fieldnames(show))'
    if ~any(S.test == test), continue, end
    names = show.(test);
    lines(end + 1) = "## " + test; %#ok<AGROW>
    lines(end + 1) = ""; %#ok<AGROW>
    lines(end + 1) = "| law | source | n | " + strjoin(arrayfun(@(n) label.(n), names), " | ") + " |"; %#ok<AGROW>
    lines(end + 1) = "|---|---|---|" + strjoin(repmat("---", 1, numel(names)), "|") + "|"; %#ok<AGROW>
    groups = unique(S(S.test == test, ["law", "source"]), "rows");
    for g = 1:height(groups)
        cells = strings(1, numel(names));
        n = 0;
        for i = 1:numel(names)
            r = S(S.test == test & S.law == groups.law(g) & S.source == groups.source(g) & S.metric == names(i), :);
            if isempty(r), cells(i) = "—"; continue, end
            n = max(n, r.n);
            cells(i) = cellText(names(i), r);
        end
        lines(end + 1) = sprintf("| %s | %s | %d | %s |", string(groups.law(g)), groups.source(g), n, strjoin(cells, " | ")); %#ok<AGROW>
    end
    lines(end + 1) = ""; %#ok<AGROW>
end
writelines(lines, file);
end

function text = cellText(name, r)
pct = any(name == ["saturatedFraction", "held", "caughtFraction"]);
f = @(v) sprintf("%.2g", v);
if pct, f = @(v) sprintf("%.0f %%", 100*v); end
if r.n == 1 || r.min == r.max
    text = f(r.mean);
elseif isinf(r.max)
    never = "not settled";
    if name == "riseTimeS"
        never = "never below 10 %";            % the response never got within 10 % of its start
    end
    text = sprintf("%s (%s to %s)", f(r.mean), f(r.min), never);
else
    text = sprintf("%s (%s to %s)", f(r.mean), f(r.min), f(r.max));
end
end

%% Overlays
function plotOverlays(T, folder)
colours = struct(rig=[0 0.45 0.74], simRig=[0 0 0], simDesign=[0.6 0.6 0.6]);
plots = struct(hold=["3", "pendulum from upright (deg)"], step=["2", "arm (deg)"], ...
    handover=["3", "pendulum from upright (deg)"]);   % column of the series, y label
laws = [ControlLaw.PolePlacement, ControlLaw.Lqr, ControlLaw.Pid];
for test = string(fieldnames(plots))'
    column = double(plots.(test)(1));
    fig = figure(Visible="off", Position=[100 100 900 750]);
    theme(fig, "light");                   % for the printed report, whatever MATLAB's own theme
    layout = tiledlayout(fig, 3, 1, TileSpacing="compact");
    for i = 1:3
        ax = nexttile(layout);
        hold(ax, "on");
        rows = T(T.test == test & T.law == laws(i), :);
        for r = 1:height(rows)
            s = rows.series{r};
            if isempty(s), continue, end
            y = s(:, column);
            if test == "step" && rows.source(r) ~= "rig"
                y = y + 20;                      % simulation: started 20 deg from a target of 0
            end
            switch rows.source(r)
                case "rig", plot(ax, s(:, 1), y, Color=[colours.rig 0.5], LineWidth=0.8);
                case "sim rig", plot(ax, s(:, 1), y, "--", Color=colours.simRig, LineWidth=1.5);
                case "sim design", plot(ax, s(:, 1), y, ":", Color=colours.simDesign, LineWidth=1.5);
            end
        end
        title(ax, string(laws(i)));
        if column == 3
            ylim(ax, [-25 25]);                % a lost pendulum leaves the plot instead of flattening the rest
        else
            ylim(ax, [-30 90]);
        end
        ylabel(ax, plots.(test)(2));
        grid(ax, "on");
    end
    xlabel(layout, "time from the start of the test (s)");
    title(layout, test, FontWeight="bold");
    subtitle(layout, "rig runs (blue); simulation: rig gains with 4" + char(176) + " gear play (black dashed), design gains (grey dotted)", FontSize=9);
    exportgraphics(fig, fullfile(folder, "fp91-" + test + ".png"), Resolution=150);
    close(fig);
end
end
