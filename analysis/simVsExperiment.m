function result = simVsExperiment(opts)
%simVsExperiment Simulation against the rig, with the gap closed one effect at a time (FP-92).
%   result = simVsExperiment() compares the rig's recorded hold and arm-step
%   runs of 2026-11-28 (the rig's gains, the velocity filter) with
%   simulations of the same tests, and writes the report's tables and
%   figures:
%     docs/report/tables/fp92-hold-ladder.csv   the hold, adding one effect per row
%     docs/report/tables/fp92-gear.csv          the gear's play, stiffness and damping
%     docs/report/tables/fp92-step.csv          the 20 deg arm step
%     docs/report/figures/fp92-ladder.png, fp92-hold.png, fp92-step.png
%   The reading of the numbers is in docs/sim-vs-experiment.md.
%
%   The ladder starts from the ideal model (analytic plant, no friction, no
%   encoder counts, ideal driver) and adds, one at a time: the arm's
%   stick-slip friction, the encoder counts, the driver's supply limit and
%   loss, the pendulum's zero error (the mean reading of the rig run) and
%   the gearbox play (4 deg), which delays the arm behind the motor-side
%   encoder.
%
%   Name-value options:
%     Simulate  run the simulations missing from the cache (default true);
%               the cache is work/fp92Cache.mat. About 15 minutes from empty
%     Write     write the tables and figures (default true)

arguments
    opts.Simulate (1,1) logical = true
    opts.Write (1,1) logical = true
end

root = currentProject().RootFolder;
cacheFile = fullfile(root, "work", "fp92Cache.mat");
cache = struct();
if isfile(cacheFile)
    cache = load(cacheFile).cache;
end
previous = gainSet("rig");                    % the rig's gains and capture region, as on the board
restore = onCleanup(@() gainSet(previous));

result.rigHold = rigHold();
result.rigStep = rigStep();
[result.ladder, cache] = holdLadder(result.rigHold, cache, opts.Simulate, cacheFile);
[result.gear, cache] = gearSweep(cache, opts.Simulate, cacheFile);
[result.step, cache] = stepCases(cache, opts.Simulate, cacheFile);
result.cache = cache;
if opts.Write
    tables = fullfile(root, "docs", "report", "tables");
    figures = fullfile(root, "docs", "report", "figures");
    writetable([result.rigHold(:, ["source" "law" "pendStd" "uRms" "satPct" "chatterHz" "armMin" "armMax"]); ...
        result.ladder], fullfile(tables, "fp92-hold-ladder.csv"));
    writetable(result.gear, fullfile(tables, "fp92-gear.csv"));
    writetable([result.rigStep; result.step(:, result.rigStep.Properties.VariableNames)], fullfile(tables, "fp92-step.csv"));
    plotLadder(result, fullfile(figures, "fp92-ladder.png"));
    plotHold(cache, fullfile(figures, "fp92-hold.png"));
    plotStep(cache, fullfile(figures, "fp92-step.png"));
end
end

%% The rig
function T = rigHold()
files = ["2026-11-28_pid_hold_run1", "2026-11-28_poleplacement_hold_run1", ...
    "2026-11-28_poleplacement_hold_run2", "2026-11-28_lqr_hold_run1"];
laws = ["Pid", "PolePlacement", "PolePlacement", "Lqr"];
T = table();
for k = 1:numel(files)
    r = loadHardwareRun(files(k) + ".mat");
    s = holdStats(r.t, r.x(:, 1), r.x(:, 2), r.hardware.uMotor, 5);
    T = [T; [table("rig " + files(k), laws(k), VariableNames=["source", "law"]), struct2table(s)]]; %#ok<AGROW>
end
end

function T = rigStep()
files = dir(fullfile(currentProject().RootFolder, "data", "2026-11-28_*_step_run*.mat"));
T = table();
for k = 1:numel(files)
    parts = split(string(files(k).name), "_");
    if parts(2) == "none"
        continue
    end
    [t, theta0, ok] = rigStepResponse(files(k).name);
    if ~ok
        continue
    end
    T = [T; stepRow("rig " + erase(string(files(k).name), ".mat"), lawName(parts(2)), t, theta0)]; %#ok<AGROW>
end
end

function [t, theta0, ok] = rigStepResponse(file)
% the arm's error from the new target, from the target change on, for 10 s
r = loadHardwareRun(file);
ref = rad2deg(r.hardware.theta0Ref);
k = find(abs(diff(ref)) > 1, 1) + 1;
ok = ~isempty(k);
t = [];
theta0 = [];
if ok
    w = k:min(k + 2000, numel(r.t));
    t = r.t(w) - r.t(k);
    theta0 = rad2deg(r.x(w, 1)) - ref(k);   % 0 at the new target, starting near -20
end
end

%% Simulations
function [T, cache] = holdLadder(rig, cache, simulate, cacheFile)
steps = ["A ideal", "B + arm friction", "C + encoder counts", "D + driver", "E + pendulum zero error", "F + gear play 4 deg"];
T = table();
for law = ["Pid", "PolePlacement", "Lqr"]
    zero = mean(rig.pendMean(rig.law == law));      % deg, the rig's reading when balanced
    for i = 1:numel(steps)
        key = matlab.lang.makeValidName("hold_" + law + "_" + i);
        if ~isfield(cache, key)
            if ~simulate, continue, end
            P = furutaParams();
            P.backlash = deg2rad(4);
            cache.(key) = holdRun(law, P, zero*(i >= 5), "StickSlip", i >= 2, "Quantisation", i >= 3, ...
                "Driver", i >= 4, "Backlash", i >= 6);
            save(cacheFile, "cache");
        end
        o = cache.(key);
        s = holdStats(o.t, o.theta0, o.theta1, o.u, 5);
        T = [T; [table("sim " + steps(i), law, VariableNames=["source", "law"]), struct2table(s)]]; %#ok<AGROW>
    end
end
T = T(:, ["source" "law" "pendStd" "uRms" "satPct" "chatterHz" "armMin" "armMax"]);
end

function [T, cache] = gearSweep(cache, simulate, cacheFile)
% pole placement, the rig's zero error: the play, then the contact's stiffness and damping at 4 deg
rows = [0 1 1; 1 1 1; 2 1 1; 3 1 1; 4 1 1; 5 1 1; 6 1 1; ...
    4 0.25 1; 4 4 1; 4 1 0.25; 4 1 0.5; 4 1 4];
T = table();
for i = 1:size(rows, 1)
    key = matlab.lang.makeValidName(sprintf("gear_%g_%g_%g", rows(i, :)));
    if ~isfield(cache, key)
        if ~simulate, continue, end
        P = furutaParams();
        P.backlash = deg2rad(rows(i, 1));
        P.gearStiffness = rows(i, 2)*P.gearStiffness;
        P.gearDamping = rows(i, 3)*P.gearDamping;
        cache.(key) = holdRun("PolePlacement", P, -0.66, "Backlash", rows(i, 1) > 0);
        save(cacheFile, "cache");
    end
    s = holdStats(cache.(key).t, cache.(key).theta0, cache.(key).theta1, cache.(key).u, 5);
    T = [T; [table(rows(i, 1), rows(i, 2), rows(i, 3), VariableNames=["playDeg", "stiffnessX", "dampingX"]), ...
        struct2table(rmfield(s, "pendMean"))]]; %#ok<AGROW>
end
end

function [T, cache] = stepCases(cache, simulate, cacheFile)
cases = ["no play", "4 deg play", "4 deg play, +1.2 deg zero", "4 deg play, +1.2 deg zero, 1/4 contact damping"];
T = table();
for law = ["Pid", "PolePlacement", "Lqr"]
    for i = 1:numel(cases)
        key = matlab.lang.makeValidName("step_" + law + "_" + i);
        if ~isfield(cache, key)
            if ~simulate, continue, end
            P = furutaParams();
            P.backlash = deg2rad(4)*(i >= 2);
            P.gearDamping = P.gearDamping*(1 - 0.75*(i == 4));
            G = lawGains(law);
            R = controlRequirements();
            % balancing with the arm 20 deg short of its target: the rig's step from 0 to 20 deg
            o = runScenario("disturbance", "Law", ControlLaw(law), "Gains", G, "StopTime", 12, ...
                "x0", [deg2rad(-20); deg2rad(2); 0; 0], "Backlash", i >= 2, "PlantP", P, ...
                "Theta1Offset", deg2rad(1.2)*(i >= 3), ...
                "Requirements", struct(captureTheta1=R.captureTheta1, captureDtheta1=R.captureDtheta1));
            [t, j] = unique(o.tPlant);
            tt = (0:0.005:10)';
            cache.(key) = struct(t=tt, theta0=interp1(t, rad2deg(o.x(j, 1)), tt), ...
                held=all(o.mode(o.t > 0.5) == ControlMode.Stabilize));
            save(cacheFile, "cache");
        end
        c = cache.(key);
        T = [T; stepRow("sim " + cases(i), law, c.t, c.theta0)]; %#ok<AGROW>
    end
end
end

function out = holdRun(law, P, zeroDeg, varargin)
% 35 s of balancing from 2 deg; angles as the rig's sensors read them (the zero error added)
R = controlRequirements();
o = runScenario("disturbance", "Law", ControlLaw(law), "Gains", lawGains(law), "StopTime", 35, ...
    "x0", [0; deg2rad(2); 0; 0], "PlantP", P, "Theta1Offset", deg2rad(zeroDeg), ...
    "Requirements", struct(captureTheta1=R.captureTheta1, captureDtheta1=R.captureDtheta1), varargin{:});
[t, j] = unique(o.tPlant);
tt = (0:0.005:t(end))';
out = struct(t=tt, theta0=interp1(t, o.x(j, 1), tt), theta1=interp1(t, o.x(j, 2), tt) + deg2rad(zeroDeg), ...
    u=interp1(o.t, o.u, tt, "previous", "extrap"), held=all(o.mode(o.t > 0.5) == ControlMode.Stabilize));
end

function G = lawGains(law)
G = feval(lower(extractBefore(law, 2)) + extractAfter(law, 1) + "Gains");
end

function law = lawName(file)
law = "Pid";
if file == "poleplacement", law = "PolePlacement"; end
if file == "lqr", law = "Lqr"; end
end

%% Measures
function s = holdStats(t, theta0, theta1, u, from)
% balancing after `from` s: the pendulum's spread and mean (deg), the voltage, the chatter, the arm
k = t >= from;
th1 = rad2deg(wrapToPi(theta1(k)));
s = struct(pendStd=std(th1), pendMean=mean(th1), uRms=rms(u(k)), satPct=100*metrics.saturation(t(k), u(k), furutaParams().uLimit), ...
    chatterHz=chatterHz(t, theta1, from), armMin=min(rad2deg(theta0(k))), armMax=max(rad2deg(theta0(k))));
end

function f0 = chatterHz(t, theta1, from)
% the largest peak of the pendulum's Welch spectrum between 3 and 30 Hz, on a uniform 5 ms grid
[t, i] = unique(t);
tt = (from:0.005:t(end))';
y = detrend(rad2deg(wrapToPi(interp1(t, theta1(i), tt))));
[p, f] = pwelch(y, hann(512), 256, 1024, 200);
band = f >= 3 & f <= 30;
fb = f(band);
[~, j] = max(p(band));
f0 = fb(j);
end

function row = stepRow(source, law, t, theta0)
% the arm step: how far past the target, the error at the end, the slow arm swing
k = t > 1;
y = detrend(theta0(k));
[p, f] = pwelch(y, [], [], 4096, 1/median(diff(t)));
band = f > 0.1 & f < 3;
fb = f(band);
[~, j] = max(p(band));
row = table(string(source), string(law), max(theta0), mean(theta0(t > 8)), fb(j), ...
    VariableNames=["source", "law", "overshootPastTargetDeg", "errorLast2sDeg", "slowSwingHz"]);
end

%% Figures
function plotLadder(result, file)
f = figure(Visible="off", Position=[100 100 900 420], Theme="light");
restore = onCleanup(@() close(f));
L = result.ladder(result.ladder.law == "PolePlacement", :);
rig = result.rigHold(result.rigHold.law == "PolePlacement", :);
names = extractAfter(L.source, "sim ");
tiledlayout(f, 1, 2, TileSpacing="compact");
measures = ["pendStd", "uRms"];
labels = ["pendulum spread (deg, std)", "motor voltage (V rms)"];
for m = 1:2
    ax = nexttile;
    barh(ax, categorical(names, names), L.(measures(m)), FaceColor=[0.35 0.55 0.8]);
    hold(ax, "on");
    xline(ax, mean(rig.(measures(m))), "-", "rig", Color=[0.8 0.2 0.1], LineWidth=2, LabelVerticalAlignment="bottom");
    hold(ax, "off");
    xlabel(ax, labels(m));
    set(ax, YDir="reverse");
    grid(ax, "on");
end
sgtitle(f, "Pole placement holding: adding one effect at a time to the model");
exportgraphics(f, file, Resolution=150);
end

function plotHold(cache, file)
f = figure(Visible="off", Position=[100 100 900 520], Theme="light");
restore = onCleanup(@() close(f));
r = loadHardwareRun("2026-11-28_poleplacement_hold_run1.mat");
tl = tiledlayout(f, 4, 1, TileSpacing="tight");
ylabel(tl, "pendulum (deg)");
traces = {r.t, rad2deg(wrapToPi(r.x(:, 2))), "rig (28 Nov)"; ...
    cache.hold_PolePlacement_1.t, rad2deg(cache.hold_PolePlacement_1.theta1), "A ideal model"; ...
    cache.hold_PolePlacement_2.t, rad2deg(cache.hold_PolePlacement_2.theta1), "B + arm friction"; ...
    cache.hold_PolePlacement_6.t, rad2deg(cache.hold_PolePlacement_6.theta1), "F + all effects and 4 deg gear play"};
for k = 1:4
    ax = nexttile;
    t = traces{k, 1};
    in = t >= 10 & t <= 12;
    plot(ax, t(in) - 10, traces{k, 2}(in), LineWidth=1.1, Color=[0.8 0.2 0.1]*(k == 1) + [0.2 0.4 0.7]*(k > 1));
    ylim(ax, [-6 6]);
    grid(ax, "on");
    text(ax, 0.01, 0.85, traces{k, 3}, Units="normalized", FontWeight="bold");
    if k < 4, ax.XTickLabel = []; end
end
xlabel(ax, "time (s)");
sgtitle(f, "Pendulum while holding (deg), 2 s: only the gear play gives the rig's 11 Hz chatter");
exportgraphics(f, file, Resolution=150);
end

function plotStep(cache, file)
f = figure(Visible="off", Position=[100 100 900 420], Theme="light");
restore = onCleanup(@() close(f));
ax = axes(f);
hold(ax, "on");
files = dir(fullfile(currentProject().RootFolder, "data", "2026-11-28_poleplacement_step_run*.mat"));
for k = 1:numel(files)
    [t, theta0, ok] = rigStepResponse(files(k).name);
    if ok
        plot(ax, t, theta0, Color=[0.8 0.2 0.1 0.6], LineWidth=1, DisplayName="rig, run " + k);
    end
end
styles = ["--", "", "-.", "-"];
for i = [1 3 4]
    c = cache.("step_PolePlacement_" + i);
    names = ["model, no play", "", "model, 4 deg play and +1.2 deg zero", "model, also 1/4 gear contact damping"];
    plot(ax, c.t, c.theta0, styles(i), Color=[0.2 0.4 0.7], LineWidth=1.4, DisplayName=names(i));
end
yline(ax, 0, ":", "target", HandleVisibility="off");
hold(ax, "off");
grid(ax, "on");
xlabel(ax, "time from the target change (s)");
ylabel(ax, "arm from its new target (deg)");
legend(ax, Location="southeast");
title(ax, "Pole placement, arm target step of 20 deg");
exportgraphics(f, file, Resolution=150);
end
