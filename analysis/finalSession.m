function result = finalSession(opts)
%finalSession The rig results of the final session, 15 Dec 2026 (FP-93, report section 9.5).
%   result = finalSession() reads the session's holds, releases and pushes
%   (the velocity filter build, MAX VOLTAGE 11 V) and returns three tables:
%     hold     per law: the longest stretch of balancing (from 2 s after the
%              catch, at most 30 s): pendulum spread, voltage, time at the
%              limit, chatter frequency, arm range, and the "chatter level"
%              L, the 99th percentile of |theta1|
%     release  per run: the 5-12 deg releases, with benchmarkMetrics and the
%              time to settle into the chatter
%     push     per tap: peak lean, the arm's excursion, the time to settle
%              into the chatter
%   It writes docs/report/tables/final-*.csv and docs/report/figures/final-*.png.
%
%   Why "settle into the chatter": on the rig the pendulum never stays inside
%   the protocol's 1 deg band, because the gear play keeps it chattering at
%   about 3 deg rms (section 10 of the report). The usable settling time is
%   the time after which |theta1| stays below the law's own holding level L
%   (its 99th percentile while holding undisturbed) for 1 s.
%
%   Name-value options:
%     Write  false to skip the files (default true)

arguments
    opts.Write (1,1) logical = true
end

root = currentProject().RootFolder;
laws = ["Pid", "PolePlacement", "Lqr"];
names = struct(Pid="PID", PolePlacement="Pole placement", Lqr="LQR");
holdFiles = ["2026-12-15_pid_hold_pid_run1", "2026-12-15_poleplacement_hold_PP_run1", "2026-12-15_lqr_hold_LQR_run1"];
releaseFiles = ["pid_release_PID", "poleplacement_release_PP", "lqr_release_LQR"];
pushFiles = ["2026-12-15_pid_Push_PID_run3", "2026-12-15_poleplacement_Push_PP_run2", "2026-12-15_lqr_Push_LQR_run2"];

%% Holding
hold = table();
level = struct();
for k = 1:3
    r = loadHardwareRun(holdFiles(k) + ".mat");
    [from, to] = longestHold(r);
    s = holdStats(r, from, to);
    level.(laws(k)) = s.levelDeg;
    hold = [hold; [table(laws(k), holdFiles(k), VariableNames=["law", "file"]), struct2table(s)]]; %#ok<AGROW>
end

%% Releases
release = table();
traces = struct();
for k = 1:3
    files = dir(fullfile(root, "data", "2026-12-15_" + releaseFiles(k) + "_*_run1.mat"));
    traces.(laws(k)) = {};
    for f = string({files.name})
        r = loadHardwareRun(f);
        m = benchmarkMetrics(r, "release");
        t = r.t - m.startS;
        th1 = rad2deg(wrapToPi(r.x(:, 2)));
        th0 = rad2deg(r.x(:, 1));
        in = t >= 0 & t <= 5;
        row = table(laws(k), f, th1(find(t >= 0, 1)), m.maxDeviation, m.riseTimeS, m.peakTimeS, m.overshootPct, ...
            settleIntoChatter(t(in), th1(in), level.(laws(k))), m.IAE, rms(th1(t >= 1 & t <= 5)), ...
            max(abs(th0(in) - th0(find(in, 1)))), m.uPeakV, m.uRmsV, ...
            VariableNames=["law", "file", "startDeg", "maxDevDeg", "riseS", "peakS", "overshootPct", ...
            "settleS", "IAE", "rmsAfter1sDeg", "armMoveDeg", "uPeakV", "uRmsV"]);
        release = [release; row]; %#ok<AGROW>
        traces.(laws(k)){end + 1} = [t(t >= -0.5 & t <= 3), th1(t >= -0.5 & t <= 3)];
    end
end

%% Pushes
push = table();
pushTraces = struct();
for k = 1:3
    r = loadHardwareRun(pushFiles(k) + ".mat");
    t = r.t;
    th1 = rad2deg(wrapToPi(r.x(:, 2)));
    th0 = rad2deg(r.x(:, 1));
    pushTraces.(laws(k)) = [t th1];
    % a tap: a lean above 6 deg (the chatter peaks at about 7-9 deg, a tap is a single larger swing), at least 2 s apart
    [pk, at] = findpeaks(abs(th1), t, MinPeakHeight=6, MinPeakDistance=2);
    for j = 1:numel(pk)
        after = t >= at(j) & t <= at(j) + 3;
        before = find(t >= at(j) - 0.5, 1);
        push = [push; table(laws(k), pushFiles(k), j, at(j), pk(j), ...
            settleIntoChatter(t(after) - at(j), th1(after), level.(laws(k))), ...
            max(abs(th0(after) - th0(before))), max(abs(r.hardware.uMotor(after))), ...
            VariableNames=["law", "file", "tap", "atS", "peakDeg", "settleS", "armMoveDeg", "uPeakV"])]; %#ok<AGROW>
    end
end

result = struct(hold=hold, release=release, push=push, level=level);

if opts.Write
    tables = fullfile(root, "docs", "report", "tables");
    figures = fullfile(root, "docs", "report", "figures");
    writetable(hold, fullfile(tables, "final-hold.csv"));
    writetable(release, fullfile(tables, "final-release.csv"));
    writetable(push, fullfile(tables, "final-push.csv"));
    plotReleases(traces, level, laws, names, fullfile(figures, "final-release.png"));
    plotPushes(pushTraces, level, laws, names, fullfile(figures, "final-push.png"));
end
end

%% Measures
function [from, to] = longestHold(r)
% the longest stretch in Stabilize with the pendulum within 30 deg: from 2 s after its start, at most 30 s
on = double(r.mode) == 2 & abs(rad2deg(wrapToPi(r.x(:, 2)))) < 30;
d = diff([0; on; 0]);
starts = find(d == 1);
stops = find(d == -1) - 1;
[~, j] = max(r.t(stops) - r.t(starts));
from = r.t(starts(j)) + 2;
to = min(r.t(stops(j)), from + 30);
end

function s = holdStats(r, from, to)
k = r.t >= from & r.t <= to;
t = r.t(k);
th1 = rad2deg(wrapToPi(r.x(k, 2)));
th0 = rad2deg(r.x(k, 1));
u = r.hardware.uMotor(k);
limit = min(max(r.hardware.maxVoltage, [], "omitnan"), furutaParams().uLimit);
s = struct(fromS=from, durationS=to - from, pendRmsDeg=rms(th1 - mean(th1)), pendMeanDeg=mean(th1), ...
    pendMaxDeg=max(abs(th1)), levelDeg=prctile(abs(th1), 99), uRmsV=rms(u), ...
    satPct=100 * metrics.saturation(t, u, limit), chatterHz=chatterHz(t, th1), ...
    armRangeDeg=max(th0) - min(th0));
end

function at = settleIntoChatter(t, e, level)
% the first time after which |e| stays below the holding level for 1 s; Inf if never within the window
inside = abs(e(:)) <= level;
t = t(:);
for i = find(inside)'
    stay = t >= t(i) & t <= t(i) + 1;
    if t(end) >= t(i) + 1 && all(inside(stay))
        at = t(i) - t(1);
        return
    end
end
at = Inf;
end

function f0 = chatterHz(t, th1)
% the largest peak of the Welch spectrum between 3 and 30 Hz, on a uniform 5 ms grid
[t, i] = unique(t);
tt = (t(1):0.005:t(end))';
y = detrend(interp1(t, th1(i), tt));
[p, f] = pwelch(y, hann(512), 256, 1024, 200);
band = f >= 3 & f <= 30;
fb = f(band);
[~, j] = max(p(band));
f0 = fb(j);
end

%% Figures
function plotReleases(traces, level, laws, names, file)
f = figure(Visible="off", Position=[100 100 1200 360]);
theme(f, "light");                     % for the printed report, whatever MATLAB's own theme
tl = tiledlayout(f, 1, 3, TileSpacing="compact");
for k = 1:3
    ax = nexttile(tl);
    hold(ax, "on");
    L = level.(laws(k));
    patch(ax, [-0.5 3 3 -0.5], [-L -L L L], [0.85 0.93 0.85], EdgeColor="none", DisplayName="holding level");
    for c = traces.(laws(k))
        plot(ax, c{1}(:, 1), c{1}(:, 2), LineWidth=1);
    end
    xline(ax, 0, "k:");
    grid(ax, "on");
    xlim(ax, [-0.5 3]);
    ylim(ax, [-15 15]);
    title(ax, names.(laws(k)) + sprintf(" (holding level %.1f°)", L));
    xlabel(ax, "time from release (s)");
    if k == 1, ylabel(ax, "pendulum from upright (deg)"); end
end
title(tl, "Rig, 15 Dec: releases from 5–12°, three per law. Green: the law's own chatter while holding");
exportgraphics(f, file, Resolution=150);
close(f);
end

function plotPushes(traces, level, laws, names, file)
f = figure(Visible="off", Position=[100 100 1200 650]);
theme(f, "light");
tl = tiledlayout(f, 3, 1, TileSpacing="compact");
for k = 1:3
    ax = nexttile(tl);
    hold(ax, "on");
    tr = traces.(laws(k));
    L = level.(laws(k));
    patch(ax, [tr(1, 1) tr(end, 1) tr(end, 1) tr(1, 1)], [-L -L L L], [0.85 0.93 0.85], EdgeColor="none");
    plot(ax, tr(:, 1), tr(:, 2), Color=[0.1 0.4 0.8]);
    grid(ax, "on");
    ylim(ax, [-15 15]);
    ylabel(ax, "deg");
    title(ax, names.(laws(k)));
end
xlabel(tl, "time (s)");
title(tl, "Rig, 15 Dec: pendulum during the pushes (4-5 taps per run). Green: the law's own chatter while holding");
exportgraphics(f, file, Resolution=150);
close(f);
end
