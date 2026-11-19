function result = hardwareSignCheck(file)
%hardwareSignCheck Sign check of the first hardware run with the motor off (FP-71).
%   result = hardwareSignCheck() reads data/2026-11-20_lqr_motoroff_run1.mat:
%   FurutaHardware on the ESP32 with the motor output forced to zero, the
%   arm turned by hand and the pendulum held near upright and leaned. While
%   the supervisor is in Stabilize, the LQR voltage must have the sign of the
%   pendulum lean (u is about -K2*theta1 with K2 < 0). Returns the numbers
%   and saves docs/report/figures/fp71-sign-check.png.

arguments
    file (1,1) string = fullfile(currentProject().RootFolder, "data", "2026-11-20_lqr_motoroff_run1.mat")
end

run = load(file).run;
stabilize = run.mode == double(ControlMode.Stabilize) & abs(run.theta1) < deg2rad(20);
lean = run.theta1(stabilize);
u = run.uRequest(stabilize);
c = corrcoef(lean, u);
fit = polyfit(lean, u, 1);
positive = lean > deg2rad(3);
negative = lean < -deg2rad(3);
result = struct(duration=run.t(end), failedReads=run.failedReads, peakGapUs=run.peakGapUs, ...
    armRangeDeg=rad2deg([min(run.theta0), max(run.theta0)]), stabilizeSeconds=run.Ts*nnz(run.mode == double(ControlMode.Stabilize)), ...
    correlation=c(1, 2), slopeVoltsPerRad=fit(1), lqrSlope=-run.gains.K(2), ...
    sameSignWhenPositive=mean(u(positive) > 0), sameSignWhenNegative=mean(u(negative) < 0));

figureHandle = figure(Visible="off", Position=[100 100 900 380]);
theme(figureHandle, "light");
tiledlayout(figureHandle, 1, 2, TileSpacing="compact");
nexttile
% the longest Stabilize episode, with a second either side
starts = find(diff([0; stabilize]) == 1);
ends = find(diff([stabilize; 0]) == -1);
[~, longest] = max(ends - starts);
second = round(1/run.Ts);
window = max(1, starts(longest) - second):min(numel(run.t), ends(longest) + second);
yyaxis left
plot(run.t(window) - run.t(window(1)), rad2deg(run.theta1(window)), LineWidth=1.3)
ylabel("\theta_1 (deg)")
yyaxis right
plot(run.t(window) - run.t(window(1)), run.uRequest(window), LineWidth=1)
ylabel("LQR voltage (V), not applied")
xlabel("Time (s)")
grid on
title("Pendulum held near upright and leaned by hand")
nexttile
plot(rad2deg(lean), u, ".", MarkerSize=4, DisplayName="measured")
hold on
x = linspace(-20, 20, 2);
plot(x, result.lqrSlope*deg2rad(x), "k--", LineWidth=1.2, DisplayName="-K_2 \theta_1")
hold off
grid on
xlabel("\theta_1 (deg)")
ylabel("LQR voltage (V)")
legend(Location="northwest")
title(sprintf("Stabilize: correlation %+.2f, same sign %.0f %% / %.0f %%", result.correlation, ...
    100*result.sameSignWhenPositive, 100*result.sameSignWhenNegative))
exportgraphics(figureHandle, fullfile(currentProject().RootFolder, "docs", "report", "figures", "fp71-sign-check.png"), Resolution=150);
close(figureHandle);
end
