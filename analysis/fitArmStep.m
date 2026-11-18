function fit = fitArmStep(files)
%fitArmStep Fit the arm inertia and viscous friction to the step test data.
%   fit = fitArmStep reads data/2026-11-01_none_armstep_run1.mat to run6.mat
%   (arm step test R4 of 2026-11-01 with rig_step_test, pendulum tied to the
%   arm; FP-61), simulates the
%   project's motor and friction model on the recorded PWM, and fits alpha
%   (inertia seen by the motor, pendulum tied on) and b0 to the arm angle.
%   The fit uses angle, not speed: 5 ms differences of 2464 counts per turn
%   are too coarse for a 30 ms time constant. All other values come from
%   furutaParams, with Ke set per direction as P.keAsymmetry says.

arguments
    files (1,:) string = fullfile(currentProject().RootFolder, "data", "2026-11-01_none_armstep_run" + (1:6) + ".mat")
end

P = furutaParams();
Ts = 0.005;
runs = struct("name", {}, "direction", {}, "theta", {}, "duty", {});
for k = 1:numel(files)
    step = load(files(k)).step;
    runs(k).name = sprintf("run %d (%s)", step.run, extractBetween(step.source, "_run" + step.run + "_", ".csv"));
    runs(k).direction = step.direction;                     % +1 CCW, -1 CW
    runs(k).theta = (step.armCounts - step.armCounts(1))*2*pi/P.countsArm;
    runs(k).duty = step.duty;
end

start = log([P.alpha, P.b0]);
options = optimset("Display", "off", "TolX", 1e-3, "TolFun", 1e-7, "MaxFunEvals", 400);

fprintf("%-34s %12s %12s %10s\n", "run", "alpha", "b0", "rms deg");
perRun = zeros(numel(runs), 3);
for k = 1:numel(runs)
    x = fminsearch(@(x) angleError(x, runs(k), P, Ts), start, options);
    perRun(k, :) = [exp(x), rad2deg(angleError(x, runs(k), P, Ts))];
    fprintf("%-34s %12.3e %12.3e %10.2f\n", runs(k).name, perRun(k, :));
end

x = fminsearch(@(x) angleError(x, runs, P, Ts), start, options);
fit.alpha = exp(x(1));
fit.b0 = exp(x(2));
fit.J0 = fit.alpha - P.m1*P.L0^2;
fit.rmsDeg = rad2deg(angleError(x, runs, P, Ts));
fit.tau = fit.alpha/(fit.b0 + P.kB);
fit.perRun = perRun;
isCcw = [runs.direction] > 0;
fit.alphaCcw = mean(perRun(isCcw, 1));
fit.alphaCw = mean(perRun(~isCcw, 1));
fit.alphaSpread = std(perRun(:, 1));
fit.b0Spread = std(perRun(:, 2));
fit.startAlphaRmsDeg = rad2deg(angleError(log([P.alpha, P.b0]), runs, P, Ts));

fprintf("\nAll runs together: alpha %.3e kg*m^2, b0 %.3e N*m*s/rad, rms %.2f deg\n", ...
    fit.alpha, fit.b0, fit.rmsDeg);
fprintf("J0 = alpha - m1*L0^2 = %.3e kg*m^2, time constant %.1f ms\n", fit.J0, 1e3*fit.tau);
fprintf("Per run: alpha spread %.1f %%, b0 spread %.0f %%; alpha CCW %.3e, CW %.3e\n", ...
    100*fit.alphaSpread/mean(perRun(:, 1)), 100*fit.b0Spread/mean(perRun(:, 2)), ...
    fit.alphaCcw, fit.alphaCw);
fprintf("Current parameter file (alpha %.3e, b0 %.3e): rms %.2f deg\n", ...
    P.alpha, P.b0, fit.startAlphaRmsDeg);

figureHandle = figure(Name="Arm step fit", Position=[100 100 1000 600], Visible="off");
theme(figureHandle, "light");
layout = tiledlayout(figureHandle, 2, 3, TileSpacing="compact");
for k = 1:numel(runs)
    nexttile
    t = (0:numel(runs(k).theta) - 1)'*Ts;
    plot(t, rad2deg(runs(k).theta), "k", LineWidth=1.6, DisplayName="measured")
    hold on
    plot(t, rad2deg(simulateArm(fit.alpha, fit.b0, runs(k), P, Ts)), "r--", ...
        LineWidth=1.4, DisplayName="model")
    hold off
    title(runs(k).name, FontSize=9)
    xlabel("Time (s)")
    ylabel("Arm angle (deg)")
    grid on
    if k == 1
        legend(Location="best")
    end
end
title(layout, sprintf("Arm voltage steps: measured vs model (alpha %.2e kg*m^2, b0 %.1e N*m*s/rad, rms %.2f deg)", ...
    fit.alpha, fit.b0, fit.rmsDeg))
exportgraphics(figureHandle, fullfile(currentProject().RootFolder, "docs", "report", "figures", "fp61-arm-step-fit.png"), Resolution=110);
close(figureHandle);
end

function error = angleError(x, runs, P, Ts)
total = 0;
samples = 0;
for k = 1:numel(runs)
    theta = simulateArm(exp(x(1)), exp(x(2)), runs(k), P, Ts);
    total = total + sum((theta - runs(k).theta).^2);
    samples = samples + numel(theta);
end
error = sqrt(total/samples);
end

function theta = simulateArm(alpha, b0, run, P, Ts)
substeps = 10;
dt = Ts/substeps;
P.b0 = b0;
P.Ke = P.Ke*(1 - run.direction*P.keAsymmetry);   % Ke is lower CCW, higher CW
P.Kt = P.Ke;
angle = 0;
speed = 0;
theta = zeros(size(run.theta));
for k = 1:numel(theta)
    theta(k) = angle;
    voltage = 0;
    if run.duty(k) > 0
        voltage = run.direction*(P.driverGain*run.duty(k)*P.Vmax + P.driverOffset);
    end
    drive0 = motorTorque(voltage, 0, P);
    for m = 1:substeps
        friction = frictionTorques([speed; 0], drive0, P);
        speed = speed + dt*(motorTorque(voltage, speed, P) + friction(1))/alpha;
        angle = angle + dt*speed;
    end
end
end
