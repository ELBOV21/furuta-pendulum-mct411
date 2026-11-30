%[text] # State observer for the balance laws (FP-108)
%[text] For the report: why an observer, its design, and what it does in simulation on the plant with 4° of gear play. Writes `params/observerGains.m`, `docs/report/tables/fp108-observer.csv` and `docs/report/figures/fp108-observer.png`. Takes about 2 minutes.
%[text] The controller takes its velocities from filtered differences of the angles (30 Hz). On the rig the pendulum chatters at 11 Hz and the voltage is 7 V rms: the gear play lets the arm encoder, on the motor side, run ahead of the arm. A steady-state Kalman filter weighs the model against the angles; here it trusts the arm encoder only to within the play, and looks one step ahead.
P = furutaParams();
%%
%[text] ## The design
%[text] Unknown voltage of 0.5 V (friction, driver), unknown velocity changes of 0.02 rad/s per step, an arm reading within 0.5° (the play), one step of prediction. Chosen among 96 designs in 13 plants the observer does not know (masses, motor constant, friction, play, offset, sensor lag), for the least voltage with the arm within 60°; a design that trusts the model fully used less voltage but let the arm run to 140°, and its arm estimate was 5 to 8° off on the recorded rig runs.
design = struct(uNoise=0.5, accNoise=0.02, armPlay=deg2rad(0.5), n=1);
E = observerDesignGains(design, P);
observerPoles = log(eig(E.Ad - E.L*E.C*E.Ad))/P.Ts
writeGains(E, design);
%%
%[text] ## Holding for 20 s: filter against observer
%[text] The rig's gains on the harness with 4° of play, with the pendulum zero right and 1.2° off.
on = E;
on.enabled = 1;
[T, example] = compareHold(E, on)
writetable(T, fullfile(currentProject().RootFolder, "docs", "report", "tables", "fp108-observer.csv"));
%%
%[text] ## Figure
tiledlayout(2, 1, TileSpacing="compact");
set(gcf, Theme="light");
labels = ["filter (now)", "observer"];
colours = [0.5 0.5 0.5; 0 0.45 0.74];
nexttile
hold on
for k = 1:2
    in = example{k}.tPlant > 10 & example{k}.tPlant < 12;
    plot(example{k}.tPlant(in), rad2deg(example{k}.x(in, 2)), Color=colours(k, :), LineWidth=1.2, DisplayName=labels(k));
end
hold off
grid on
ylabel("pendulum (deg)")
legend(Location="northeastoutside")
title("LQR with the rig's gains, 4° gear play (simulation)")
nexttile
hold on
for k = 1:2
    in = example{k}.t > 10 & example{k}.t < 12;
    stairs(example{k}.t(in), example{k}.u(in), Color=colours(k, :), LineWidth=1.2);
end
hold off
grid on
ylabel("voltage (V)")
xlabel("time (s)")
exportgraphics(gcf, fullfile(currentProject().RootFolder, "docs", "report", "figures", "fp108-observer.png"), Resolution=150)
%%
%[text] ## Limits
%[text] - Simulation only until it has run on the rig; `rigBuild(Observer=true)` builds it in.
%[text] - The arm swings further when the pendulum zero is off, and the plant model has no sensor lag.
%[text] - The supervisor, safety gate, software trip and logs keep the measured estimate. \
%%
%[text] ## Local functions
function [T, example] = compareHold(off, on)
Pp = furutaParams();
Pp.backlash = deg2rad(4);
previous = gainSet("rig");
restore = onCleanup(@() gainSet(previous));
R = controlRequirements();
T = table();
example = cell(1, 2);
for law = [ControlLaw.Pid, ControlLaw.PolePlacement, ControlLaw.Lqr]
    name = string(law);
    G = feval(lower(extractBefore(name, 2)) + extractAfter(name, 1) + "Gains");
    for offset = [0 -1.2]
        designs = {off, on};
        for k = 1:2
            out = runScenario("disturbance", Law=law, Gains=G, Backlash=true, PlantP=Pp, Observer=designs{k}, ...
                Theta1Offset=deg2rad(offset), StopTime=20, x0=[0; deg2rad(2); 0; 0], ...
                Requirements=struct(captureTheta1=R.captureTheta1, captureDtheta1=R.captureDtheta1));
            in = out.tPlant > 5;
            estimator = ["filter", "observer"];
            T = [T; table(name, estimator(k), offset, all(out.mode(out.t > 0.5) == ControlMode.Stabilize), ...
                rms(rad2deg(out.x(in, 2))), rms(out.u(out.t > 5)), max(abs(rad2deg(out.x(:, 1)))), ...
                100*mean(out.saturated(out.t > 5)), VariableNames=["law", "estimator", "offsetDeg", "held", ...
                "pendulumRmsDeg", "uRmsV", "armMaxDeg", "saturatedPct"])]; %#ok<AGROW>
            if law == ControlLaw.Lqr && offset == 0
                example{k} = out;
            end
        end
    end
end
end
function writeGains(E, design)
file = fullfile(currentProject().RootFolder, "params", "observerGains.m");
m = @(name, units) sprintf("E.%s = %s;%s", name, mat2str(E.(name), 9), units);
lines = ["function E = observerGains()"
    "%observerGains The state observer of the balance laws (models/supervisor/observerStep.m, FP-108)."
    sprintf("%%   Written by analysis/observerDesign.m: %g V, %g rad/s and %.3g deg of noise, %d step(s) ahead.", ...
        design.uNoise, design.accNoise, rad2deg(design.armPlay), design.n)
    "%   Do not edit by hand: change the design in the script and run it."
    "E.enabled = 0;"
    m("Ad", "")
    m("Bd", "")
    m("C", "")
    m("L", "   % current observer gain")
    m("n", "   % steps predicted ahead")
    m("enter", "   % rad, the observer starts inside this tilt")
    m("exit", "   % rad, and stops outside this one")
    "if gainSet() == ""rig"" && observerChoice()"
    "    E.enabled = 1;   % rigBuild(Observer=true)"
    "end"
    "end"];
writelines(lines, file);
end

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
