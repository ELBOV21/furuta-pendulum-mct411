%[text] # LQR balance controller (FP-49)
%[text] For the report: the LQR design from Bryson's rule, the gains, closed-loop poles and loop margins, the log of tuning trials on the nonlinear harness, and the robustness checks. Saves `docs/report/figures/fp49-*.png` and writes the chosen gains to `params/lqrGains.m`.
%[text] LQR picks the state feedback $ u = -K\\,x $ that minimises $ J = \\int (x^T Q\\, x + R\\, u^2)\\, dt $. $ Q $ says how much each state error costs, $ R $ how much voltage costs. The design work is choosing $ Q $ and $ R $; `lqr` does the rest.
%[text:tableOfContents]{"heading":"Contents"}
%%
%[text] ## Model and requirements
P = furutaParams();
R = controlRequirements();
sys = furutaLinearModel(P, "upright");
A = sys.A;
B = sys.B;
sysd = c2d(ss(A, B, eye(4), 0), P.Ts);
openLoopPoles = eig(A)
%%
%[text] ## Bryson's rule: weights from physical limits
%[text] Bryson's rule makes each weight the inverse square of the largest value that state or input may reach: $ Q\_{ii} = 1/x\_{i,\\max}^2 $ and $ R = 1/u\_{\\max}^2 $. A state that reaches its limit then costs as much as the voltage at its limit, so the weights are in the same currency. Each limit below has a physical reason.
%[text:table]
%[text] | State or input | Limit | Why |
%[text] | --- | --- | --- |
%[text] | $ \\theta\_0 $ | 60 deg | requirement: largest arm excursion |
%[text] | $ \\theta\_1 $ | 8 deg | requirement: largest pendulum angle after the 5 deg release |
%[text] | $ \\dot\\theta\_0 $ | 6 rad/s | the arm's no-load speed at 6 V: $ k\_U \\cdot 6 / k\_B $ |
%[text] | $ \\dot\\theta\_1 $ | 3 rad/s | the capture region: the fastest swing the balance law must catch |
%[text] | $ u $ | 6 V | requirement: half the supply |
%[text:table]
armSpeedAt6V = P.kU*6/P.kB
bryson = struct(theta0=deg2rad(60), theta1=deg2rad(8), dtheta0=6, dtheta1=3, u=6);
[K, Q, Rw] = designLqr(bryson, P);
Q
Rw
K
%%
%[text] ## Closed-loop poles
%[text] `lqrd` designs the gain for the 5 ms controller directly, so the closed loop is $ A\_d - B\_d K $. Its eigenvalues $ z $ map to continuous-time poles by $ s = \\ln z / T\_s $, which are easier to read. All must lie in the left half-plane (equivalently $ |z| \< 1 $).
zPoles = eig(sysd.A - sysd.B*K);
closedLoopPoles = log(zPoles)/P.Ts
insideUnitCircle = all(abs(zPoles) < 1)
%%
%[text] ## Loop margins
%[text] Break the loop at the plant input: the loop transfer function is $ L(z) = K (zI - A\_d)^{-1} B\_d $. Because the open loop is unstable, the gain margin is an interval: the loop stays stable only while the gain stays between a lower and an upper limit. LQR guarantees, in continuous time, a gain margin from 0.5 to infinity and at least 60 deg of phase margin; sampling and the velocity filter eat into that.
loopMargins = allmargin(ss(sysd.A, sysd.B, K, 0, P.Ts))
%%
%[text] ## The voltage at release
%[text] At the release the state is $ x\_0 = [0;\\ 5^\\circ;\\ 0;\\ 0] $, so the first command is $ u(0) = -K\_2 \\cdot 5^\\circ $. It must stay below 6 V, which caps $ |K\_2| $ near 69 V/rad: a harder pendulum weight cannot be bought at this disturbance.
voltageAtRelease = abs(K(2))*R.disturbanceTheta1
%%
%[text] ## First try on the nonlinear harness
%[text] The standard disturbance on `FurutaPlantAnalytic` with every effect of FP-46: 5 ms sampling, encoder counts, velocity filter, driver limit and loss, and the arm's stick-slip friction.
G = struct(K=K, uc=0, uSmooth=0.2);
firstTry = checkRequirements(runScenario("disturbance", Law=ControlLaw.Lqr, Gains=G))
%%
%[text] ## Why the first try fails: the arm sticks
%[text] Every time the balancing arm reverses, its friction holds it until the torque reaches the breakaway value. In volts that is about $ T\_{s0}/k\_U + V\_b $, far more than the few tenths of a volt the LQR asks for near upright. The arm stays stuck, the pendulum drifts, and the controller hunts in a small limit cycle. Friction compensation adds a fixed voltage $ u\_c $ in the direction the state feedback already pushes: $ u = v + u\_c \\tanh(v/u\_s) $ with $ v = -K(x - x\_{\\mathrm{ref}}) $ (`models/controllers/lqrLaw.m`). Note that $ u\_c $ adds to the voltage at release.
breakawayVoltage = P.Ts0/P.kU + P.Vb
runningFrictionVoltage = P.Tc0/P.kU + P.Vb
%%
%[text] ## Tuning log
%[text] Each row is one trial: the Bryson limits (deg, rad/s, V) and the compensation. **Add a row for every trial you make, keep the failed ones**: the log is part of the report. The script runs every row on the nonlinear harness and measures it against the requirements.
trials = [ ...
    % theta0  theta1  dtheta0  dtheta1  uMax   uc     uSmooth
      60      8       6        3        6      0      0.2    % 1: Bryson limits from the requirements
      60      8       6        3        6      1.0    0.2    % 2: add friction compensation
    ];
trialLog = runTrials(trials, P)
%%
%[text] ## Chosen design
chosen = 2;
c = trials(chosen, :);
G = struct(K=designLqr(limitsFrom(c), P), uc=c(6), uSmooth=c(7))
result = checkRequirements(runScenario("disturbance", Law=ControlLaw.Lqr, Gains=G, StopTime=6))
%%
%[text] ## Robustness
%[text] The chosen gains against conditions the design did not assume. The plant parameters move by their measured spread (`docs/report/tables/fp61-identified-parameters.csv`): the arm inertia by 2 standard deviations (±9 %), the arm friction $ b\_0 $ by its spread (±15 %); the pendulum bearing friction doubles (wear, dust). Then the Simscape plant, an ideal rig without sensor and driver effects, and the corners of the capture region the supervisor hands over ($ |\\theta\_1| = 20^\\circ $, $ |\\dot\\theta\_1| = 3 $ rad/s).
robustness = runRobustness(G, P, R)
%%
%[text] ## Response to the standard disturbance
out = runScenario("disturbance", Law=ControlLaw.Lqr, Gains=G, StopTime=6);
tiledlayout(3, 1, TileSpacing="compact");
nexttile
plot(out.tPlant, rad2deg(out.x(:, 2)), LineWidth=1.3)
yline(rad2deg(R.settlingBand)*[-1 1], ":", HandleVisibility="off")
grid on
ylabel("\theta_1 (deg)")
title("LQR, standard disturbance: released 5° from upright")
nexttile
plot(out.tPlant, rad2deg(out.x(:, 1)), LineWidth=1.3)
yline(rad2deg(R.armReturnBand)*[-1 1], ":", HandleVisibility="off")
grid on
ylabel("\theta_0 (deg)")
nexttile
stairs(out.t, out.u, LineWidth=1.1)
yline(R.maxVoltage*[-1 1], ":", HandleVisibility="off")
grid on
ylabel("u (V)")
xlabel("Time (s)")
theme(gcf, "light")
exportgraphics(gcf, fullfile(currentProject().RootFolder, "docs", "report", "figures", "fp49-lqr-disturbance.png"), Resolution=150)
%%
%[text] ## Save the gains
%[text] Writes `params/lqrGains.m`, which `LqrController.slx` loads, but only when the chosen design passes every requirement and stays balanced in every robustness case.
if all(result.pass) && all(robustness.balanced)
    writeGains(G, chosen, trials(chosen, :))
    saved = "params/lqrGains.m written with trial " + chosen
else
    saved = "not saved: trial " + chosen + " does not pass yet"
end
%%
%[text] ## Conclusion
%[text] *Write here: which design you chose, why, which requirements are tight, and what to watch on the rig.*
%%
%[text] ## Local functions
function [K, Q, Rw] = designLqr(limits, P)
% Bryson weights from the limits; lqrd gives the gain for the 5 ms controller
% that minimises the continuous cost.
Q = diag(1./[limits.theta0, limits.theta1, limits.dtheta0, limits.dtheta1].^2);
Rw = 1/limits.u^2;
sys = furutaLinearModel(P, "upright");
K = lqrd(sys.A, sys.B, Q, Rw, P.Ts);
end
function limits = limitsFrom(row)
limits = struct(theta0=deg2rad(row(1)), theta1=deg2rad(row(2)), dtheta0=row(3), dtheta1=row(4), u=row(5));
end
function T = runTrials(trials, P)
rows = cell(size(trials, 1), 1);
for k = 1:size(trials, 1)
    G = struct(K=designLqr(limitsFrom(trials(k, :)), P), uc=trials(k, 6), uSmooth=trials(k, 7));
    c = checkRequirements(runScenario("disturbance", Law=ControlLaw.Lqr, Gains=G, StopTime=6));
    rows{k} = [k, trials(k, :), G.K(2), c.value', sum(c.pass)];
end
T = array2table(vertcat(rows{:}), VariableNames=["trial", "theta0Lim", "theta1Lim", "dtheta0Lim", ...
    "dtheta1Lim", "uMax", "uc", "uSmooth", "K2", "maxTheta1", "settle", "overshootPct", "maxTheta0", ...
    "armReturn", "maxU", "theta1Rms", "theta0Settled", "passed"]);
end
function T = runRobustness(G, P, R)
% plant variations from the measured spread (FP-61): J0 +-4.3 % (2 sd), b0 +-15 %
heavyArm = P; heavyArm.J0 = 1.09*P.J0;
lightArm = P; lightArm.J0 = 0.91*P.J0;
moreArmFriction = P; moreArmFriction.b0 = 1.15*P.b0;
lessArmFriction = P; lessArmFriction.b0 = 0.85*P.b0;
wornBearing = P; wornBearing.b1 = 2*P.b1; wornBearing.Tc1 = 2*P.Tc1;
cases = { ...
    "nominal",                 {}
    "arm inertia +9 %",        {"PlantP", heavyArm}
    "arm inertia -9 %",        {"PlantP", lightArm}
    "arm friction +15 %",      {"PlantP", moreArmFriction}
    "arm friction -15 %",      {"PlantP", lessArmFriction}
    "pendulum friction x 2",   {"PlantP", wornBearing}
    "Simscape plant",          {"Plant", "simscape"}
    "ideal rig",               {"Quantisation", false, "Driver", false, "StickSlip", false}
    "capture +20 deg, +3 rad/s", {"x0", [0; R.captureTheta1; 0; R.captureDtheta1]}
    "capture +20 deg, -3 rad/s", {"x0", [0; R.captureTheta1; 0; -R.captureDtheta1]}};
rows = cell(size(cases, 1), 1);
for k = 1:size(cases, 1)
    out = runScenario("disturbance", cases{k, 2}{:}, Law=ControlLaw.Lqr, Gains=G, StopTime=6);
    c = checkRequirements(out);
    balanced = abs(out.x(end, 2)) < R.settlingBand && all(out.mode(out.t > 1) == ControlMode.Stabilize);
    rows{k} = {cases{k, 1}, balanced, c.value(1), c.value(2), c.value(6), c.value(7), sum(c.pass)};
end
T = cell2table(vertcat(rows{:}), VariableNames=["case", "balanced", "maxTheta1", "settle", "maxU", "theta1Rms", "passed"]);
end
function writeGains(G, chosen, row)
file = fullfile(currentProject().RootFolder, "params", "lqrGains.m");
lines = [ ...
    "function G = lqrGains()"
    "%lqrGains Gains of the LQR balance law (models/controllers/lqrLaw.m)."
    "%   Written by analysis/lqrDesign.m, trial " + chosen + ": Bryson limits theta0 " + row(1) + ...
    " deg, theta1 " + row(2) + " deg, dtheta0 " + row(3) + " rad/s, dtheta1 " + row(4) + " rad/s, u " + row(5) + " V."
    "%   Do not edit by hand: change the trial in the design script and run it."
    "G.K = " + mat2str(G.K, 6) + ";   % V/rad, V/rad, V/(rad/s), V/(rad/s)"
    "G.uc = " + G.uc + ";   % V, friction compensation"
    "G.uSmooth = " + G.uSmooth + ";   % V, smoothing of the compensation sign"
    "end"];
writelines(lines, file);
end

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
