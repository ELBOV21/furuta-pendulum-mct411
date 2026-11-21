function T = identifiedParameters()
%identifiedParameters The FP-61 table: every identified rig parameter with its method, data and spread.
%   T = identifiedParameters() re-runs the fits on the files in data/ and
%   returns one row per parameter: the fitted value, the value in
%   furutaParams, the spread, the method and the data files. Writes
%   docs/report/tables/fp61-identified-parameters.csv.
%     Motor          fitMotorParams: steady-speed sweep and stall test, 2026-10-22
%     Dead zone      the M3 log, 2026-10-22
%     Arm            fitArmStep: six voltage steps with the pendulum tied on, 2026-11-01
%     Pendulum       fitFreeSwing + fitSwingFriction: three free swings, 2026-11-18
%   Lengths and masses were measured with a ruler and a scale; they have no
%   data file.

P = furutaParams();
data = "data/";
motorFiles = data + "2026-10-22_none_motorsteady_run1.mat, " + data + "2026-10-22_none_motorstall_run1.mat";
armFiles = data + "2026-11-01_none_armstep_run1.mat to run6.mat";
swingFiles = data + "2026-11-18_none_freeswing_run6.mat to run8.mat";

% motor
M = fitMotorParams();
close all
keSpread = 100*abs(diff(M.byDir.Ke))/2/M.Ke;
tcSpread = 100*abs(diff(M.byDir.Tc))/2/M.Tc;

% dead zone: duty that starts the motor from rest, per direction
deadZone = load(fullfile(currentProject().RootFolder, data, "2026-10-22_none_motordeadzone_run1.mat")).test.data;
startDuty = deadZone.duty(deadZone.event == "start");
% breakaway torque: the start voltage less the brush drop, through kU
breakaway = M.kU*(mean(startDuty)*P.Vmax*P.driverGain + P.driverOffset - M.Vb);

% arm
A = fitArmStep();

% pendulum
root = currentProject().RootFolder;
swings = zeros(3, 3);
for k = 1:3
    swing = load(fullfile(root, data, "2026-11-18_none_freeswing_run" + (5 + k) + ".mat")).swing;
    r = fitFreeSwing(swing.t, swing.theta, P);
    friction = fitSwingFriction(r, P);
    swings(k, :) = [r.beta, friction];
end
spread = @(v) 100*std(v)/mean(v);

rows = {
    % name, unit, fitted, in params, spread %, spread meaning, method, data
    "Rm", "ohm", M.Rm, P.Rm, 100*M.RmStdErr/M.Rm, "standard error", "steady speed + stall, least squares (fitMotorParams)", motorFiles
    "Ke = Kt", "V*s/rad", M.Ke, P.Ke, keSpread, "half the CW/CCW difference", "same fit, mean of the directions", motorFiles
    "Vb", "V", M.Vb, P.Vb, NaN, "", "same fit, brush drop", motorFiles
    "Tc0", "N*m", M.Tc, P.Tc0, tcSpread, "half the CW/CCW difference", "same fit, running friction at the output", motorFiles
    "dutyStart", "-", mean(startDuty), P.dutyStart, NaN, "", "duty raised until the shaft turned, both directions", data + "2026-10-22_none_motordeadzone_run1.mat"
    "Ts0", "N*m", breakaway, P.Ts0, NaN, "", "breakaway: kU*(start voltage - Vb)", data + "2026-10-22_none_motordeadzone_run1.mat"
    "alpha", "kg*m^2", A.alpha, P.alpha, 100*A.alphaSpread/mean(A.perRun(:, 1)), "standard deviation over 6 runs", "simulated arm angle fitted to 6 voltage steps (fitArmStep)", armFiles
    "J0", "kg*m^2", A.J0, P.J0, 100*A.alphaSpread/mean(A.perRun(:, 1)), "as alpha", "alpha - m1*L0^2", armFiles
    "b0", "N*m*s/rad", A.b0, P.b0, 100*A.b0Spread/mean(A.perRun(:, 2)), "standard deviation over 6 runs", "same fit", armFiles
    "beta", "kg*m^2", mean(swings(:, 1)), P.beta, spread(swings(:, 1)), "standard deviation over 3 runs", "period of each free-swing cycle (fitFreeSwing)", swingFiles
    "J1", "kg*m^2", mean(swings(:, 1)) - P.m1*P.l1^2, P.J1, 100*std(swings(:, 1))/(mean(swings(:, 1)) - P.m1*P.l1^2), "from the beta spread", "beta - m1*l1^2", swingFiles
    "Tc1", "N*m", mean(swings(:, 2)), P.Tc1, spread(swings(:, 2)), "standard deviation over 3 runs", "simulated decay fitted to the swing (fitSwingFriction)", swingFiles
    "b1", "N*m*s/rad", mean(swings(:, 3)), P.b1, spread(swings(:, 3)), "standard deviation over 3 runs", "same fit", swingFiles
    "m1", "kg", NaN, P.m1, NaN, "", "kitchen scale: printed part 7 g + coin 8 g", "none"
    "L0", "m", NaN, P.L0, NaN, "", "ruler, motor axis to pendulum joint", "none"
    "l1", "m", NaN, P.l1, NaN, "", "CAD 61.2 mm, agreed 61 mm", "hardware/cad"
    };
T = cell2table(rows, VariableNames=["parameter", "unit", "fitted", "inParams", "spreadPercent", ...
    "spreadMeaning", "method", "data"]);
writetable(T, fullfile(root, "docs", "report", "tables", "fp61-identified-parameters.csv"));
end
