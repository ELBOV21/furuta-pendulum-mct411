function T = velocityCutoffSweep(cutoffs, runs, spread)
%velocityCutoffSweep LQR on the realistic harness for each velocity filter cutoff (FP-72).
%   T = velocityCutoffSweep(cutoffs, runs, spread) runs the standard
%   disturbance (runScenario, encoder counts, driver, stick-slip) with the
%   controller's P.velocityCutoff set to each cutoff (Hz; Inf for no
%   filter), on `runs` copies of the LQR gains each perturbed by a relative
%   `spread`: stick-slip makes a single run a lottery (FP-49). T has one row
%   per cutoff: the fraction of runs passing all requirements
%   (checkRequirements), the worst overshoot, largest voltage and theta1 rms
%   once settled, and the median voltage chatter (rms change of u from one
%   step to the next once settled, t > 3 s): what the encoder counts make
%   the motor do through the velocity estimate.

arguments
    cutoffs double {mustBePositive}
    runs (1,1) double {mustBeInteger, mustBePositive} = 5
    spread (1,1) double {mustBeNonnegative} = 0.001
end

P = furutaParams();
G0 = lqrGains();
rows = zeros(numel(cutoffs), 6);
for k = 1:numel(cutoffs)
    Pk = P;
    Pk.velocityCutoff = cutoffs(k);
    rng(11);                           % the same perturbations for every cutoff
    values = zeros(runs, 8);
    passed = false(runs, 1);
    chatter = zeros(runs, 1);
    for j = 1:runs
        G = G0;
        G.K = G0.K.*(1 + spread*randn(1, 4));
        out = runScenario("disturbance", Gains=G, ControllerP=Pk, StopTime=6);
        c = checkRequirements(out);
        values(j, :) = c.value';
        passed(j) = all(c.pass);
        settled = out.t > 3;
        chatter(j) = rms(diff(out.u(settled)));
    end
    rows(k, :) = [cutoffs(k), mean(passed), max(values(:, 3)), max(values(:, 6)), ...
        max(values(:, 7)), median(chatter)];
end
T = array2table(rows, VariableNames=["cutoffHz", "passFraction", "worstOvershootPct", ...
    "largestU", "worstTheta1RmsDeg", "chatterV"]);
end
