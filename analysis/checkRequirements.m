function result = checkRequirements(out, R)
%checkRequirements Measure a disturbance run against the control requirements.
%   result = checkRequirements(out) takes the output of runScenario (the
%   standard disturbance, normally) and returns a table with one row per
%   requirement of docs/requirements.md: the measured value, the limit and
%   whether it passes. Angles in deg, times in s, voltage in V.
%   result = checkRequirements(out, R) uses requirements R instead of
%   controlRequirements().
%
%   The pendulum and arm values come from the true plant state (out.x), not
%   the controller's estimate: the requirement is on the rig, not on what
%   the sensors report. "Once settled" is the last second of the run, so
%   run at least 5 s.
%
%   A first set for the controller tickets (FP-47, FP-48, FP-49). The full
%   metric library (IAE, ISE, ITAE, rise time, ...) is FP-87.

arguments
    out (1,1) struct
    R (1,1) struct = controlRequirements()
end

t = out.tPlant;
theta0 = out.x(:, 1);
theta1 = out.x(:, 2);
start = theta1(1);
steady = t >= t(end) - 1;

name = [ ...
    "largest |theta1|"
    "theta1 settling time into the band"
    "theta1 overshoot past 0"
    "largest |theta0|"
    "arm return time into the band"
    "largest |u|"
    "theta1 rms once settled"
    "|theta0| once settled"];
unit = ["deg"; "s"; "%"; "deg"; "s"; "V"; "deg"; "deg"];
value = [ ...
    rad2deg(max(abs(theta1)))
    lastTimeOutside(t, theta1, R.settlingBand)
    100*max(0, max(-sign(start)*theta1))/abs(start)
    rad2deg(max(abs(theta0)))
    lastTimeOutside(t, theta0, R.armReturnBand)
    max(abs(out.u))
    rad2deg(rms(theta1(steady)))
    rad2deg(max(abs(theta0(steady))))];
limit = [ ...
    rad2deg(R.maxTheta1)
    R.settlingTime
    100*R.maxOvershoot
    rad2deg(R.maxTheta0)
    R.armReturnTime
    R.maxVoltage
    rad2deg(R.theta1Rms)
    rad2deg(R.theta0Drift)];
pass = value <= limit;
result = table(name, value, limit, unit, pass, ...
    VariableNames=["requirement", "value", "limit", "unit", "pass"]);
end

function tLast = lastTimeOutside(t, signal, band)
% Time after which the signal stays inside +-band (0 if it never leaves,
% Inf if it is still outside at the end).
outside = find(abs(signal) > band, 1, "last");
if isempty(outside)
    tLast = 0;
elseif outside == numel(signal)
    tLast = Inf;
else
    tLast = t(outside + 1);
end
end
