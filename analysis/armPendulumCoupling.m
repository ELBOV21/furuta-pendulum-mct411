function result = armPendulumCoupling(run, P)
%armPendulumCoupling Check the pendulum sign from how it answers an arm turn (FP-74).
%   result = armPendulumCoupling(run, P) takes a hardware run (saveHardwareRun)
%   in which the arm was turned back and forth by hand, or by the motor,
%   with the pendulum hanging, and measures the ratio of the pendulum's
%   angular acceleration to the arm's. A torque on the arm sets this ratio
%   by the mechanics alone; the model (furutaLinearModel at "hanging") gives
%   it with the signs of docs/conventions.md. The same sign as the model
%   means the measured angles follow the conventions; the opposite sign
%   means theta1 (or theta0) reads mirrored.
%
%   Accelerations come from a quadratic fitted to the 21 samples around
%   each sample; only samples with the pendulum within 30 deg of hanging
%   and the arm accelerating faster than 5 rad/s^2 count.
%
%   result has ratio (measured), modelRatio, correlation, samples and
%   signsAgree (true when the measured and model ratios have the same sign).
%
%   This is the test that found the pendulum sign reversed on 2026-11-20:
%   the push test of FP-71 depends on reading a direction by eye, this one
%   does not.

arguments
    run (1,1) struct
    P (1,1) struct = furutaParams()
end

half = 10;
x = (-half:half)'*run.Ts;
fit = pinv([x.^2, x, ones(size(x))]);
theta1 = unwrap(run.theta1);
n = numel(theta1);
armAccel = nan(n, 1);
pendulumAccel = nan(n, 1);
for i = 1 + half:n - half
    window = i - half:i + half;
    c0 = fit*run.theta0(window);
    c1 = fit*theta1(window);
    armAccel(i) = 2*c0(1);
    pendulumAccel(i) = 2*c1(1);
end
hanging = abs(mod(run.theta1, 2*pi) - pi) < deg2rad(30);
used = hanging & abs(armAccel) > 5 & ~isnan(pendulumAccel);
assert(nnz(used) >= 20, "armPendulumCoupling:noArmTurns", ...
    "Only %d samples with the arm turning and the pendulum hanging: turn the arm back and forth by hand.", nnz(used));
model = furutaLinearModel(P, "hanging");
result.ratio = armAccel(used)\pendulumAccel(used);
result.modelRatio = model.B(4)/model.B(3);
c = corrcoef(armAccel(used), pendulumAccel(used));
result.correlation = c(1, 2);
result.samples = nnz(used);
result.signsAgree = sign(result.ratio) == sign(result.modelRatio);
end
