function [velocity, velocityRealDt] = velocityEstimate(theta, cutoff, Ts, gapUs)
%velocityEstimate Replay the controller's velocity estimate on logged angles (FP-72, FP-107).
%   velocity = velocityEstimate(theta, cutoff, Ts) runs the filter of
%   FurutaController/StateEstimate offline: the wrapped difference of two
%   samples over Ts, low-pass at cutoff (Hz; Inf for no filter). theta is
%   N-by-k (one column per angle) on the controller's grid, the pendulum
%   angle last: its difference is wrapped, as in the controller, so the
%   jump at +-pi is not read as a speed. velocity is N-by-k in rad/s and
%   starts at 0, as on the board.
%
%   [velocity, velocityRealDt] = velocityEstimate(theta, cutoff, Ts, gapUs)
%   also returns the same filter dividing by the measured time since the
%   previous step (gapUs, in us, as saveHardwareRun stores it) instead of
%   Ts: what the controller computes since FP-107 (velocityStep), the
%   first output being what it computed before.
%
%   Example: the estimate that would have run at 30 Hz on a hardware run
%     run = load("data/2026-11-20_none_swing_run1.mat").run;
%     v = velocityEstimate([run.theta0, run.theta1], 30, run.Ts);

arguments
    theta double
    cutoff (1,1) double {mustBePositive}
    Ts (1,1) double {mustBePositive}
    gapUs double = []
end

a = exp(-2*pi*cutoff*Ts);              % 0 for cutoff = Inf: no filter
[n, k] = size(theta);
step = [zeros(1, k); diff(theta)];
step(:, end) = mod(step(:, end) + pi, 2*pi) - pi;   % the pendulum angle wraps at +-pi
velocity = filterSteps(step/Ts, a);
velocityRealDt = [];
if ~isempty(gapUs)
    dt = double(gapUs(:))*1e-6;
    dt(1) = Ts;                        % no previous step: the first difference is 0 anyway
    velocityRealDt = filterSteps(step./dt, a);
end
assert(size(velocity, 1) == n);
end

function v = filterSteps(rate, a)
v = zeros(size(rate));
for i = 2:size(rate, 1)
    v(i, :) = a*v(i - 1, :) + (1 - a)*rate(i, :);
end
end
