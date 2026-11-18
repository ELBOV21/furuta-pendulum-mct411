function [friction, err] = fitSwingFriction(r, P, start, free)
%fitSwingFriction Bearing friction that best reproduces a measured free swing.
%   [friction, err] = fitSwingFriction(r, P) refines the friction of the swing
%   r (from fitFreeSwing) by simulation: it simulates the pendulum from the
%   first turning point with the measured beta and adjusts the friction until
%   the simulated turning-point amplitudes match the measured ones (the decay
%   envelope). friction = [Tc1 b1]: dry (N*m) and viscous (N*m*s/rad), the
%   torque against the motion being Tc1*sign(dphi) + b1*dphi.
%   err is the rms amplitude error (rad) of the result.
%
%   [...] = fitSwingFriction(r, P, start, free) starts from start = [Tc1 b1]
%   (default: the energy fit of fitFreeSwing) and fits only the terms where
%   free is true (default [true true]); the others stay 0. Fitting one term
%   at a time shows whether the swing needs both.
%
%   Why a second fit: fitFreeSwing's energy fit weights the big swings most,
%   because they lose the most energy. Matching the envelope weights every
%   swing alike, which is closer to what the controller sees.
%   fminsearch works on the logarithms, so the values stay positive.

arguments
    r (1,1) struct
    P (1,1) struct
    start (1,2) double = [max(r.Tc1, 1e-6), max(r.b1, 1e-6)]
    free (1,2) logical = [true true]
end

delta = P.m1*P.g*P.l1;
[~, peakIdx] = ismember(r.tPeak, r.t);
span = r.t(r.t >= r.tPeak(1) & r.t <= r.tPeak(end)) - r.tPeak(1);
x0 = [r.phi(peakIdx(1)); 0];
which = find(free);
cost = @(z) envelopeError(expand(z), r.beta, delta, span, x0, r.amplitude);
options = optimset(Display="off", TolX=1e-4, TolFun=1e-9, MaxFunEvals=400);
z = fminsearch(cost, log(max(start(which), 1e-9)), options);
friction = expand(z);
err = cost(z);

    function c = expand(z)
        c = [0 0];
        c(which) = exp(z);
    end
end

function e = envelopeError(c, beta, delta, span, x0, measured)
% rms error (rad) of the simulated turning-point amplitudes; a simulation
% with a different number of swings is penalised by the swings it misses
dyn = @(~, x) [x(2); (-delta*sin(x(1)) - c(1)*tanh(x(2)/1e-3) - c(2)*x(2))/beta];
[~, x] = ode45(dyn, span, x0, odeset(RelTol=1e-7, AbsTol=1e-9));
s = x(:, 1);
edges = [1; find(diff(sign(s)) ~= 0) + 1; numel(s)];
simulated = zeros(numel(edges) - 1, 1);
for q = 1:numel(edges) - 1
    simulated(q) = max(abs(s(edges(q):edges(q + 1))));
end
m = min(numel(simulated), numel(measured));
missed = abs(numel(simulated) - numel(measured));
e = sqrt(mean((simulated(1:m) - measured(1:m)).^2) + missed*mean(measured(end-2:end).^2)/numel(measured));
end
