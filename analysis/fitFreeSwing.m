function r = fitFreeSwing(t, theta, P)
%fitFreeSwing Pendulum inertia and bearing friction from one free swing.
%   r = fitFreeSwing(t, theta, P) takes a recording of the pendulum swinging
%   freely about hanging with the arm still: time t (s) and the measured
%   angle theta (rad, any offset, unwrapped). P is furutaParams(), for the
%   mass m1, the centre of mass l1 and g.
%
%   The swing obeys  beta*ddphi = -delta*sin(phi) - b1*dphi - Tc1*sign(dphi)
%   with phi measured from hanging, delta = m1*g*l1 and beta = J1 + m1*l1^2.
%
%   Friction, by energy. Between two turning points the pendulum is at rest,
%   so the energy lost is exactly delta*(cos A(n+1) - cos A(n)). Dry friction
%   takes Tc1 times the distance travelled, A(n) + A(n+1); viscous friction
%   takes b1 times the integral of dphi^2 over that half swing, taken from
%   the data. The loss is linear in Tc1 and b1, so one least-squares fit
%   gives both, at any amplitude, without knowing beta.
%
%   Inertia, by period. The time between alternate crossings of the centre
%   (fast, so they are timed precisely) is one period. Each cycle's period at
%   its amplitude gives beta/delta, from the exact pendulum period
%   4*sqrt(beta/delta)*K(sin^2(a/2)), lengthened by viscous damping by
%   1/sqrt(1 - sigma^2*beta/delta), sigma = b1/(2*beta).
%
%   beta is measured directly; J1 = beta - m1*l1^2 is the small difference of
%   two numbers, so its error is about 6 times that of beta and also carries
%   the error of l1. The model uses beta (with gamma and delta), not J1 alone.
%
%   r has the swing (t, phi), the turning points, the period per cycle,
%   beta/delta, beta, J1, b1, Tc1, the energy fit, and a check: the fitted
%   model simulated from the first turning point, with the rms error of its
%   turning-point amplitudes against the measured ones.

arguments
    t (:,1) double
    theta (:,1) double
    P (1,1) struct
end

Ts = median(diff(t));
% release: the first clear movement away from where the pendulum was held
moved = find(abs(theta - theta(1)) > deg2rad(1), 1);
assert(~isempty(moved), "fitFreeSwing:noSwing", "The pendulum did not move in this recording.");
keep = max(1, moved - round(0.2/Ts)):numel(t);
t = t(keep) - t(keep(1));
theta = theta(keep);

% turning points, then the centre (hanging) from the mid-points of the
% swings. Dry friction shifts each half swing's rest point by +-Tc1/delta,
% alternately, so the mid-points alternate too; averaging neighbours cancels it
[peakIdx, peakVal] = extremes(theta);
assert(numel(peakIdx) >= 6, "fitFreeSwing:tooShort", "Fewer than 3 full swings found.");
midpoints = (peakVal(1:end-1) + peakVal(2:end))/2;
centre = median((midpoints(1:end-1) + midpoints(2:end))/2);
phi = theta - centre;
amp = abs(peakVal - centre);

% use swings above 0.3 deg: below that the 0.022 deg sensor steps dominate
last = find(amp < deg2rad(0.3), 1) - 1;
if isempty(last), last = numel(amp); end
peakIdx = peakIdx(1:last);
amp = amp(1:last);
tPeak = t(peakIdx);

% velocity, lightly smoothed against the sensor steps
dphi = gradient(movmean(phi, 5), Ts);

% friction from the energy lost in each half swing
nHalf = numel(peakIdx) - 1;
lost = zeros(nHalf, 1);
path = zeros(nHalf, 1);
dissipation = zeros(nHalf, 1);
delta = P.m1*P.g*P.l1;
for n = 1:nHalf
    w = peakIdx(n):peakIdx(n + 1);
    lost(n) = delta*(cos(amp(n + 1)) - cos(amp(n)));
    path(n) = amp(n) + amp(n + 1);
    dissipation(n) = trapz(t(w), dphi(w).^2);
end
friction = [path, dissipation] \ lost;
Tc1 = friction(1);
b1 = friction(2);

% period from interpolated crossings of each half swing's own rest point:
% dry friction against the motion moves it to -sign(motion)*Tc1/delta
crossings = zeros(nHalf, 1);
for n = 1:nHalf
    w = peakIdx(n):peakIdx(n + 1);
    level = -sign(phi(w(end)) - phi(w(1)))*Tc1/delta;
    s = phi(w) - level;
    first = find(sign(s) ~= sign(s(1)), 1);
    if isempty(first)
        crossings(n) = NaN;   % a last, tiny half swing that never reaches its rest point
        continue
    end
    k = w(first) - 1;
    crossings(n) = t(k) - (phi(k) - level)*(t(k + 1) - t(k))/(phi(k + 1) - phi(k));
end
period = crossings(3:end) - crossings(1:end-2);
cycleAmp = (amp(2:end-2) + amp(3:end-1))/2;
valid = ~isnan(period);
period = period(valid);
cycleAmp = cycleAmp(valid);
K = ellipke(sin(cycleAmp/2).^2);
ratio = mean(period./(4*K))^2;
for pass = 1:3
    sigma = b1/(2*ratio*delta);
    ratio = mean(period.*sqrt(max(0, 1 - sigma^2*ratio))./(4*K))^2;
end
beta = ratio*delta;

r.t = t;
r.phi = phi;
r.tPeak = tPeak;
r.amplitude = amp;
r.period = period;
r.cycleAmplitude = cycleAmp;
r.betaOverDelta = ratio;
r.beta = beta;
r.J1 = beta - P.m1*P.l1^2;
r.b1 = b1;
r.Tc1 = Tc1;
r.energyLost = lost;
r.energyFit = [path, dissipation]*friction;

% check: simulate the fitted model from the first turning point and compare
% the turning-point amplitudes (the decay), which a small period error does
% not spoil the way a point-by-point comparison would
dyn = @(~, x) [x(2); (-delta*sin(x(1)) - b1*x(2) - Tc1*tanh(x(2)/1e-3))/beta];
span = t(t >= tPeak(1) & t <= tPeak(end)) - tPeak(1);
[~, x] = ode45(dyn, span, [phi(peakIdx(1)); 0], odeset(RelTol=1e-9, AbsTol=1e-11));
r.tModel = span + tPeak(1);
r.phiModel = x(:, 1);
[modelIdx, modelVal] = extremes(x(:, 1));
nCompare = min(numel(modelIdx), numel(amp));
r.amplitudeModel = abs(modelVal(1:nCompare));
r.rmsAmplitudeError = rms(r.amplitudeModel - amp(1:nCompare));
end

function [idx, val] = extremes(theta)
% One turning point per half swing: split the recording where it crosses its
% centre (with a dead band, so sensor steps near the centre cannot make
% false crossings), then take the largest deviation in each part. Flat
% stretches, such as the start from rest, cannot fake a turning point.
centre = median(theta);
band = deg2rad(0.1);
s = theta - centre;
side = 0;
cuts = 1;
for k = 1:numel(s)
    if side >= 0 && s(k) < -band
        if side > 0, cuts(end + 1) = k; end %#ok<AGROW>
        side = -1;
    elseif side <= 0 && s(k) > band
        if side < 0, cuts(end + 1) = k; end %#ok<AGROW>
        side = 1;
    end
end
cuts(end + 1) = numel(s) + 1;
idx = zeros(numel(cuts) - 1, 1);
val = zeros(numel(cuts) - 1, 1);
for k = 1:numel(cuts) - 1
    w = cuts(k):cuts(k + 1) - 1;
    if k == 1 && numel(cuts) >= 3
        % the hold before release: a hand is never perfectly still, so the
        % hold cannot show when it let go. The fall from release to the first
        % crossing of the centre takes a quarter period, and the next half
        % swing takes half a period, so release = first crossing - half of it
        quarter = round((cuts(3) - cuts(2))/2);
        j = max(1, cuts(2) - quarter - w(1) + 1);
    else
        % samples within half a sensor step of the extreme form a flat top:
        % take its middle
        top = find(abs(s(w)) >= max(abs(s(w))) - pi/16384);
        j = top(round((1 + numel(top))/2));
    end
    idx(k) = w(j);
    val(k) = theta(w(j));
end
% the last part may end mid-swing: keep it only if it is a real turn
if idx(end) >= numel(s) - 2
    idx(end) = [];
    val(end) = [];
end
end
