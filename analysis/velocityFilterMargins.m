function T = velocityFilterMargins(cutoffs, K, P)
%velocityFilterMargins Stability margins of the LQR loop with the velocity filter inside it (FP-72).
%   T = velocityFilterMargins(cutoffs, K, P) closes the sampled upright
%   linearisation (furutaLinearModel, zero-order hold at P.Ts) with
%   u = -K*xHat, where xHat holds the measured angles and the velocities of
%   the controller's estimator: the difference of two samples over P.Ts,
%   low-pass at each cutoff (Hz; Inf for no filter). The loop is opened at
%   the motor voltage. T has one row per cutoff: the largest closed-loop
%   pole magnitude (below 1: stable), the gain margins (the loop stays
%   stable for gains between GM low and GM high times K: GM low is above 0
%   because the plant is unstable), the phase margin and the delay margin.
%
%   The filter's states are the previous angles and the previous estimate,
%   so the loop has 4 + 2 + 2 states.

arguments
    cutoffs double {mustBePositive}
    K (1,4) double
    P (1,1) struct
end

sys = furutaLinearModel(P, "upright");
plant = c2d(ss(sys.A, sys.B, eye(4), 0), P.Ts);
C = [eye(2), zeros(2)];                % the sensors measure the two angles
rows = zeros(numel(cutoffs), 6);
for k = 1:numel(cutoffs)
    a = exp(-2*pi*cutoffs(k)*P.Ts);
    g = (1 - a)/P.Ts;
    % v(k) = a*v(k-1) + g*(C*x(k) - previous(k)), in terms of z = [x; previous; v(k-1)]
    Vx = g*C; Vprevious = -g*eye(2); Vv = a*eye(2);
    A = [plant.A, zeros(4, 4); C, zeros(2, 4); Vx, Vprevious, Vv];
    B = [plant.B; zeros(4, 1)];
    Y = [K(1:2)*C + K(3:4)*Vx, K(3:4)*Vprevious, K(3:4)*Vv];   % K*xHat = Y*z
    loop = ss(A, B, Y, 0, P.Ts);
    m = allmargin(loop);
    gm = m.GainMargin(isfinite(m.GainMargin));
    rows(k, :) = [cutoffs(k), max(abs(eig(A - B*Y))), min([gm, Inf]), max([gm, 0]), ...
        min([m.PhaseMargin, Inf]), min([m.DelayMargin*P.Ts*1e3, Inf])];
end
T = array2table(rows, VariableNames=["cutoffHz", "largestPole", "gainMarginLow", ...
    "gainMarginHigh", "phaseMarginDeg", "delayMarginMs"]);
end
