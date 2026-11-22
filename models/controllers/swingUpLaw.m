function [u, e] = swingUpLaw(xHat, theta0Ref, G, P)
%swingUpLaw Energy-pumping swing-up: the motor voltage that brings the pendulum up (FP-64).
%   [u, e] = swingUpLaw(xHat, theta0Ref, G, P) returns the motor voltage u (V)
%   for the estimated state xHat = [theta0; theta1; dtheta0; dtheta1], and
%   the pendulum energy e in units of 2*delta (-1 hanging at rest, 0 just
%   reaching upright). G holds the knobs (params/swingUpGains.m), P the
%   plant (params/furutaParams.m).
%
%   Energy of the pendulum, zero upright at rest:
%     E = beta/2*dtheta1^2 + delta*(cos(theta1) - 1)
%   The pendulum equation gives dE/dt = -gamma*cos(theta1)*dtheta1*ddtheta0,
%   so the arm adds energy when it accelerates against cos(theta1)*dtheta1.
%   The law asks for the arm acceleration
%     a = -G.aPump*sat(G.kE*(G.e0 - e))*tanh(cos(theta1)*dtheta1/G.wSign)
%         - G.wc^2*(theta0 - theta0Ref) - 2*G.zc*G.wc*dtheta0
%   (full push until the energy nears its target G.e0, then fading; past the
%   target it brakes; a weak spring and damper keep the arm near the centre),
%   and from rest, where there is no swing to pump, kicks with G.aKick.
%   The acceleration becomes a voltage through the identified motor:
%     kU*u = alpha*a + (b0 + kB)*dtheta0 + friction,   u += uDrop*direction
%   where the friction is the breakaway Ts0 in the direction of a while the
%   arm is still (|dtheta0| below about G.wStick) and the running Tc0 in the
%   direction of motion once it moves; uDrop is the brush drop plus the
%   driver loss. Limited to +-G.uMax. Used by models/controllers/SwingUpController.slx.

theta0 = xHat(1);
theta1 = xHat(2);
dtheta0 = xHat(3);
dtheta1 = xHat(4);
E = P.beta/2*dtheta1^2 + P.delta*(cos(theta1) - 1);
e = E/(2*P.delta);
if e < -1 + G.eKick
    a = G.aKick;                                   % hanging still: start the swing
else
    push = min(max(G.kE*(G.e0 - e), -1), 1);
    a = -G.aPump*push*tanh(cos(theta1)*dtheta1/G.wSign);
end
a = a - G.wc^2*(theta0 - theta0Ref) - 2*G.zc*G.wc*dtheta0;
% friction to overcome: while the arm is nearly still the breakaway Ts0 in the
% direction of the commanded acceleration, fading to the running Tc0 once it moves
still = exp(-(dtheta0/G.wStick)^2);
direction = still*tanh(a/G.aSign) + (1 - still)*tanh(dtheta0/G.wFric);
friction = (still*P.Ts0 + (1 - still)*P.Tc0)*direction;
torque = P.alpha*a + (P.b0 + P.kB)*dtheta0 + friction;
u = torque/P.kU + G.uDrop*direction;           % plus the brush drop and the driver loss
u = min(max(u, -G.uMax), G.uMax);
end
