function u = recoverLaw(xHat, G, P)
%recoverLaw Brake the arm and bring it back to the middle (Recover mode, FP-66).
%   u = recoverLaw(xHat, G, P) returns the motor voltage (V) that drives the
%   arm to theta0 = 0 like a critically damped spring:
%     a = -G.wRecover^2*theta0 - 2*G.zRecover*G.wRecover*dtheta0
%   through the motor model (armVoltage), limited to +-G.uRecover. The
%   supervisor uses it when the arm is about to pass its limit, whatever
%   the pendulum does; the swing-up starts again once the arm is back.
%   G: params/swingUpGains.m, P: params/furutaParams.m.

theta0 = xHat(1);
dtheta0 = xHat(3);
a = -G.wRecover^2*theta0 - 2*G.zRecover*G.wRecover*dtheta0;
u = armVoltage(a, dtheta0, G.uRecover, G, P);
end
