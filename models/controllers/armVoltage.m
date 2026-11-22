function u = armVoltage(a, dtheta0, uMax, G, P)
%armVoltage The motor voltage that gives the arm the acceleration a (FP-64, shared FP-66).
%   u = armVoltage(a, dtheta0, uMax, G, P) inverts the identified motor:
%     kU*u = alpha*a + (b0 + kB)*dtheta0 + friction,   u += uDrop*direction
%   where the friction is the breakaway Ts0 in the direction of a while the
%   arm is still (|dtheta0| below about G.wStick) and the running Tc0 in the
%   direction of motion once it moves; uDrop is the brush drop plus the
%   driver loss. Without the breakaway term the arm does not start moving.
%   Limited to +-uMax. G holds the smoothing knobs (params/swingUpGains.m),
%   P the plant (params/furutaParams.m). Used by swingUpLaw and recoverLaw.

still = exp(-(dtheta0/G.wStick)^2);
direction = still*tanh(a/G.aSign) + (1 - still)*tanh(dtheta0/G.wFric);
friction = (still*P.Ts0 + (1 - still)*P.Tc0)*direction;
torque = P.alpha*a + (P.b0 + P.kB)*dtheta0 + friction;
u = torque/P.kU + G.uDrop*direction;           % plus the brush drop and the driver loss
u = min(max(u, -uMax), uMax);
end
