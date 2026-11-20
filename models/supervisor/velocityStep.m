function velocity = velocityStep(velocity, thetaPrevious, theta, dt, P)
%velocityStep One step of the controller's velocity estimate (FurutaController/StateEstimate).
%   velocity = velocityStep(velocity, thetaPrevious, theta, dt, P) updates
%   the estimate [dtheta0; dtheta1] (rad/s) from the angles [theta0; theta1]
%   of the previous and this sample: the difference over dt, low-pass at
%   P.velocityCutoff (first order, a = exp(-2*pi*fc*P.Ts)), the same for both
%   angles: different cutoffs give the two velocities different lags, and
%   the LQR then overshoots past its limit (FP-107).
%
%   dt is the time since the previous sample: measured on the rig, whose
%   steps are not exactly P.Ts apart (FP-107), and P.Ts in simulation. A dt
%   outside 0.2 to 20 times P.Ts (0 at the first step, or a bad reading)
%   falls back to P.Ts. The difference of theta1 is wrapped, so the jump at
%   +-pi during the swing-up is not read as a speed.

if ~(dt > 0.2*P.Ts && dt < 20*P.Ts)
    dt = P.Ts;
end
step = theta - thetaPrevious;
step(2) = mod(step(2) + pi, 2*pi) - pi;
a = exp(-2*pi*P.velocityCutoff*P.Ts);
velocity = a*velocity + (1 - a)*step/dt;
end
