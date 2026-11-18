function u = lqrLaw(xHat, theta0Ref, G)
%lqrLaw LQR state feedback with arm friction compensation.
%   u = lqrLaw(xHat, theta0Ref, G) returns the motor voltage (V) for the
%   estimated state xHat = [theta0; theta1; dtheta0; dtheta1] and the arm
%   set point theta0Ref (rad). G holds the gains (params/lqrGains.m):
%     K        1x4 state feedback gain from lqrd (V per rad, V per rad/s)
%     uc       V, friction compensation: added in the direction the state
%              feedback pushes, so small corrections are not eaten by the
%              arm's breakaway friction and the brush drop
%     uSmooth  V, how gradually the compensation switches sign: uc*tanh(v/uSmooth)
%              instead of uc*sign(v), which would flip the full uc at every
%              zero crossing
%   Used by models/controllers/LqrController.slx (FP-49).

xRef = [theta0Ref; 0; 0; 0];
v = -G.K*(xHat - xRef);
u = v + G.uc*tanh(v/G.uSmooth);
end
