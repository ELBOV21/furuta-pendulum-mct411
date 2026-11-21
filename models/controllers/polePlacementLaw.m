function u = polePlacementLaw(xHat, theta0Ref, G)
%polePlacementLaw Pole-placement state feedback with arm friction compensation.
%   u = polePlacementLaw(xHat, theta0Ref, G) returns the motor voltage (V) for
%   the estimated state xHat = [theta0; theta1; dtheta0; dtheta1] and the arm
%   set point theta0Ref (rad). G holds the gains (params/polePlacementGains.m):
%     K        1x4 state feedback gain from place on the 5 ms discrete model,
%              putting the closed-loop poles where analysis/polePlacementDesign.m
%              chose them (V per rad, V per rad/s)
%     uc       V, friction compensation, added in the direction the state
%              feedback pushes: uc*tanh(v/uSmooth)
%     uSmooth  V, how gradually the compensation switches sign
%   Used by models/controllers/PolePlacementController.slx (FP-48).

xRef = [theta0Ref; 0; 0; 0];
v = -G.K*(xHat - xRef);
u = v + G.uc*tanh(v/G.uSmooth);
end
