function dx = furutaDynamics(x, u, P, frictionModel, tauPush)
%furutaDynamics State derivative of the Furuta pendulum driven by the motor voltage.
%   dx = furutaDynamics(x, u, P) returns dx/dt for the state
%   x = [theta0; theta1; dtheta0; dtheta1] and motor voltage u (V). P is the
%   struct from furutaParams. This is the plant: the Simulink model
%   FurutaPlantAnalytic and the tests both call it.
%
%   dx = furutaDynamics(x, u, P, "viscous") uses viscous friction only, as
%   in the linear model for controller design. The default "stickslip" adds
%   the arm's breakaway and running friction.
%
%   dx = furutaDynamics(x, u, P, frictionModel, tauPush) adds an outside
%   torque tauPush = [on the arm; on the pendulum] (N*m), a push of the
%   disturbance tests (pushTorque, FP-67). Default none.
%
%   The equations are M(q)*ddq + h(q, dq) = Q (furutaEquationTerms, from
%   derivation/deriveFurutaEquations.m). The generalised torques Q are the
%   motor torque on the arm (motorTorque) plus friction (frictionTorques).

arguments
    x (4,1) double
    u (1,1) double
    P (1,1) struct
    frictionModel (1,:) char = 'stickslip'
    tauPush (2,1) double = [0; 0]
end

q = x(1:2);
dq = x(3:4);
[M, h] = furutaEquationTerms(q, dq, [P.J0; P.m1; P.L0; P.l1; P.J1; P.g]);

% While the arm sticks, friction holds it against everything that would
% start it: the motor torque at rest, an outside push and the pendulum's push on the arm.
% With the arm held still the pendulum equation gives ddtheta1, and the arm
% equation gives the torque the joint must take.
ddtheta1Held = (tauPush(2) - P.b1*dq(2) - h(2))/M(2, 2);
tauDrive0 = motorTorque(u, 0, P) + tauPush(1) - (h(1) + M(1, 2)*ddtheta1Held);

Q = [motorTorque(u, dq(1), P); 0] + tauPush + frictionTorques(dq, tauDrive0, P, frictionModel);
dx = [dq; M\(Q - h)];
end
