function dx = furutaBacklashDynamics(x, u, P, frictionModel, tauPush)
%furutaBacklashDynamics State derivative with the gearbox backlash between motor and arm (FP-62).
%   dx = furutaBacklashDynamics(x, u, P) returns dx/dt for the state
%   x = [theta0; theta1; dtheta0; dtheta1; thetaM; omegaM]: the arm and
%   pendulum as in furutaDynamics, plus the motor angle and speed referred
%   to the arm side (motor shaft angle divided by the gear ratio). The arm
%   encoder reads thetaM.
%
%   The motor side has the rotor and gears (P.Jmotor), the motor torque with
%   its back-EMF (motorTorque) and the drive friction identified on the rig
%   (frictionTorques, stick-slip on the motor side). The arm side has the
%   arm (P.Jarm) and the pendulum (furutaEquationTerms). They are joined by
%   the gear teeth: no torque while |thetaM - theta0| is inside half the
%   play P.backlash, a stiff spring and damper (P.gearStiffness,
%   P.gearDamping) once it is taken up. The teeth push, never pull.
%
%   dx = furutaBacklashDynamics(x, u, P, "viscous") uses viscous friction
%   only. With P.backlash = 0 and a stiff contact this approaches
%   furutaDynamics, with J0 = Jarm + Jmotor.
%
%   dx = furutaBacklashDynamics(x, u, P, frictionModel, tauPush) adds an
%   outside torque tauPush = [on the arm; on the pendulum] (N*m) on the arm
%   side, as in furutaDynamics (FP-67). Default none.

arguments
    x (6,1) double
    u (1,1) double
    P (1,1) struct
    frictionModel (1,:) char = 'stickslip'
    tauPush (2,1) double = [0; 0]
end

q = x(1:2);
dq = x(3:4);
omegaM = x(6);

% Tooth contact torque, positive when the motor pushes the arm forward
gap = x(5) - x(1);
half = P.backlash/2;
penetration = gap - min(max(gap, -half), half);
tauContact = P.gearStiffness*penetration;
if penetration ~= 0
    tauContact = tauContact + P.gearDamping*(omegaM - dq(1));
    if sign(tauContact) ~= sign(penetration)
        tauContact = 0;                   % separating: the teeth do not pull
    end
end

% Arm and pendulum, driven by the contact torque; the pendulum bearing's friction
[M, h] = furutaEquationTerms(q, dq, [P.Jarm; P.m1; P.L0; P.l1; P.J1; P.g]);
pendulumFriction = frictionTorques(dq, 0, P, frictionModel);
Q = [tauContact; pendulumFriction(2)] + tauPush;
ddq = M\(Q - h);

% Motor side: motor torque, the reaction of the teeth, the drive friction
tauDrive0 = motorTorque(u, 0, P) - tauContact;   % what would start the motor if it were at rest
driveFriction = frictionTorques([omegaM; 0], tauDrive0, P, frictionModel);
domegaM = (motorTorque(u, omegaM, P) - tauContact + driveFriction(1))/P.Jmotor;

dx = [dq; ddq; omegaM; domegaM];
end
