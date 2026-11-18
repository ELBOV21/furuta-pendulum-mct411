function tauF = frictionTorques(dq, tauDrive0, P, model)
%frictionTorques Friction torques on the arm and pendulum joints.
%   tauF = frictionTorques(dq, tauDrive0, P) returns [tauF0; tauF1] (N*m)
%   for joint speeds dq = [dtheta0; dtheta1] (rad/s), with the stick-slip
%   model on the arm. P is the struct from furutaParams.
%
%   tauDrive0 is the torque that would drive the arm if it were at rest
%   (N*m): the motor torque at zero speed, motorTorque(u, 0, P), plus any
%   other torque on the arm joint. It only matters while the arm sticks.
%
%   tauF = frictionTorques(dq, tauDrive0, P, "viscous") uses viscous friction
%   only, -b0*dtheta0 and -b1*dtheta1: the linear model for linearization
%   and controller design. tauDrive0 is then ignored.
%
%   Stick-slip (Karnopp) model on the arm:
%     moving,   |dtheta0| >= stickBand:  -Tc0*sign(dtheta0) - b0*dtheta0
%     sticking, |dtheta0| <  stickBand:  holds up to the breakaway torque Ts0,
%               -min(|tauDrive0|, Ts0)*sign(tauDrive0) - b0*dtheta0
%   While it sticks, the motor's back-EMF damping brings any small leftover
%   speed to zero.
%
%   Pendulum joint: viscous -b1*dtheta1, plus in the stick-slip model the
%   bearing's dry friction -Tc1*tanh(dtheta1/stickBand) (free-swing test,
%   FP-61). The tanh makes the sign smooth across +-stickBand, so the solver
%   does not chatter; below that speed it acts as strong damping and brings
%   the pendulum to rest, as the measured swings do.

arguments
    dq (2,1) double
    tauDrive0 (1,1) double
    P (1,1) struct
    model (1,:) char {mustBeMember(model, {'stickslip', 'viscous'})} = 'stickslip'
end
% model is a character vector, not a string: Simulink compiles this function
% to C for the plant model, and code generation has no string arrays.

tauF1 = -P.b1*dq(2);
tauF0 = -P.b0*dq(1);
if strcmp(model, 'stickslip')
    if abs(dq(1)) >= P.stickBand
        tauF0 = tauF0 - P.Tc0*sign(dq(1));
    else
        tauF0 = tauF0 - min(abs(tauDrive0), P.Ts0)*sign(tauDrive0);
    end
    tauF1 = tauF1 - P.Tc1*tanh(dq(2)/P.stickBand);
end
tauF = [tauF0; tauF1];
end
