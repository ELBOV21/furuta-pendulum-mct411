function [tau, i] = motorTorque(u, dtheta0, P)
%motorTorque Torque of the gear motor on the arm, from the motor voltage.
%   [tau, i] = motorTorque(u, dtheta0, P) returns the torque tau (N*m) on
%   the arm and the winding current i (A) for motor voltage u (V) at arm
%   speed dtheta0 (rad/s). P is the struct from furutaParams. Works
%   element-wise on arrays.
%
%   Winding inductance is neglected: its time constant is far below Ts.
%     Rm*i = u - Ke*Ng*dtheta0 - Vb*sign(i)
%     tau  = Ng*Kt*i
%   The brush drop Vb lets current flow only once the rest of the voltage
%   exceeds it. With Vb = 0 this is the linear model tau = kU*u - kB*dtheta0.

emf = u - P.Ke*P.Ng*dtheta0;                 % V left for the winding and brushes
i = sign(emf).*max(abs(emf) - P.Vb, 0)/P.Rm;
tau = P.Ng*P.Kt*i;
end
