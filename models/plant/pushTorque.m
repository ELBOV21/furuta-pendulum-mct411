function tau = pushTorque(t, push)
%pushTorque Outside torque on the arm and pendulum at time t, from a table of pushes (FP-67).
%   tau = pushTorque(t, push) returns [on the arm; on the pendulum] (N*m).
%   Each row of push is one push, held constant over its duration:
%     [start (s), duration (s), arm torque (N*m), pendulum torque (N*m)]
%   Pushes that overlap add up. A row with duration 0 does nothing, so
%   zeros(1, 4) means no push (the default of FurutaPlantAnalytic).
%
%   A push models a hand hitting the rig: a pendulum push of 0.01 N*m for
%   50 ms changes dtheta1 by about 7.5 rad/s (beta = 6.65e-5 kg*m^2). Keep
%   pushes at least 10 ms long, so the plant's solver (max step 1 ms) sees
%   them. runScenario takes them as its Push option.

arguments
    t (1,1) double
    push (:,4) double
end

tau = [0; 0];
for k = 1:size(push, 1)
    if t >= push(k, 1) && t < push(k, 1) + push(k, 2)
        tau = tau + push(k, 3:4).';
    end
end
end
