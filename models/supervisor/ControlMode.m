classdef ControlMode < Simulink.IntEnumType
    %ControlMode Operating mode of the Furuta controller, set by the supervisor.
    %   Idle       motor off, waiting for the operator (default)
    %   SwingUp    pumping energy into the pendulum to bring it up
    %   Stabilize  balancing at upright with the selected balance law
    %   SafeStop   motor off after a fault (arm past its soft limit); stays
    %              there until the operator disables and enables again
    %   Recover    braking the arm and bringing it back to the middle before
    %              it reaches its limit; the swing-up then tries again (FP-66)
    %   The integer values are fixed: logs and the hardware store them.
    enumeration
        Idle(0)
        SwingUp(1)
        Stabilize(2)
        SafeStop(3)
        Recover(4)
    end

    methods (Static)
        function value = getDefaultValue()
            value = ControlMode.Idle;
        end

        function description = getDescription()
            description = "Operating mode of the Furuta controller";
        end
    end
end
