classdef ControlLaw < Simulink.IntEnumType
    %ControlLaw Balance law used in the Stabilize mode, chosen by the operator.
    %   Pid            two-loop PID (FP-47), models/controllers/PidController.slx
    %   PolePlacement  state feedback from place (FP-48), PolePlacementController.slx
    %   Lqr            state feedback from lqr (FP-49), LqrController.slx
    %   All three run every sample, so switching law is immediate.
    enumeration
        Pid(1)
        PolePlacement(2)
        Lqr(3)
    end

    methods (Static)
        function value = getDefaultValue()
            value = ControlLaw.Lqr;
        end

        function description = getDescription()
            description = "Balance law used in the Stabilize mode";
        end
    end
end
