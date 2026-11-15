classdef tPlantAgreement < matlab.unittest.TestCase
    %tPlantAgreement The analytic and Simscape plants describe the same machine.
    %   A short version of the FP-38 open-loop validation
    %   (analysis/openLoopValidation.m): catches a change to one plant, or to
    %   a parameter only one of them reads, that makes them disagree. The
    %   tolerances are far tighter than FP-38's, since the plants agree to
    %   about 0.001 deg.

    properties
        P
    end

    properties (Constant)
        Plants = ["FurutaPlantAnalytic", "FurutaPlantSimscape"]
    end

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture( ...
                matlab.unittest.fixtures.ProjectFixture(projectRoot));
            testCase.P = furutaParams();
        end
    end

    methods (Test)
        function freeResponseAgrees(testCase)
            % Test B: released 20 deg off hanging, u = 0, both joints free
            x0 = [0; pi - deg2rad(20); 0; 0];
            a = simulatePlant(testCase.Plants(1), x0, @(t) 0, 3);
            s = simulatePlant(testCase.Plants(2), x0, @(t) 0, 3);
            testCase.verifyLessThan(rad2deg(max(abs(a.x(:, 1:2) - s.x(:, 1:2)), [], "all")), 0.01);
        end

        function voltagePulseAgrees(testCase)
            % Test C: 3 V for 0.2 s from hanging at rest; the arm turns CCW in both
            x0 = [0; pi; 0; 0];
            u = @(t) 3*(t < 0.2);
            a = simulatePlant(testCase.Plants(1), x0, u, 2);
            s = simulatePlant(testCase.Plants(2), x0, u, 2);
            testCase.verifyLessThan(rad2deg(max(abs(a.x(:, 1:2) - s.x(:, 1:2)), [], "all")), 0.01);
            testCase.verifyGreaterThan(s.x(end, 1), 0);
        end

        function simscapeLinearModelMatchesSymbolic(testCase)
            % Test F: A and B of the Simscape plant at upright equal furutaLinearModel
            model = testCase.Plants(2);
            load_system(model);
            io = [linio(model + "/u", 1, "input"); linio(model + "/Plant", 1, "output")];
            op = operpoint(model);
            for i = 1:numel(op.States)
                op.States(i).x = zeros(size(op.States(i).x));
            end
            sys = linearize(model, io, op, struct(Name="P.Vb", Value=0));
            symbolic = furutaLinearModel(testCase.P, "upright");
            testCase.verifyEqual(sys.C*sys.A/sys.C, symbolic.A, RelTol=1e-5, AbsTol=1e-9);
            testCase.verifyEqual(sys.C*sys.B, symbolic.B, RelTol=1e-5);
        end
    end
end
