classdef tFurutaLinearModel < matlab.unittest.TestCase
    %tFurutaLinearModel Linear models at upright and hanging (FP-41).
    %   The generated A and B must match two independent linearizations of
    %   the nonlinear plant: finite differences of furutaDynamics and Simulink
    %   linearize on FurutaPlantAnalytic. Both use the design settings:
    %   viscous friction and no brush drop.

    properties
        P
        Plin
    end

    properties (TestParameter)
        equilibrium = struct(upright="upright", hanging="hanging")
    end

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture( ...
                matlab.unittest.fixtures.ProjectFixture(projectRoot));
            testCase.P = furutaParams();
            testCase.Plin = testCase.P;
            testCase.Plin.Vb = 0;
        end
    end

    methods (Test)
        function matchesFiniteDifferences(testCase, equilibrium)
            sys = furutaLinearModel(testCase.P, equilibrium);
            xEq = [0; equilibriumAngle(equilibrium); 0; 0];
            f = @(x, u) furutaDynamics(x, u, testCase.Plin, 'viscous');
            nudge = 1e-6;
            A = zeros(4);
            for k = 1:4
                dx = zeros(4, 1);
                dx(k) = nudge;
                A(:, k) = (f(xEq + dx, 0) - f(xEq - dx, 0))/(2*nudge);
            end
            B = (f(xEq, nudge) - f(xEq, -nudge))/(2*nudge);
            testCase.verifyEqual(sys.A, A, AbsTol=1e-7);
            testCase.verifyEqual(sys.B, B, AbsTol=1e-7);
        end

        function matchesSimulinkLinearize(testCase, equilibrium)
            model = "FurutaPlantAnalytic";
            load_system(model);
            testCase.addTeardown(@close_system, model, 0);
            io = [linio(model + "/u", 1, "input"), linio(model + "/Plant", 1, "openoutput")];
            op = operpoint(model);
            % The plant integrates [x; thetaM; omegaM]; without backlash the
            % motor states only follow the arm, so the first four are the model
            op.States(1).x = [0; equilibriumAngle(equilibrium); 0; 0; 0; 0];
            settings = struct(Name={"P.Vb", "stickSlip", "backlash"}, Value={0, 0, 0});
            sysSimulink = linearize(model, io, op, settings);
            sys = furutaLinearModel(testCase.P, equilibrium);
            testCase.verifyEqual(sysSimulink.A(1:4, 1:4), sys.A, AbsTol=1e-6);
            testCase.verifyEqual(sysSimulink.B(1:4), sys.B, AbsTol=1e-6);
        end

        function armAngleDoesNotMatter(testCase, equilibrium)
            sys = furutaLinearModel(testCase.P, equilibrium);
            testCase.verifyEqual(sys.A(:, 1), zeros(4, 1));
        end

        function uprightHasOneUnstablePole(testCase)
            poles = eig(furutaLinearModel(testCase.P, "upright"));
            testCase.verifyEqual(nnz(real(poles) > 1e-9), 1);
            P = testCase.P;
            % Near the pendulum-alone value sqrt(delta/beta), slowed a little by damping
            testCase.verifyEqual(max(real(poles)), sqrt(P.delta/P.beta), RelTol=0.1);
        end

        function hangingIsStableAndSwings(testCase)
            poles = eig(furutaLinearModel(testCase.P, "hanging"));
            testCase.verifyLessThanOrEqual(real(poles), 1e-9);
            P = testCase.P;
            testCase.verifyEqual(max(imag(poles)), sqrt(P.alpha*P.delta/(P.alpha*P.beta - P.gamma^2)), ...
                RelTol=0.01);
        end

        function positiveVoltageAcceleratesArmCcw(testCase, equilibrium)
            sys = furutaLinearModel(testCase.P, equilibrium);
            testCase.verifyGreaterThan(sys.B(3), 0);
        end
    end
end

function theta1 = equilibriumAngle(equilibrium)
theta1 = 0;
if equilibrium == "hanging"
    theta1 = pi;
end
end
