classdef tFurutaPlant < matlab.unittest.TestCase
    %tFurutaPlant Equations of motion and the analytic plant FurutaPlantAnalytic.
    %   Physics checks that do not depend on trusting the algebra, and the
    %   behaviour FP-36 asks for: the pendulum falls from 2 deg off upright
    %   and swings about hanging, and the Simulink model matches furutaDynamics.

    properties
        P
        p
    end

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture( ...
                matlab.unittest.fixtures.ProjectFixture(projectRoot));
            testCase.P = furutaParams();
            P = testCase.P;
            testCase.p = [P.J0; P.m1; P.L0; P.l1; P.J1; P.g];
        end
    end

    methods (Test)
        function matchesGroupedForm(testCase)
            % M and h written with alpha, beta, gamma, delta (derivation script)
            P = testCase.P;
            rng(1);
            for k = 1:20
                q = 2*pi*rand(2, 1) - pi;
                dq = 10*rand(2, 1) - 5;
                [M, h] = furutaEquationTerms(q, dq, testCase.p);
                s = sin(q(2));
                c = cos(q(2));
                expectedM = [P.alpha + P.beta*s^2, P.gamma*c; P.gamma*c, P.beta];
                expectedH = [2*P.beta*s*c*dq(1)*dq(2) - P.gamma*s*dq(2)^2; ...
                    -P.beta*s*c*dq(1)^2 - P.delta*s];
                testCase.verifyEqual(M, expectedM, AbsTol=1e-12);
                testCase.verifyEqual(h, expectedH, AbsTol=1e-12);
            end
        end

        function massMatrixPositiveDefinite(testCase)
            for theta1 = linspace(-pi, pi, 13)
                M = furutaEquationTerms([0; theta1], [0; 0], testCase.p);
                testCase.verifyEqual(M, M.', AbsTol=1e-15);
                testCase.verifyGreaterThan(eig(M), 0);
            end
        end

        function energyConservedWithoutMotorAndFriction(testCase)
            p = testCase.p;
            freeMotion = @(~, x) [x(3:4); freeAcceleration(x, p)];
            x0 = [0; 1; 3; -2];
            options = odeset(RelTol=1e-10, AbsTol=1e-12);
            [~, x] = ode45(freeMotion, [0 3], x0, options);
            energy = arrayfun(@(k) furutaEnergy(x(k, 1:2)', x(k, 3:4)', p), 1:height(x));
            testCase.verifyLessThan(max(abs(energy - energy(1))), 1e-8);
        end

        function hangingSwingFrequency(testCase)
            % Arm held: a small swing about hanging at sqrt(delta/beta)
            P = testCase.P;
            phi = 1e-4;
            [M, h] = furutaEquationTerms([0; pi + phi], [0; 0], testCase.p);
            ddphi = -h(2)/M(2, 2);
            testCase.verifyEqual(-ddphi/phi, P.delta/P.beta, RelTol=1e-6);
        end

        function hangingIsStableUprightIsNot(testCase)
            P = testCase.P;
            A = @(xe) numericJacobian(@(x) furutaDynamics(x, 0, P, "viscous"), xe);
            testCase.verifyLessThan(max(real(eig(A([0; pi; 0; 0])))), 1e-9);
            testCase.verifyGreaterThan(max(real(eig(A([0; 0; 0; 0])))), 1);
        end

        function positiveVoltageTurnsArmCcw(testCase)
            P = testCase.P;
            dx = furutaDynamics([0; pi; 0; 0], 6, P);
            testCase.verifyGreaterThan(dx(3), 0);
        end

        function armStaysBelowBreakaway(testCase)
            % Below the breakaway torque the stuck arm does not move
            P = testCase.P;
            u = 0.5*P.Ts0/P.kU;
            dx = furutaDynamics([0; pi; 0; 0], u, P);
            testCase.verifyEqual(dx(3), 0, AbsTol=1e-12);
        end

        function simulinkFallsFromUprightAndSwingsAboutHanging(testCase)
            out = simulatePlant([0; deg2rad(2); 0; 0], @(t) 0*t, 6);
            theta1 = out.x(:, 2);
            t = out.t;
            % Falls: more than 90 deg from upright within 1.5 s
            testCase.verifyGreaterThan(max(abs(theta1(t < 1.5))), pi/2);
            % Then swings about hanging: the last second stays within 60 deg of it
            testCase.verifyLessThan(max(abs(abs(theta1(t > 5)) - pi)), pi/3);
        end

        function simulinkMatchesFurutaDynamics(testCase)
            % Same voltage profile through the Simulink model and through ode45
            P = testCase.P;
            voltage = @(t) 6*(t > 0.1 & t < 0.5) - 6*(t > 0.5 & t < 0.9);
            x0 = [0; pi - 0.2; 0; 0];
            out = simulatePlant(x0, voltage, 2);
            options = odeset(RelTol=1e-8, AbsTol=1e-9, MaxStep=1e-3);
            [tRef, xRef] = ode15s(@(t, x) furutaDynamics(x, voltage(t), P), [0 2], x0, options);
            xSim = interp1(out.t, out.x, tRef);
            testCase.verifyLessThan(max(abs(xSim(:, 1:2) - xRef(:, 1:2)), [], "all"), deg2rad(1));
        end
    end
end

function ddq = freeAcceleration(x, p)
[M, h] = furutaEquationTerms(x(1:2), x(3:4), p);
ddq = -(M\h);
end

function A = numericJacobian(f, x0)
n = numel(x0);
A = zeros(n, n);
for k = 1:n
    nudge = zeros(size(x0));
    nudge(k) = 1e-6;
    A(:, k) = (f(x0 + nudge) - f(x0 - nudge))/2e-6;
end
end

function out = simulatePlant(x0, voltage, stopTime)
% Runs FurutaPlantAnalytic with initial state x0 and voltage(t) on the inport
model = "FurutaPlantAnalytic";
t = (0:1e-3:stopTime)';
in = Simulink.SimulationInput(model);
in = in.setModelParameter(StopTime=string(stopTime));
in = in.setVariable("x0", x0, Workspace=model);
in = in.setExternalInput([t, voltage(t)]);
result = sim(in);
x = result.yout{1}.Values;
out.t = x.Time;
out.x = squeeze(x.Data);
if size(out.x, 1) ~= numel(out.t)
    out.x = out.x.';
end
end
