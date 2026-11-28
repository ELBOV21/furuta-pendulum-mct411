classdef tFurutaTwin < matlab.unittest.TestCase
    %tFurutaTwin The 3D twin: the rig's sizes, the conventions' signs and zero, the frame rate (FP-82).

    properties
        P
        Figure
        Twin
    end

    methods (TestClassSetup)
        function openProject(testCase)
            projectRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.ProjectFixture(projectRoot));
            testCase.P = furutaParams();
        end
    end

    methods (TestMethodSetup)
        function drawTwin(testCase)
            testCase.Figure = figure(Visible="off");
            testCase.addTeardown(@() close(testCase.Figure));
            testCase.Twin = FurutaTwin(axes(testCase.Figure));
        end
    end

    methods (Test)
        function uprightAboveTheJoint(testCase)
            % theta1 = 0 is upright, the joint L0 out along the arm (x at theta0 = 0)
            testCase.Twin.update(0, 0);
            testCase.verifyEqual(testCase.Twin.tipPosition(), [testCase.P.L0, 0, testCase.P.Lp], AbsTol=1e-12);
        end

        function hangingBelowTheJoint(testCase)
            testCase.Twin.update(0, pi);
            testCase.verifyEqual(testCase.Twin.tipPosition(), [testCase.P.L0, 0, -testCase.P.Lp], AbsTol=1e-12);
        end

        function armTurnsCounterClockwiseFromAbove(testCase)
            % theta0 = 90 deg takes the arm from +x to +y
            testCase.Twin.update(pi/2, 0);
            testCase.verifyEqual(testCase.Twin.tipPosition(), [0, testCase.P.L0, testCase.P.Lp], AbsTol=1e-12);
        end

        function positiveLeanIsTheWayTheArmTipMoves(testCase)
            % for positive theta0' the arm tip moves along +y at theta0 = 0, and along -x at 90 deg
            P = testCase.P;
            testCase.Twin.update(0, pi/2);
            testCase.verifyEqual(testCase.Twin.tipPosition(), [P.L0, P.Lp, 0], AbsTol=1e-12);
            testCase.Twin.update(pi/2, pi/2);
            testCase.verifyEqual(testCase.Twin.tipPosition(), [-P.Lp, P.L0, 0], AbsTol=1e-12);
        end

        function moreThanTwentyFramesASecond(testCase)
            % a swinging pendulum on a turning arm, drawn frame by frame
            n = 120;
            started = tic;
            for k = 1:n
                testCase.Twin.update(0.5*sin(k/10), pi*cos(k/15));
                drawnow
            end
            rate = n/toc(started);
            testCase.verifyGreaterThan(rate, 20, sprintf("%.0f frames a second", rate));
        end
    end
end
